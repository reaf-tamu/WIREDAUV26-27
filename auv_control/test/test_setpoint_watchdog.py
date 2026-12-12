"""Hardware-free tests with independent ROS and steady clocks."""
from contextlib import redirect_stderr, redirect_stdout
import importlib.util
import io
import math
from pathlib import Path
import sys
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

from test_thruster_watchdog import CHANNELS, Servo, load_interface

SOURCE = Path(__file__).parents[1] / 'auv_control'
ZERO = (0.0,) * 6
MS = 1_000_000


def load(name):
    spec = importlib.util.spec_from_file_location(name, SOURCE / (name + '.py'))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class Stamp:
    def __init__(self, ns):
        self.nanoseconds = ns

    def __sub__(self, other):
        return Stamp(self.nanoseconds - other.nanoseconds)


class Clock:
    ns = 0

    def now(self):
        return Stamp(self.ns)


def vector():
    return NS(x=0., y=0., z=0.)


def wrench():
    return NS(force=vector(), torque=vector())


def axes(msg):
    return tuple(getattr(v, a) for v in (msg.force, msg.torque) for a in 'xyz')


def target():
    return NS(desired_pose=NS(position=NS(z=0.3),
                              orientation=NS(x=0.1, y=0.1, z=0.1, w=math.sqrt(0.97))),
              desired_velocity=NS(linear=NS(x=0.4)), use_altitude_hold=False)


def odom():
    pose = NS(orientation=NS(x=0., y=0., z=0., w=1.), position=vector())
    return NS(pose=NS(pose=pose), twist=NS(twist=NS(linear=vector())))


class Node:
    def __init__(self, name):
        self.ros = Clock()
        self.parameters = {}
        self.log = Mock()
        self.pub = Mock()
        self.subs = {}

    def get_clock(self):
        return self.ros

    def get_logger(self):
        return self.log

    def declare_parameter(self, name, default, descriptor=None):
        if name == 'setpoint_timeout_s':
            self.config = (name, default, descriptor.read_only)
            value = getattr(self, 'timeout', default)
        else:
            value = {'kp': 0.5, 'ki': 0.2, 'kd': 0.1}[name.split('_')[-1]]
        self.parameters[name] = NS(value=value)
        return self.parameters[name]

    def get_parameter(self, name):
        return self.parameters[name]

    def create_subscription(self, kind, topic, callback, depth):
        self.subs[topic] = (callback, depth)

    def create_timer(self, period, callback, *, clock):
        self.period, self.tick, self.timer_clock = period, callback, clock

    def create_publisher(self, kind, topic, depth):
        self.topic = topic
        return self.pub


class SetpointTests(unittest.TestCase):
    def setUp(self):
        self.clock = Clock()
        self.ros = NS(ok=lambda: True)
        modules = {
            'rclpy': self.ros, 'rclpy.node': NS(Node=Node),
            'rclpy.clock': NS(Clock=Mock(return_value=self.clock), ClockType=NS(STEADY_TIME=1)),
            'rclpy.qos': NS(qos_profile_sensor_data=object()),
            'rclpy.utilities': NS(remove_ros_args=lambda args: args),
            'rcl_interfaces.msg': NS(ParameterDescriptor=NS),
            'geometry_msgs.msg': NS(Wrench=wrench, Quaternion=NS),
            'nav_msgs.msg': NS(Odometry=NS), 'sensor_msgs.msg': NS(Range=NS),
            'auv_msgs.msg': NS(Setpoint=target, ThrusterCommands=NS),
            'auv_control': NS(), 'auv_control.pid': load('pid'),
        }
        with patch.dict(sys.modules, modules):
            self.pid = load('pid_control_node')
            self.manual = load('publish_setpoint')
            self.allocator = load('thruster_allocator_node')
        self.node = self.pid.PIDControlNode()
        self.pids = [getattr(self.node, axis + '_pid')
                     for axis in ('roll', 'pitch', 'yaw', 'depth', 'altitude', 'surge')]

    def send(self, msg=None):
        self.node.subs['/auv/setpoint'][0](msg or target())

    def step(self, ms=50, ros_ms=None):
        self.clock.ns += ms * MS
        self.node.ros.ns += (ms if ros_ms is None else ros_ms) * MS
        before = self.node.pub.publish.call_count
        self.node.tick()
        self.assertEqual(self.node.pub.publish.call_count, before + 1)
        return axes(self.node.pub.publish.call_args.args[0])

    def assert_reset(self):
        for pid in self.pids:
            self.assertEqual(pid._integral, 0.)
            self.assertIsNone(pid._prev_error)

    def test_startup(self):
        self.assertEqual(self.node.config, ('setpoint_timeout_s', 1., True))
        self.assertEqual(self.node.subs['/auv/setpoint'][1], 1)
        self.assertEqual(self.node.topic, '/auv/wrench')
        self.pid.Clock.assert_called_once_with(clock_type=1)
        self.assertIs(self.node.timer_clock, self.clock)
        self.assertEqual(self.node.period, 0.05)
        self.node.current_depth = 2.
        for _ in range(30):
            self.assertEqual(self.step(), ZERO)
        self.assert_reset()

    def test_normal_pid_axes_and_altitude_switch(self):
        self.send()
        x, y, z, roll, pitch, yaw = self.step()
        self.assertAlmostEqual(x, 0.4 * 0.51)
        self.assertEqual(y, 0.)
        self.assertAlmostEqual(z, 0.3 * 0.51)
        self.assertTrue(all(a > 0 for a in (roll, pitch, yaw)))
        self.node.current_altitude = 0.5
        msg = target()
        msg.use_altitude_hold = True
        self.send(msg)
        self.assertAlmostEqual(self.step()[2], -0.2 * 0.51)
        self.assertIsNone(self.node.depth_pid._prev_error)

    def test_five_seconds_continuous_identical_target(self):
        msg = target()
        for tick in range(100):
            if tick % 2 == 0:
                self.send(msg)
            self.assertGreater(self.step()[0], 0.)
        self.assertEqual(self.clock.ns, 5_000_000_000)
        self.assertEqual(self.node.surge_pid._integral, 1.)
        self.assertNotEqual(self.step(899), ZERO)
        self.assertEqual(self.step(1), ZERO)

    def test_expiry_resets_every_axis_and_stays_inactive(self):
        self.send()
        self.assertNotEqual(self.step(999), ZERO)
        for pid in self.pids:
            pid._integral = 0.7
            pid._prev_error = 0.8
            pid.reset = Mock(wraps=pid.reset)
        self.assertEqual(self.step(1), ZERO)
        for _ in range(60):
            self.assert_reset()
            self.assertEqual(self.step(), ZERO)
        for pid in self.pids:
            pid.reset.assert_called_once()
        self.node.log.warn.assert_called_once()

    def test_recovery_does_not_integrate_gap_or_reuse_derivative(self):
        self.send()
        self.step(500)
        self.assertEqual(self.step(1500), ZERO)
        self.node.ros.ns += 8_000 * MS
        msg = target()
        msg.desired_velocity.linear.x = -0.25
        self.send(msg)
        self.assert_reset()
        self.assertAlmostEqual(self.step()[0], -0.25 * 0.51)
        self.send(msg)
        self.node.log.info.assert_called_once()

    def test_late_setpoint_dispatched_before_overdue_timer(self):
        self.send()
        self.step()
        self.clock.ns += 1200 * MS
        self.node.ros.ns += 1200 * MS
        self.send()
        self.assertEqual(axes(self.node.pub.publish.call_args.args[0]), ZERO)
        self.assert_reset()
        self.assertAlmostEqual(self.step()[0], 0.4 * 0.51)

    def test_invalid_inputs_rejected_atomically(self):
        for field in ('x', 'y', 'z', 'w', 'vertical', 'surge', 'norm', 'zero', 'mode'):
            for bad in (float('nan'), float('inf'), -float('inf')):
                with self.subTest(field=field, bad=bad):
                    self.send()
                    self.step()
                    msg = target()
                    msg.desired_pose.position.z = 1.2
                    msg.desired_velocity.linear.x = 0.9
                    msg.use_altitude_hold = True
                    q = msg.desired_pose.orientation
                    if field == 'vertical':
                        msg.desired_pose.position.z = bad
                    elif field == 'surge':
                        msg.desired_velocity.linear.x = bad
                    elif field == 'norm':
                        q.w = 2.
                    elif field == 'zero':
                        q.x = q.y = q.z = q.w = 0.
                    elif field == 'mode':
                        msg.use_altitude_hold = bad
                    else:
                        setattr(q, field, bad)
                    self.send(msg)
                    self.assertEqual(axes(self.node.pub.publish.call_args.args[0]), ZERO)
                    self.assertEqual(self.node.setpoint_depth, 0.3)
                    self.assertEqual(self.node.setpoint_surge_velocity, 0.4)
                    self.assertFalse(self.node.use_altitude_hold)
                    self.assert_reset()
                    self.assertEqual(self.step(), ZERO)
                    self.assertIsNone(self.node._last_setpoint_ns)
        self.node.log.warn.reset_mock()
        for _ in range(10):
            self.send(msg)
        self.node.log.warn.assert_not_called()
        self.send()
        self.assertNotEqual(self.step(), ZERO)

    def test_quaternion_roundoff_is_normalized(self):
        msg = target()
        q = msg.desired_pose.orientation
        q.x, q.y, q.z, q.w = 0., 0., 0.5001, math.sqrt(0.75) * 1.0002
        self.send(msg)
        self.assertAlmostEqual(self.node.setpoint_yaw, math.pi / 3)
        self.assertGreater(self.step()[5], 0.)

    def test_configuration(self):
        cls = self.pid.PIDControlNode
        for value in (0., -1., math.inf, -math.inf, math.nan):
            cls.timeout = value
            with self.assertRaises(ValueError):
                cls()
        for value in (0.25, 2.5):
            cls.timeout = value
            self.node = cls()
            self.send()
            self.assertNotEqual(self.step(int(value * 1000) - 1), ZERO)
            self.assertEqual(self.step(1), ZERO)

    def test_simulated_time_and_delayed_tick(self):
        self.send()
        self.assertAlmostEqual(self.step(50, ros_ms=10)[0], 0.4 * 0.502)
        for _ in range(18):
            self.assertEqual(self.step(ros_ms=0), ZERO)
            self.assertAlmostEqual(self.node.surge_pid._integral, 0.004)
        self.assertEqual(self.step(ros_ms=0), ZERO)
        self.assert_reset()
        self.send()
        self.assertEqual(self.step(2000, ros_ms=100), ZERO)
        self.assert_reset()

    def test_sensors_do_not_refresh(self):
        self.send()
        for _ in range(19):
            self.node.subs['/odometry/filtered'][0](odom())
            self.node.subs['/ping1d/range'][0](NS(range=0.7))
            self.assertNotEqual(self.step(), ZERO)
        self.assertEqual(self.step(), ZERO)

    def test_chain_keeps_thruster_watchdog_neutral_and_unlatched(self):
        board = NS(servo=[Servo() for _ in range(16)])
        interface = load_interface(board, self.clock).ThrusterInterfaceNode()
        allocator = self.allocator.ThrusterAllocatorNode()
        self.node.pub.publish.side_effect = allocator.subs['/auv/wrench'][0]
        self.assertEqual(allocator.topic, '/auv/thruster_commands')
        allocator.pub.publish.side_effect = interface.subs[allocator.topic]
        self.send()
        for ms in range(10, 3010, 10):
            self.clock.ns = ms * MS
            self.node.ros.ns = min(ms, 1500) * MS
            if ms % 50 == 0:
                self.node.tick()
            if ms % 20 == 0:
                interface.tick()
            self.assertFalse(interface._latched)
            outputs = [board.servo[ch].angle for ch in CHANNELS.values()]
            if 50 <= ms < 1000:
                self.assertNotEqual(outputs, [90.] * 8)
            if ms >= 1000:
                self.assertEqual(outputs, [90.] * 8)
        self.assertEqual(allocator.pub.publish.call_count, 60)
        self.assertEqual(interface._last_command_ns, 3000 * MS)
        self.assert_reset()

    def test_manual_publisher_fixed_orientation_and_duration(self):
        helper = Node('manual')
        self.ros.spin_once = lambda node, timeout_sec: node.subs['/odometry/filtered'][0](odom())
        timestamps = []
        helper.pub.publish.side_effect = lambda msg: timestamps.append(self.clock.ns)

        def sleep(seconds):
            self.clock.ns += round(seconds * 1e9)

        self.manual.time = NS(monotonic_ns=lambda: self.clock.ns, sleep=sleep)
        with redirect_stdout(io.StringIO()), patch.object(
                self.manual, 'rpy_to_quat', wraps=self.manual.rpy_to_quat) as convert:
            self.manual.publish_target(helper, 'yaw', 30., 5.)
        convert.assert_called_once()
        self.assertEqual(timestamps, list(range(0, 5000 * MS, 100 * MS)))
        for call in helper.pub.publish.call_args_list:
            q = call.args[0].desired_pose.orientation
            self.assertAlmostEqual(self.pid.quaternion_to_yaw(q), math.pi / 6)

    def test_manual_publisher_requires_finite_duration(self):
        with redirect_stderr(io.StringIO()):
            for args in ([], ['0'], ['-1'], ['nan'], ['inf']):
                with self.assertRaises(SystemExit):
                    self.manual.parse_options(['yaw', '10'] + args)
            with self.assertRaises(SystemExit):
                self.manual.parse_options(['yaw', 'nan', '5'])
        self.assertEqual(self.manual.parse_options(['yaw', '-10', '5']).duration_s, 5.)
