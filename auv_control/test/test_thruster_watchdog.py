"""Exercise the real callbacks without importing ROS or opening an I2C device."""
import importlib.util
from pathlib import Path
import sys
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

CHANNELS = dict(a1=12, a2=13, a3=14, a4=15, m1=8, m2=9, m3=10, m4=11)


class Servo:
    def __init__(self):
        self.writes = []
        self.fail = False
        self.fraction = None
        self.set_pulse_width_range = Mock()

    @property
    def angle(self):
        return self.writes[-1] if self.writes else None

    @angle.setter
    def angle(self, value):
        if self.fail:
            raise OSError('mock I2C failure')
        self.writes.append(value)


class Node:
    def __init__(self, name):
        self.log = Mock()
        self.subs = {}

    def declare_parameter(self, name, default, descriptor):
        self.parameter = (name, default, descriptor.read_only)
        return NS(value=getattr(self, 'timeout', default))

    def get_logger(self):
        return self.log

    def create_subscription(self, msg_type, topic, callback, depth):
        self.subs[topic] = callback

    def create_timer(self, period, callback, *, clock):
        self.period, self.tick, self.timer_clock = period, callback, clock

    def create_service(self, service_type, name, callback):
        self.service, self.call = name, callback

    def destroy_node(self):
        self.destroyed = True


def load_interface(board, clock):
    path = Path(__file__).parents[1] / 'auv_control' / 'thruster_interface_node.py'
    spec = importlib.util.spec_from_file_location('interface', path)
    module = importlib.util.module_from_spec(spec)
    modules = {
        'rclpy': NS(), 'rclpy.node': NS(Node=Node),
        'rclpy.clock': NS(Clock=Mock(return_value=clock), ClockType=NS(STEADY_TIME=1)),
        'rcl_interfaces.msg': NS(ParameterDescriptor=NS),
        'auv_msgs.msg': NS(ThrusterCommands=NS), 'std_msgs.msg': NS(Float32=NS),
        'std_srvs.srv': NS(Trigger=NS),
        'adafruit_servokit': NS(ServoKit=Mock(return_value=board)),
    }
    with patch.dict(sys.modules, modules):
        spec.loader.exec_module(module)
    return module


class WatchdogTests(unittest.TestCase):
    def setUp(self):
        self.ns = 0
        self.clock = NS(now=lambda: NS(nanoseconds=self.ns))
        self.servos = [Servo() for _ in range(16)]
        self.module = load_interface(NS(servo=self.servos), self.clock)
        self.node = self.module.ThrusterInterfaceNode()

    def send(self, angle, **overrides):
        values = dict.fromkeys(CHANNELS, angle)
        values.update(overrides)
        self.node.subs['/auv/thruster_commands'](NS(**values))

    def outputs(self):
        return [self.servos[ch].angle for ch in CHANNELS.values()]

    def rearm(self):
        return self.node.call(NS(), NS()).success

    def timeout(self):
        self.send(105)
        self.ns += 500_000_000
        self.node.tick()

    def test_startup_and_steady_timer(self):
        self.assertEqual(self.node.parameter, ('command_timeout_s', 0.5, True))
        self.module.Clock.assert_called_once_with(clock_type=1)
        self.assertIs(self.node.timer_clock, self.clock)
        self.assertEqual(self.node.period, 0.02)
        self.assertEqual(self.node.service, '/auv/rearm_thrusters')
        self.assertEqual(self.outputs(), [90] * 8)
        self.ns = 10_000_000_000
        self.node.tick()
        self.assertFalse(self.node._latched)
        self.send(90, **dict(zip(CHANNELS, [60, 70, 80, 85, 95, 100, 110, 120])))
        self.assertEqual(self.outputs(), [60, 70, 80, 85, 95, 100, 110, 120])

    def test_20hz_identical_commands_keep_alive(self):
        for ms in range(0, 2001, 10):
            self.ns = ms * 1_000_000
            if ms % 50 == 0:
                self.send(110)
            if ms % 20 == 0:
                self.node.tick()
            self.assertEqual(self.outputs(), [110] * 8)
        self.assertEqual(self.servos[12].writes, [90, 110])

    def test_timeout_boundary_and_repeated_ticks(self):
        self.send(80)
        self.ns = 499_999_999
        self.node.tick()
        self.assertEqual(self.outputs(), [80] * 8)
        self.ns += 1
        self.node.tick()
        self.assertEqual(self.outputs(), [90] * 8)
        for _ in range(100):
            self.ns += 20_000_000
            self.node.tick()
        self.node.log.error.assert_called_once()
        for ch in CHANNELS.values():
            self.assertEqual(self.servos[ch].writes, [90, 80, 90])

    def test_late_command_before_timer(self):
        self.send(100)
        self.ns = 501_000_000
        self.send(110)
        self.assertTrue(self.node._latched)
        self.assertEqual(self.outputs(), [90] * 8)

    def test_invalid_frame_never_partially_applied(self):
        for name in CHANNELS:
            for bad in (None, '90', float('nan'), float('inf'), -float('inf'), 59.99, 120.01):
                with self.subTest(name=name, bad=bad):
                    self.send(100)
                    last = self.node._last_command_ns
                    self.ns += 1
                    self.send(115, **{name: bad})
                    self.assertEqual(self.node._last_command_ns, last)
                    self.assertTrue(self.node._latched)
                    self.assertEqual(self.outputs(), [90] * 8)
                    for ch in CHANNELS.values():
                        self.assertNotIn(115, self.servos[ch].writes)
                    self.send(90)
                    self.assertTrue(self.rearm())

    def test_recovery_needs_fresh_neutral_and_service(self):
        self.timeout()
        self.send(100)
        self.assertFalse(self.rearm())
        self.send(90)
        self.send(90, m4=91)
        self.assertFalse(self.rearm())
        self.send(90)
        self.send(float('nan'))
        self.assertFalse(self.rearm())
        self.send(90)
        self.ns += 500_000_000
        self.assertFalse(self.rearm())
        self.assertEqual(self.outputs(), [90] * 8)
        self.send(90)
        self.assertTrue(self.rearm())
        self.assertEqual(self.outputs(), [90] * 8)
        self.send(100)
        self.assertEqual(self.outputs(), [100] * 8)
        self.assertFalse(self.rearm())

    def test_service_does_not_extend_deadline(self):
        self.timeout()
        self.send(90)
        self.ns += 400_000_000
        self.assertTrue(self.rearm())
        self.ns += 100_000_000
        self.node.tick()
        self.assertTrue(self.node._latched)

    def test_timeout_configuration(self):
        cls = self.module.ThrusterInterfaceNode
        for bad in (0.0, -1.0, float('nan'), float('inf'), -float('inf')):
            cls.timeout = bad
            with self.assertRaises(ValueError):
                cls()
        self.module.ServoKit.assert_called_once_with(channels=16)
        for seconds in (0.1, 1.5):
            cls.timeout = seconds
            self.node = cls()
            self.send(110)
            self.ns += int(seconds * 1e9) - 1
            self.node.tick()
            self.assertEqual(self.outputs(), [110] * 8)
            self.ns += 1
            self.node.tick()
            self.assertEqual(self.outputs(), [90] * 8)

    def test_partial_write_fault_invalidates_cache_and_retries(self):
        servo = self.servos[14]
        servo.fail = True
        self.send(110)
        self.assertTrue(self.node._latched)
        self.assertIsNone(self.node._last_sent['a3'])
        self.assertIsNone(self.node._last_command_ns)
        self.assertEqual(self.outputs(), [90] * 8)
        self.assertNotIn(110, self.servos[15].writes)
        self.send(90)
        self.assertFalse(self.rearm())
        for _ in range(50):
            self.node.tick()
        self.assertEqual(self.node.log.error.call_count, 2)
        servo.fail = False
        self.node.tick()
        self.assertEqual(servo.writes, [90, 90])
        self.assertEqual(self.node._last_sent['a3'], 90)
        self.send(110)
        self.assertEqual(self.outputs(), [90] * 8)

    def test_failed_stop_does_not_skip_other_channels(self):
        self.send(110)
        self.servos[12].fail = True
        self.ns = 500_000_000
        self.node.tick()
        self.assertEqual(self.outputs(), [110] + [90] * 7)
        self.servos[12].fail = False
        self.node.tick()
        self.assertEqual(self.outputs(), [90] * 8)
        self.send(90)
        self.servos[8].fail = True
        self.assertFalse(self.rearm())
        self.servos[8].fail = False
        self.node.tick()
        self.assertFalse(self.rearm())
        self.send(90)
        self.assertTrue(self.rearm())

    def test_startup_pwm_failure_latches(self):
        self.servos[12].fail = True
        self.node = self.module.ThrusterInterfaceNode()
        self.assertTrue(self.node._latched)
        self.assertIsNone(self.node._last_sent['a1'])
        self.servos[12].fail = False
        self.node.tick()
        self.send(110)
        self.assertEqual(self.outputs(), [90] * 8)

    def test_gripper_and_shutdown(self):
        self.servos[0].set_pulse_width_range.assert_called_once_with(800, 2200)
        self.module.GRIPPER_CLOSED = 1.0
        self.send(100)
        self.ns = 490_000_000
        self.node.subs['/auv/gripper_command'](NS(data=0.75))
        self.assertEqual(self.servos[0].fraction, 0.75)
        self.ns = 500_000_000
        self.node.tick()
        self.assertEqual(self.outputs(), [90] * 8)
        self.assertEqual(self.servos[0].fraction, 0.75)
        self.send(90)
        self.assertTrue(self.rearm())
        self.send(110)
        self.servos[12].fail = True
        self.node.destroy_node()
        self.assertEqual(self.outputs()[1:], [90] * 7)
        self.assertEqual(self.servos[0].fraction, 0)
        self.assertTrue(self.node.destroyed)

    def test_neutral_expires_during_rearm_writes(self):
        self.timeout()
        self.send(90)
        write = self.node._send

        def slow_write(*args, **kwargs):
            self.ns += 70_000_000
            return write(*args, **kwargs)

        with patch.object(self.node, '_send', slow_write):
            self.assertFalse(self.rearm())
        self.assertTrue(self.node._latched)
        self.assertEqual(self.outputs(), [90] * 8)
