"""
thruster_interface_node.py

The only node here that actually talks to hardware -- the ROS2-ified
version of the original motors.py. Kept separate from the allocator so its
mixing logic can be tested without the physical PCA9685 board attached.

Also drives the gripper servo on a free PCA9685 channel. The gripper lives
in this node (not its own node) because creating a second ServoKit resets
the PCA9685 and would briefly cut the signal to every thruster.
"""

import math

import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.clock import Clock, ClockType
from rclpy.node import Node

from auv_msgs.msg import ThrusterCommands
from std_msgs.msg import Float32
from std_srvs.srv import Trigger

try:
    from adafruit_servokit import ServoKit
    HARDWARE_AVAILABLE = True
except ImportError:
    HARDWARE_AVAILABLE = False

NEUTRAL = 90.0

# Channel assignments -- copied directly from the original motors.py.
CHANNELS = {
    'a1': 12, 'a2': 13, 'a3': 14, 'a4': 15,
    'm1': 8, 'm2': 9, 'm3': 10, 'm4': 11,
}

# --- Gripper servo (Hitec D954SW in Blue Trail SER-2000 housing) ---
GRIPPER_CH = 0                 # any free channel 0-7
GRIPPER_MIN_US = 800           # D954SW spec pulse range
GRIPPER_MAX_US = 2200
# Positions as a fraction of the pulse range (0.0 = 800 us, 1.0 = 2200 us).
# PLACEHOLDERS -- calibrate on the bench before use. CLOSED should just grip
# the object, not drive the fingers into a hard stop (stalling for more than
# 5-10 s can destroy the servo).
GRIPPER_OPEN = 0 # PLACEHOLDER
GRIPPER_CLOSED = 0 #PLACEHOLDER


class ThrusterInterfaceNode(Node):
    def __init__(self):
        super().__init__('thruster_interface_node')

        self._timeout_s = self.declare_parameter(
            'command_timeout_s', 0.5, ParameterDescriptor(read_only=True)).value
        if not math.isfinite(self._timeout_s) or self._timeout_s <= 0:
            raise ValueError('command_timeout_s must be finite and positive')

        # Timer, service and subscriptions share the mutually exclusive default group.
        self._steady = Clock(clock_type=ClockType.STEADY_TIME)
        self._last_command_ns = None
        self._latched = False
        self._neutral_received_ns = None

        # check that servo kit is installed, otherwise PCA9685 can't communicate with thrusters
        if HARDWARE_AVAILABLE:
            self.kit = ServoKit(channels=16)  # default 50 Hz, fine for ESCs and the servo
            self.get_logger().info('PCA9685 detected, driving real hardware.')
        else:
            self.kit = None
            self.get_logger().warn(
                'adafruit_servokit not available -- thruster output disabled.')

        self._last_sent = {name: None for name in CHANNELS}
        self._failed_channels = set()
        self.initialize_escs()

        self._gripper_available = True
        # gripper setup: match the servo's pulse range, then start open
        if self.kit is not None:
            try:
                self.kit.servo[GRIPPER_CH].set_pulse_width_range(
                    GRIPPER_MIN_US, GRIPPER_MAX_US)
            except Exception as exc:
                self._trip(f'gripper setup failed: {exc}')
                self._gripper_available = False
        self._gripper_last = None
        self.set_gripper(GRIPPER_OPEN)

        # Keep only the newest pending command to limit stale input after a stall.
        self.create_subscription(
            ThrusterCommands, '/auv/thruster_commands', self.command_callback, 1)
        self.create_timer(0.02, self._watchdog, clock=self._steady)
        self.create_service(Trigger, '/auv/rearm_thrusters', self._rearm)

        # subscribes to gripper commands (fraction 0.0-1.0, clamped to calibrated limits)
        self.create_subscription(
            Float32, '/auv/gripper_command', self.gripper_callback, 10)

    def initialize_escs(self):
        self.get_logger().info(
            'Initializing thrusters -- should hear two beeps after power cycle')
        if not self._neutralize():
            self._trip('startup neutral write failed')

    def _send(self, name, angle, *, force=False):
        if not force and self._last_sent[name] == angle:
            return True
        if self.kit is None:
            return False
        try:
            self.kit.servo[CHANNELS[name]].angle = angle
        except Exception as exc:
            # A bus error can occur after the device accepted the write.
            # Treat the output as unknown, even if it was previously neutral.
            self._last_sent[name] = None
            if name not in self._failed_channels:
                self.get_logger().error(f'PWM write failed on {name}: {exc}')
                self._failed_channels.add(name)
            return False
        self._last_sent[name] = angle
        self._failed_channels.discard(name)
        return True

    def _neutralize(self, *, force=False):
        # Always attempt all eight channels, even if one write fails.
        success = True
        for name in CHANNELS:
            if not self._send(name, NEUTRAL, force=force):
                success = False
        return success

    def _trip(self, reason):
        self._neutral_received_ns = None
        if not self._latched:
            self._latched = True
            self.get_logger().error(f'Thruster watchdog latched: {reason}. Requesting neutral.')
            self._neutralize(force=True)

    def _expired(self, now, received):
        return received is not None and (now - received) / 1e9 >= self._timeout_s

    def _check_timeout(self, now):
        if not self._latched and self._expired(now, self._last_command_ns):
            self._trip('command timeout')

    def _watchdog(self):
        if self._latched:
            self._neutralize()  # retry only failed writes
        else:
            self._check_timeout(self._steady.now().nanoseconds)

    def command_callback(self, msg: ThrusterCommands):
        now = self._steady.now().nanoseconds
        # A late command may be dispatched before the next timer callback.
        self._check_timeout(now)
        angles = {name: getattr(msg, name, None) for name in CHANNELS}
        if not all(isinstance(a, (float, int)) and 60.0 <= a <= 120.0
                   and math.isfinite(a) for a in angles.values()):
            self._trip('invalid thruster command')
            return

        if self._latched:
            neutral = all(a == NEUTRAL for a in angles.values())
            self._neutral_received_ns = now if neutral and self._neutralize() else None
            return

        for name, angle in angles.items():
            if not self._send(name, angle):
                self._trip(f'PWM write failed on {name}')
                return
        self._last_command_ns = now

    def _rearm(self, request, response):
        now = self._steady.now().nanoseconds
        self._check_timeout(now)
        received = self._neutral_received_ns
        response.success = False
        if not self._latched:
            response.message = 'Watchdog is not latched.'
        elif received is None or self._expired(now, received):
            response.message = 'Send a fresh all-neutral command before rearming.'
        elif not self._neutralize(force=True):
            self._neutral_received_ns = None
            response.message = 'Neutral PWM write failed. Watchdog remains latched.'
        elif self._expired(self._steady.now().nanoseconds, received):
            response.message = 'Neutral command expired during PWM writes. Still latched.'
        else:
            self._last_command_ns = received
            self._neutral_received_ns = None
            self._latched = False
            response.success = True
            response.message = 'Thruster watchdog rearmed at neutral.'
            self.get_logger().info(response.message)
        return response

    def set_gripper(self, fraction):
        # clamp to the calibrated limits so a bad command can't stall the servo
        lo, hi = sorted((GRIPPER_OPEN, GRIPPER_CLOSED))
        clamped = max(lo, min(hi, fraction))
        if clamped != fraction:
            self.get_logger().warn(
                f'Gripper command {fraction:.3f} clamped to {clamped:.3f}')
        if clamped == self._gripper_last:
            return
        if not self._gripper_available:
            return
        if self.kit is not None:
            try:
                self.kit.servo[GRIPPER_CH].fraction = clamped
            except Exception as exc:
                self._gripper_last = None
                self._trip(f'gripper PWM write failed: {exc}')
                return
            self._gripper_last = clamped
        else:
            self.get_logger().info(f'[no hardware] gripper -> {clamped:.3f}')

    def gripper_callback(self, msg: Float32):
        self.set_gripper(msg.data)

    def destroy_node(self):
        # Best effort on orderly shutdown. A hard crash can bypass this method.
        self.get_logger().info('Shutting down -- returning all thrusters to neutral')
        self._neutralize(force=True)

        # Open the gripper so the servo isn't left squeezing at stall.
        self.get_logger().info('Shutting down -- opening gripper')
        self._gripper_last = None
        self.set_gripper(GRIPPER_OPEN)
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = ThrusterInterfaceNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
