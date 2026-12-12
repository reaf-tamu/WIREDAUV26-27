"""
pid_control_node.py

Runs the PID loops for all attitude/depth/altitude/surge axes. Sensor
feedback and gains are wired up for all of them, but actuation/sensor
readiness differs:

  - yaw hold: REAL sensor feedback (VN-100 -> EKF), AND the allocator has
    real (if still bench-unverified) yaw mixing -- see
    thruster_allocator_node.py.

  - surge hold: closed-loop structure is real, but current_surge_velocity
    comes from /odometry/filtered's twist.linear.x, which is only
    meaningful once the DVL is fused into the EKF (odom0 in
    auv_localization/config/ekf.yaml).

  - depth hold: real state placeholder only -- no pressure sensor wired
    in yet, so /odometry/filtered's z means nothing right now.

  - altitude hold: SEPARATE from depth -- reads directly from the Ping
    Sonar's range topic, NOT from the EKF (altitude is never fused into
    the EKF's position estimate; see docs discussion). Only one of
    depth_pid / altitude_pid drives the vertical thrusters at a time,
    chosen by Setpoint.use_altitude_hold, since running both at once would
    mean two controllers fighting over the same thrusters.
    TODO: verify the actual Ping Sonar range topic name/type once that
    driver is running -- placeholder below is a guess (sensor_msgs/Range
    is the standard ROS2 type for a single-beam rangefinder, but the exact
    topic name needs confirming with `ros2 topic list` against the real
    ping_sonar_ros driver).

  - roll hold / pitch hold: real sensor feedback exists, but the allocator
    doesn't mix torque.x/torque.y into anything yet (vertical thruster
    corner positions unconfirmed) -- publishing these currently has no
    physical effect.

Sway is not implemented -- not physically possible with this thruster
layout.

Derivative (D) term: every loop's D acts on how fast the vehicle is moving,
not on how fast the error changes, and is low-pass filtered (<axis>_d_tau in
pid_gains.yaml). Where that rate comes from:
  - roll / pitch / yaw: differenced from the EKF orientation, wrapped so
    crossing +-180 deg isn't a 360 deg jump. With use_gyro_for_derivative,
    the EKF's angular velocity (VN-100 gyro) is used instead -- far less
    noisy, but bench-check its sign first (a flipped sign makes D push the
    wrong way and the vehicle oscillates).
  - depth: differenced from the EKF z (the EKF's own z velocity is in the
    body frame and means nothing until the pressure sensor is fused).
  - altitude: differenced from the sonar readings as they arrive (10 Hz),
    not at control ticks (20 Hz).
  - surge: the PID differences the measurement itself (surge_kd is 0 for now).
Each rate is worked out per incoming sample (see rates.py). With no new
sample for derivative_max_gap_s, the rate counts as zero and D fades out.
Numbers and test results: docs/references/derivative-filtering.md.

Subscribes:
  /odometry/filtered  (nav_msgs/Odometry)
  /auv/setpoint        (auv_msgs/Setpoint)
  /ping1d/range        (sensor_msgs/Range) -- TODO: confirm real topic name
Publishes:
  /auv/wrench          (geometry_msgs/Wrench)
"""

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Wrench
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Range
from auv_msgs.msg import Setpoint

from auv_control.pid import PID
from auv_control.rates import SampledRate, body_to_euler_rates

# converts quaternions to each euler angle
def quaternion_to_yaw(q):
    """Extract yaw (rotation about Z) from a quaternion, in radians."""
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def quaternion_to_roll(q):
    """Extract roll (rotation about X) from a quaternion, in radians."""
    sinr_cosp = 2.0 * (q.w * q.x + q.y * q.z)
    cosr_cosp = 1.0 - 2.0 * (q.x * q.x + q.y * q.y)
    return math.atan2(sinr_cosp, cosr_cosp)


def quaternion_to_pitch(q):
    """Extract pitch (rotation about Y) from a quaternion, in radians."""
    sinp = 2.0 * (q.w * q.y - q.z * q.x)
    sinp = max(-1.0, min(1.0, sinp))
    return math.asin(sinp)

# ensures robot takes shortest angle path (2 degrees vs 358 degrees)
def shortest_angle_diff(target, current):
    """Angle difference wrapped to [-pi, pi]."""
    diff = target - current
    while diff > math.pi:
        diff -= 2.0 * math.pi
    while diff < -math.pi:
        diff += 2.0 * math.pi
    return diff


class PIDControlNode(Node):
    def __init__(self):
        super().__init__('pid_control_node')

        # default parameter values (set to 0)
        self.declare_parameter('roll_kp', 0.0)
        self.declare_parameter('roll_ki', 0.0)
        self.declare_parameter('roll_kd', 0.0)
        self.declare_parameter('pitch_kp', 0.0)
        self.declare_parameter('pitch_ki', 0.0)
        self.declare_parameter('pitch_kd', 0.0)
        self.declare_parameter('yaw_kp', 0.0)
        self.declare_parameter('yaw_ki', 0.0)
        self.declare_parameter('yaw_kd', 0.0)
        self.declare_parameter('depth_kp', 0.0)
        self.declare_parameter('depth_ki', 0.0)
        self.declare_parameter('depth_kd', 0.0)
        self.declare_parameter('altitude_kp', 0.0)
        self.declare_parameter('altitude_ki', 0.0)
        self.declare_parameter('altitude_kd', 0.0)
        self.declare_parameter('surge_kp', 0.0)
        self.declare_parameter('surge_ki', 0.0)
        self.declare_parameter('surge_kd', 0.0)
        # derivative filter time constants (s), 0 = unfiltered -- see pid_gains.yaml
        self.declare_parameter('roll_d_tau', 0.1)
        self.declare_parameter('pitch_d_tau', 0.1)
        self.declare_parameter('yaw_d_tau', 0.1)
        self.declare_parameter('depth_d_tau', 0.1)
        self.declare_parameter('altitude_d_tau', 0.1)
        self.declare_parameter('surge_d_tau', 0.1)
        self.declare_parameter('use_gyro_for_derivative', False)
        self.declare_parameter('derivative_max_gap_s', 0.2)

        # read parameters from yaml file
        self.roll_pid = PID(
            kp=self.get_parameter('roll_kp').value,
            ki=self.get_parameter('roll_ki').value,
            kd=self.get_parameter('roll_kd').value,
            output_limits=(-1.0, 1.0),
            d_tau=self.get_parameter('roll_d_tau').value
        )
        self.pitch_pid = PID(
            kp=self.get_parameter('pitch_kp').value,
            ki=self.get_parameter('pitch_ki').value,
            kd=self.get_parameter('pitch_kd').value,
            output_limits=(-1.0, 1.0),
            d_tau=self.get_parameter('pitch_d_tau').value
        )
        self.yaw_pid = PID(
            kp=self.get_parameter('yaw_kp').value,
            ki=self.get_parameter('yaw_ki').value,
            kd=self.get_parameter('yaw_kd').value,
            output_limits=(-1.0, 1.0),
            d_tau=self.get_parameter('yaw_d_tau').value
        )
        self.depth_pid = PID(
            kp=self.get_parameter('depth_kp').value,
            ki=self.get_parameter('depth_ki').value,
            kd=self.get_parameter('depth_kd').value,
            output_limits=(-1.0, 1.0),
            d_tau=self.get_parameter('depth_d_tau').value
        )
        self.altitude_pid = PID(
            kp=self.get_parameter('altitude_kp').value,
            ki=self.get_parameter('altitude_ki').value,
            kd=self.get_parameter('altitude_kd').value,
            output_limits=(-1.0, 1.0),
            d_tau=self.get_parameter('altitude_d_tau').value
        )
        self.surge_pid = PID(
            kp=self.get_parameter('surge_kp').value,
            ki=self.get_parameter('surge_ki').value,
            kd=self.get_parameter('surge_kd').value,
            output_limits=(-1.0, 1.0),
            d_tau=self.get_parameter('surge_d_tau').value
        )

        # rates of change for the D terms, worked out per incoming sample
        self.use_gyro_for_derivative = self.get_parameter('use_gyro_for_derivative').value
        max_gap_s = self.get_parameter('derivative_max_gap_s').value
        self.roll_rate = SampledRate(max_gap_s, wrap=True)
        self.pitch_rate = SampledRate(max_gap_s, wrap=True)
        self.yaw_rate = SampledRate(max_gap_s, wrap=True)
        self.depth_rate = SampledRate(max_gap_s)
        self.altitude_rate = SampledRate(max_gap_s)

        # actual values (initialize to 0)
        self.current_roll = 0.0
        self.current_pitch = 0.0
        self.current_yaw = 0.0
        self.current_depth = 0.0
        self.current_altitude = 0.0  # from sonar directly, NOT the EKF
        self.current_surge_velocity = 0.0  # from EKF twist -- meaningless until DVL is fused in

        # target values (initialize to 0)
        self.setpoint_roll = 0.0
        self.setpoint_pitch = 0.0
        self.setpoint_yaw = 0.0
        self.setpoint_depth = 0.0
        self.setpoint_altitude = 0.0
        self.setpoint_surge_velocity = 0.0
        self.use_altitude_hold = False  # picks depth_pid vs altitude_pid for the vertical axis

        self.last_time = self.get_clock().now()

        # subscribe to odometry, where current positions are published
        self.create_subscription(Odometry, '/odometry/filtered', self.odom_callback, 10)
        # subscribe to setpoint, where target positions are published
        self.create_subscription(Setpoint, '/auv/setpoint', self.setpoint_callback, 10)
        # subscribe to pinger data, since odometry only in
        self.create_subscription(Range, '/ping1d/range', self.range_callback, qos_profile_sensor_data)
        self.wrench_pub = self.create_publisher(Wrench, '/auv/wrench', 10)

        self.timer = self.create_timer(0.05, self.control_loop)  # 20 Hz
      
    def _now(self):
        return self.get_clock().now().nanoseconds / 1e9

    # callback functions called when data arrives on the topic
    # stores all important fields in msg for program to use
    def odom_callback(self, msg: Odometry):
        now = self._now()
        self.current_roll = quaternion_to_roll(msg.pose.pose.orientation)
        self.current_pitch = quaternion_to_pitch(msg.pose.pose.orientation)
        self.current_yaw = quaternion_to_yaw(msg.pose.pose.orientation)
        self.current_depth = msg.pose.pose.position.z
        self.current_surge_velocity = msg.twist.twist.linear.x

        if self.use_gyro_for_derivative:
            w = msg.twist.twist.angular   # body frame (base_link), from the VN-100 gyro via the EKF
            roll_rate, pitch_rate, yaw_rate = body_to_euler_rates(
                self.current_roll, self.current_pitch, w.x, w.y, w.z)
            self.roll_rate.update_from_rate(roll_rate, now)
            self.pitch_rate.update_from_rate(pitch_rate, now)
            self.yaw_rate.update_from_rate(yaw_rate, now)
        else:
            self.roll_rate.update_from_value(self.current_roll, now)
            self.pitch_rate.update_from_value(self.current_pitch, now)
            self.yaw_rate.update_from_value(self.current_yaw, now)
        self.depth_rate.update_from_value(self.current_depth, now)

    def range_callback(self, msg: Range):
        # Altitude comes straight from the sonar -- deliberately never
        # touches the EKF. See module docstring for why.
        self.current_altitude = msg.range
        self.altitude_rate.update_from_value(msg.range, self._now())

    def setpoint_callback(self, msg: Setpoint):
        self.setpoint_roll = quaternion_to_roll(msg.desired_pose.orientation)
        self.setpoint_pitch = quaternion_to_pitch(msg.desired_pose.orientation)
        self.setpoint_yaw = quaternion_to_yaw(msg.desired_pose.orientation)
        self.setpoint_depth = msg.desired_pose.position.z
        self.setpoint_surge_velocity = msg.desired_velocity.linear.x
        self.use_altitude_hold = msg.use_altitude_hold
        # When in altitude mode, the setpoint's z field is repurposed to
        # mean "desired altitude" rather than "desired depth" -- avoids
        # needing a second position field in the message.
        if self.use_altitude_hold:
            self.setpoint_altitude = msg.desired_pose.position.z

    def control_loop(self):
        now = self.get_clock().now()
        dt = (now - self.last_time).nanoseconds / 1e9
        self.last_time = now
        if dt <= 0.0:
            return

        now_s = now.nanoseconds / 1e9

        # PID outputs scale of -1 to 1, indicating how to push value in given direction
        # Angles go in as measurement = -wrapped error, so the PID's error is the
        # short way round. Their measurement_rate is the vehicle's own turn rate, so
        # the D term ignores the setpoint moving (no kick when a turn starts).
        roll_error = shortest_angle_diff(self.setpoint_roll, self.current_roll)
        roll_output = self.roll_pid.update(setpoint=0.0, measurement=-roll_error, dt=dt,
                                           measurement_rate=self.roll_rate.get(now_s))

        pitch_error = shortest_angle_diff(self.setpoint_pitch, self.current_pitch)
        pitch_output = self.pitch_pid.update(setpoint=0.0, measurement=-pitch_error, dt=dt,
                                             measurement_rate=self.pitch_rate.get(now_s))

        yaw_error = shortest_angle_diff(self.setpoint_yaw, self.current_yaw)
        yaw_output = self.yaw_pid.update(setpoint=0.0, measurement=-yaw_error, dt=dt,
                                         measurement_rate=self.yaw_rate.get(now_s))

        surge_output = self.surge_pid.update(
            setpoint=self.setpoint_surge_velocity,
            measurement=self.current_surge_velocity, dt=dt)

        # Only one of these ever drives the thrusters -- see module
        # docstring for why running both at once would be unsafe.
        if self.use_altitude_hold:
            vertical_output = self.altitude_pid.update(
                setpoint=self.setpoint_altitude,
                measurement=self.current_altitude, dt=dt,
                measurement_rate=self.altitude_rate.get(now_s))
            # Reset the one NOT currently active, so its integral term
            # doesn't sit accumulating stale error while unused -- avoids
            # a sudden kick if control ever switches back mid-mission.
            self.depth_pid.reset()
        else:
            vertical_output = self.depth_pid.update(
                setpoint=self.setpoint_depth,
                measurement=self.current_depth, dt=dt,
                measurement_rate=self.depth_rate.get(now_s))
            self.altitude_pid.reset()

        # Wrench is build in msg, not the best naming convention for what we are using, maybe make a custom msg at some point
        # use Wrench to send PID outputs onto topic for thruster allocation
        wrench = Wrench()
        wrench.force.x = surge_output
        wrench.force.y = 0.0                  # sway not achievable
        wrench.force.z = vertical_output
        wrench.torque.x = roll_output         
        wrench.torque.y = pitch_output        
        wrench.torque.z = yaw_output

        self.wrench_pub.publish(wrench)


def main(args=None):
    rclpy.init(args=args)
    node = PIDControlNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
