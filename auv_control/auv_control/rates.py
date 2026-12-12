"""Rates of change for the PID derivative term.

pid_control_node.py feeds these into PID.update(measurement_rate=...), so the
D term reacts to how fast the vehicle is moving instead of how fast the error
changes. No ROS in this file, so it can be tested on any laptop
(see test/test_rates.py).

Why rates are worked out per sample and not per control tick: the EKF publishes
at 30 Hz and the Ping Sonar at 10 Hz, but the control loop runs at 20 Hz.
Differencing at control ticks would see the same sonar reading twice in a row
(a rate of zero), then a jump (twice the real rate).
"""

import math


def wrap_angle(a):
    """Angle wrapped to [-pi, pi)."""
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def body_to_euler_rates(roll, pitch, p, q, r):
    """Convert body angular velocity (p, q, r: what the gyro and the EKF's
    twist.angular report) into roll, pitch and yaw rates. They differ once
    the vehicle is tilted: yaw rate is not simply r at 10 deg of roll."""
    cos_pitch = math.cos(pitch)
    # Pitch never gets near +-90 deg on this vehicle; the floor only keeps the
    # division finite if the EKF ever reports something wild.
    if abs(cos_pitch) < 1e-3:
        cos_pitch = math.copysign(1e-3, cos_pitch)
    sin_roll, cos_roll = math.sin(roll), math.cos(roll)
    roll_rate = p + (q * sin_roll + r * cos_roll) * math.tan(pitch)
    pitch_rate = q * cos_roll - r * sin_roll
    yaw_rate = (q * sin_roll + r * cos_roll) / cos_pitch
    return roll_rate, pitch_rate, yaw_rate


class SampledRate:
    """Latest rate of change of one measured signal.

    Feed it every new sample with update_from_value() (it differences
    consecutive samples) or update_from_rate() (a rate a sensor measured, e.g.
    the gyro). get(now) returns that rate, or 0.0 when there is none to trust:
    no sample yet, the first sample after a gap, or no new sample for
    max_gap_s. Returning 0.0 lets the PID's filtered D term fade out instead of
    pushing on a rate that is no longer true.
    """

    def __init__(self, max_gap_s=0.2, wrap=False):
        self.max_gap_s = max_gap_s
        self.wrap = wrap            # True for angles: -179 deg to +179 deg is a 2 deg move
        self.reset()

    def reset(self):
        self._value = None
        self._t = None
        self._rate = None

    def update_from_value(self, value, t):
        if self._t is not None and t <= self._t:
            return              # same or older timestamp: nothing new to difference
        if self._t is not None and t - self._t <= self.max_gap_s:
            change = value - self._value
            if self.wrap:
                change = wrap_angle(change)
            self._rate = change / (t - self._t)
        else:
            self._rate = None   # first sample, or a gap: no rate across it
        self._value = value
        self._t = t

    def update_from_rate(self, rate, t):
        self._rate = rate
        self._t = t

    def get(self, now):
        if self._rate is None or now - self._t > self.max_gap_s:
            return 0.0
        return self._rate
