"""Tests for the PID class, mainly its derivative term. No ROS needed.

From the repository root:  python3 -m unittest discover -s auv_control/test -v
"""
import math
import os
import random
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from auv_control.pid import PID  # noqa: E402

DT = 0.05   # pid_control_node runs at 20 Hz


def d_only(kd=1.0, d_tau=0.0):
    """A PID with only the D term, wide limits so nothing clamps."""
    return PID(kp=0.0, ki=0.0, kd=kd, output_limits=(-100.0, 100.0), d_tau=d_tau)


class DerivativeTests(unittest.TestCase):
    def test_setpoint_step_does_not_kick_the_d_term(self):
        # A dive step: the setpoint jumps 1.5 m while the vehicle hasn't moved.
        pid = PID(kp=1.0, ki=0.0, kd=1.0, output_limits=(-100.0, 100.0))
        pid.update(setpoint=0.0, measurement=0.0, dt=DT)
        out = pid.update(setpoint=-1.5, measurement=0.0, dt=DT)
        self.assertAlmostEqual(out, -1.5)   # P only; the old error-based D added -30

    def test_d_term_opposes_motion(self):
        pid = d_only(kd=2.0)
        pid.update(setpoint=0.0, measurement=0.0, dt=DT)
        out = pid.update(setpoint=0.0, measurement=0.1, dt=DT)   # moving up at 2 m/s
        self.assertAlmostEqual(out, -2.0 * 2.0)

    def test_unfiltered_matches_the_textbook_derivative_while_the_setpoint_is_still(self):
        pid = d_only(kd=0.5)
        ms = [0.0, 0.02, 0.05, 0.04, 0.10]
        outs = [pid.update(setpoint=0.3, measurement=m, dt=DT) for m in ms]
        for k in range(1, len(ms)):
            error_rate = ((0.3 - ms[k]) - (0.3 - ms[k - 1])) / DT
            self.assertAlmostEqual(outs[k], 0.5 * error_rate)

    def test_filter_settles_on_the_true_rate(self):
        pid = d_only(kd=1.0, d_tau=0.1)
        rate = 0.2
        outs = [pid.update(setpoint=0.0, measurement=rate * DT * k, dt=DT) for k in range(40)]
        self.assertAlmostEqual(outs[1], -rate * DT / (0.1 + DT))   # a third of the way at first
        self.assertAlmostEqual(outs[-1], -rate, places=4)         # after 2 s (20 time constants)

    def test_filter_cuts_noise(self):
        rng = random.Random(0)
        noise = [rng.gauss(0.0, 0.01) for _ in range(4000)]   # 1 cm depth noise

        def d_rms(d_tau):
            pid = d_only(kd=1.0, d_tau=d_tau)
            outs = [pid.update(setpoint=0.0, measurement=n, dt=DT) for n in noise][10:]
            return math.sqrt(sum(o * o for o in outs) / len(outs))

        raw, filtered = d_rms(0.0), d_rms(0.1)
        self.assertAlmostEqual(raw, 0.01 * math.sqrt(2) / DT, delta=0.03)   # ~0.28
        self.assertLess(filtered, raw / 3)

    def test_measurement_rate_is_used_instead_of_differencing(self):
        pid = d_only(kd=1.0)
        pid.update(setpoint=0.0, measurement=0.0, dt=DT)
        # the measurement jumps (a noisy sample) but the caller says the true rate is 0.3
        out = pid.update(setpoint=0.0, measurement=5.0, dt=DT, measurement_rate=0.3)
        self.assertAlmostEqual(out, -0.3)

    def test_setpoint_rate_cancels_braking_during_a_commanded_turn(self):
        pid = d_only(kd=1.0)
        out = pid.update(setpoint=0.0, measurement=0.0, dt=DT, measurement_rate=0.5, setpoint_rate=0.5)
        self.assertAlmostEqual(out, 0.0)   # moving exactly as commanded: nothing to brake

    def test_reset_clears_the_derivative(self):
        pid = d_only(kd=1.0, d_tau=0.1)
        for k in range(10):
            pid.update(setpoint=0.0, measurement=0.1 * k, dt=DT)
        pid.reset()
        # first step after a reset has no previous sample: no D, even far from the old value
        self.assertAlmostEqual(pid.update(setpoint=0.0, measurement=-3.0, dt=DT), 0.0)


class BasicTests(unittest.TestCase):
    def test_zero_or_negative_dt_returns_zero(self):
        pid = PID(kp=1.0, ki=1.0, kd=1.0)
        self.assertEqual(pid.update(setpoint=1.0, measurement=0.0, dt=0.0), 0.0)
        self.assertEqual(pid.update(setpoint=1.0, measurement=0.0, dt=-0.1), 0.0)

    def test_output_is_clamped(self):
        pid = PID(kp=10.0, ki=0.0, kd=0.0)
        self.assertEqual(pid.update(setpoint=1.0, measurement=0.0, dt=DT), 1.0)
        self.assertEqual(pid.update(setpoint=-1.0, measurement=0.0, dt=DT), -1.0)


if __name__ == '__main__':
    unittest.main()
