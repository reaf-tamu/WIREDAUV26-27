"""Tests for rates.py (the rates fed to the PID derivative term). No ROS needed.

From the repository root:  python3 -m unittest discover -s auv_control/test -v
"""
import math
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from auv_control.rates import SampledRate, body_to_euler_rates, wrap_angle  # noqa: E402


class SampledRateTests(unittest.TestCase):
    def test_rate_from_consecutive_samples_uses_their_own_spacing(self):
        r = SampledRate()
        r.update_from_value(1.00, t=0.0)
        r.update_from_value(1.03, t=0.1)        # sonar at 10 Hz: 0.3 m/s
        self.assertAlmostEqual(r.get(now=0.12), 0.3)
        self.assertAlmostEqual(r.get(now=0.17), 0.3)   # a control tick with no new sample: same rate, not 0

    def test_no_rate_from_a_single_sample(self):
        r = SampledRate()
        r.update_from_value(1.0, t=0.0)
        self.assertEqual(r.get(now=0.01), 0.0)

    def test_angles_wrap_across_180_degrees(self):
        r = SampledRate(wrap=True)
        r.update_from_value(math.radians(179.0), t=0.0)
        r.update_from_value(math.radians(-179.0), t=0.1)    # 2 deg left, not 358 deg right
        self.assertAlmostEqual(r.get(now=0.1), math.radians(20.0))

    def test_no_rate_across_a_gap(self):
        r = SampledRate(max_gap_s=0.2)
        r.update_from_value(0.0, t=0.0)
        r.update_from_value(1.0, t=1.0)          # odometry was gone for 1 s
        self.assertEqual(r.get(now=1.0), 0.0)
        r.update_from_value(1.01, t=1.05)        # next sample after the gap: rates resume
        self.assertAlmostEqual(r.get(now=1.05), 0.2)

    def test_rate_counts_as_zero_once_samples_stop(self):
        r = SampledRate(max_gap_s=0.2)
        r.update_from_value(0.0, t=0.0)
        r.update_from_value(0.01, t=0.05)
        self.assertAlmostEqual(r.get(now=0.2), 0.2)
        self.assertEqual(r.get(now=0.3), 0.0)    # 0.25 s since the last sample

    def test_repeated_timestamp_is_ignored(self):
        r = SampledRate()
        r.update_from_value(0.0, t=0.0)
        r.update_from_value(0.01, t=0.05)
        r.update_from_value(0.50, t=0.05)        # duplicate message
        self.assertAlmostEqual(r.get(now=0.05), 0.2)

    def test_measured_rate_is_passed_through_while_fresh(self):
        r = SampledRate(max_gap_s=0.2)
        r.update_from_rate(-0.4, t=1.0)
        self.assertEqual(r.get(now=1.1), -0.4)
        self.assertEqual(r.get(now=1.3), 0.0)

    def test_reset_forgets_everything(self):
        r = SampledRate()
        r.update_from_value(0.0, t=0.0)
        r.update_from_value(0.01, t=0.05)
        r.reset()
        self.assertEqual(r.get(now=0.05), 0.0)
        r.update_from_value(5.0, t=0.1)
        self.assertEqual(r.get(now=0.1), 0.0)    # first sample after a reset


class AngleTests(unittest.TestCase):
    def test_body_rates_equal_euler_rates_when_level(self):
        for got, want in zip(body_to_euler_rates(0.0, 0.0, 0.1, 0.2, 0.3), (0.1, 0.2, 0.3)):
            self.assertAlmostEqual(got, want)

    def test_yaw_rate_when_rolled(self):
        # rolled 90 deg: the body's q axis points along world vertical, so q is the yaw rate
        roll_rate, pitch_rate, yaw_rate = body_to_euler_rates(math.pi / 2, 0.0, 0.0, 0.3, 0.0)
        self.assertAlmostEqual(yaw_rate, 0.3)
        self.assertAlmostEqual(pitch_rate, 0.0)

    def test_wrap_angle(self):
        self.assertAlmostEqual(wrap_angle(math.radians(190.0)), math.radians(-170.0))
        self.assertAlmostEqual(wrap_angle(math.radians(-190.0)), math.radians(170.0))


if __name__ == '__main__':
    unittest.main()
