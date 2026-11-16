"""Unit tests for simulation-only yaw guidance (no STM32 or C compiler)."""
import math
import unittest

from yaw_guidance import (MinimumJerkHeading, YawController, YawGains,
                          Drivetrain, allocate_balance_first, wrap_angle)


class YawGuidanceTests(unittest.TestCase):
    def setUp(self):
        self.d = Drivetrain(track_width_m=0.35, wheel_radius_m=0.0485,
                            wheel_torque_per_amp_Nm=0.2496238182,
                            motors_per_side=2)

    def test_right_turn_endpoints(self):
        t = MinimumJerkHeading(0, -math.pi/2, 5)
        first, mid, end = t.evaluate(0), t.evaluate(2.5), t.evaluate(5)
        self.assertEqual(first.heading_rad, 0)
        self.assertAlmostEqual(mid.heading_rad, -math.pi/4)
        self.assertAlmostEqual(end.heading_rad, -math.pi/2)
        self.assertEqual(end.yaw_rate_rad_s, 0)
        self.assertEqual(end.yaw_accel_rad_s2, 0)
        self.assertTrue(end.completed)
        self.assertFalse(mid.completed)
        self.assertLess(mid.yaw_rate_rad_s, 0)

    def test_left_turn_and_continuity(self):
        t = MinimumJerkHeading(.4, math.pi/2, 6, 1)
        self.assertAlmostEqual(t.evaluate(4).heading_rad, .4+math.pi/4)
        self.assertEqual(t.evaluate(0).yaw_rate_rad_s, 0)
        self.assertEqual(t.evaluate(8).yaw_rate_rad_s, 0)
        h = 1e-5
        a, b = t.evaluate(3-h), t.evaluate(3+h)
        self.assertAlmostEqual((b.heading_rad-a.heading_rad)/(2*h),
                               t.evaluate(3).yaw_rate_rad_s, delta=1e-8)

    def test_heading_wrap(self):
        self.assertAlmostEqual(wrap_angle(math.radians(359)),
                               math.radians(-1))
        ref = MinimumJerkHeading(math.radians(179), math.radians(4), 5).evaluate(5)
        controller = YawController(YawGains(2, 1, 1, 10))
        self.assertGreater(controller.command(ref, math.radians(-179), 0), 0)

    def test_command_is_clamped(self):
        c = YawController(YawGains(50, 2, 1, .6))
        ref = MinimumJerkHeading(0, -math.pi/2, 5).evaluate(5)
        self.assertAlmostEqual(c.command(ref, 0, 0), -.6)

    def test_straight_balance_force_preserved(self):
        a = allocate_balance_first(8, 0, 1.375, 1.375, self.d)
        self.assertAlmostEqual(a.force_left_N + a.force_right_N, 8)
        self.assertAlmostEqual(a.moment_applied_Nm, 0)
        self.assertFalse(a.turning_limited)

    def test_right_turn_direction(self):
        a = allocate_balance_first(0, -.5, 1.375, 1.375, self.d)
        self.assertGreater(a.force_left_N, 0)
        self.assertLess(a.force_right_N, 0)
        self.assertAlmostEqual(a.moment_applied_Nm, -.5)
        self.assertFalse(a.turning_limited)

    def test_turning_yields_before_balance(self):
        a = allocate_balance_first(12, -10, 1.375, 1.375, self.d)
        self.assertAlmostEqual(a.force_left_N + a.force_right_N, 12)
        self.assertLessEqual(abs(a.motor_current_left_A), 1.375+1e-9)
        self.assertLessEqual(abs(a.motor_current_right_A), 1.375+1e-9)
        self.assertTrue(a.turning_limited)

    def test_unachievable_balance_returns_shortfall(self):
        a = allocate_balance_first(100, 1, 1.375, 1.375, self.d)
        self.assertAlmostEqual(a.moment_applied_Nm, 0)
        self.assertGreater(a.balance_force_shortfall_N, 0)
        self.assertLessEqual(abs(a.motor_current_left_A), 1.375+1e-9)
        self.assertLessEqual(abs(a.motor_current_right_A), 1.375+1e-9)

    def test_asymmetric_budget(self):
        a = allocate_balance_first(8, -3, .5, 1.375, self.d)
        self.assertAlmostEqual(a.force_left_N + a.force_right_N, 8)
        self.assertLessEqual(abs(a.motor_current_left_A), .5 + 1e-8)
        self.assertLessEqual(abs(a.motor_current_right_A), 1.375 + 1e-8)

    def test_zero_budget(self):
        a = allocate_balance_first(0, 1, 0, 0, self.d)
        self.assertEqual(a.moment_applied_Nm, 0)
        self.assertTrue(a.turning_limited)
        self.assertEqual(a.motor_current_left_A, 0)

    def test_invalid_values(self):
        with self.assertRaises(ValueError):
            MinimumJerkHeading(turn_rad=float('nan'))
        with self.assertRaises(ValueError):
            Drivetrain(0, .05, .2)
        with self.assertRaises(ValueError):
            allocate_balance_first(1, 1, -1, 1, self.d)
        with self.assertRaises(ValueError):
            YawGains(1, 1, 0, 2)


if __name__ == '__main__':
    unittest.main()
