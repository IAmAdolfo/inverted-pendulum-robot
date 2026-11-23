"""Standalone tests for the first encoder-only yaw estimation milestone.

Run: py -3 -m unittest discover -s pc-sim -p 'test_yaw_odometry.py'
"""
import math
import unittest
from yaw_odometry import EncoderOdometry, TRACK_WIDTH_M


class TestYawOdometry(unittest.TestCase):
    def setUp(self):
        self.o = EncoderOdometry(0.0485, 1920)

    def test_nominal_geometry(self):
        self.assertAlmostEqual(TRACK_WIDTH_M, 0.4064)
        self.assertAlmostEqual(self.o.radius_m * 2, 0.097)

    def test_straight_motion(self):
        self.o.update(1920, 1920, 1.0)
        self.assertAlmostEqual(self.o.yaw_rad, 0)
        self.assertAlmostEqual(self.o.y_m, 0)
        self.assertAlmostEqual(self.o.x_m, 2 * math.pi * 0.0485)

    def test_right_turn_in_place(self):
        # Positive left and negative right travel produce negative heading.
        self.o.update(1000, -1000, 1.0)
        self.assertLess(self.o.yaw_rad, 0)
        self.assertAlmostEqual(self.o.x_m, 0)
        self.assertAlmostEqual(self.o.y_m, 0)
        self.assertAlmostEqual(self.o.yaw_rate_rad_s, self.o.yaw_rad)

    def test_differential_turn_and_reset(self):
        self.o.update(1000, 1500, 0.5)
        self.assertGreater(self.o.yaw_rad, 0)
        self.assertGreater(self.o.x_m, 0)
        self.assertGreater(self.o.y_m, 0)
        self.o.reset()
        self.assertEqual(self.o.snapshot()['heading_deg'], 0)
        self.assertEqual(self.o.snapshot()['left_encoder_counts'], 0)

    def test_reject_invalid_samples(self):
        with self.assertRaises(ValueError):
            self.o.update(1, 2, 0)
        with self.assertRaises(ValueError):
            self.o.update(1.5, 2, 0.01)


if __name__ == '__main__':
    unittest.main()
