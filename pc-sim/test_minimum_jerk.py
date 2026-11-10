"""Pure-Python regression tests for the standalone quintic reference generator.

No Windows compiler, C controller, motor driver, dashboard or STM32 required.
Run from repository root:
    py -3 -m unittest discover -s pc-sim -p "test_minimum_jerk.py" -v
"""
import csv
import math
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from minimum_jerk import MinimumJerk, Reference, export_csv


class MinimumJerkTests(unittest.TestCase):
    def test_rest_to_rest_boundaries_and_clamping(self):
        p = MinimumJerk(start=0, end=5, duration=8)
        for time_s in (-3, 0):
            self.assertEqual(p.evaluate(time_s), Reference(0, 0, 0, 0))
        for time_s in (8, 12):
            self.assertEqual(p.evaluate(time_s), Reference(5, 0, 0, 0))
        self.assertEqual(p.end_time, 8)

    def test_midpoint_displacement_velocity_and_acceleration(self):
        p = MinimumJerk(0, 5, 8)
        ref = p.evaluate(4)
        self.assertAlmostEqual(ref.position, 2.5, places=12)
        self.assertAlmostEqual(ref.velocity, 1.875 * 5 / 8, places=12)
        self.assertAlmostEqual(ref.acceleration, 0, places=12)
        self.assertAlmostEqual(ref.jerk, -30 * 5 / 8**3, places=12)

    def test_negative_motion_and_nonzero_start_time(self):
        p = MinimumJerk(start=9, end=2, duration=3, start_time=10)
        self.assertEqual(p.evaluate(9), Reference(9, 0, 0, 0))
        self.assertEqual(p.evaluate(14), Reference(2, 0, 0, 0))
        halfway = p.evaluate(11.5)
        self.assertAlmostEqual(halfway.position, 5.5)
        self.assertLess(halfway.velocity, 0)
        self.assertAlmostEqual(halfway.acceleration, 0)

    def test_stationary_reference(self):
        p = MinimumJerk(1.2, 1.2, 3)
        for t in (0, .1, 1, 2.9, 3):
            self.assertEqual(p.evaluate(t), Reference(1.2, 0, 0, 0))

    def test_symmetry_and_maxima(self):
        p = MinimumJerk(0, 5, 8)
        for t in (.1, 1, 2, 3):
            a, b = p.evaluate(t), p.evaluate(8-t)
            self.assertAlmostEqual(a.position+b.position, 5, places=12)
            self.assertAlmostEqual(a.velocity, b.velocity, places=12)
            self.assertAlmostEqual(a.acceleration, -b.acceleration, places=12)
        sample = [p.evaluate(t/100) for t in range(801)]
        self.assertAlmostEqual(max(x.velocity for x in sample), 1.875*5/8)
        self.assertAlmostEqual(
            max(abs(x.acceleration) for x in sample),
            10/math.sqrt(3)*5/8**2, delta=.0001)

    def test_kinematic_derivative_consistency(self):
        p = MinimumJerk(1, -2, 4)
        h = .0001
        for t in (.2, 1.1, 2, 3.7):
            minus, zero, plus = (p.evaluate(t-h), p.evaluate(t),
                                 p.evaluate(t+h))
            self.assertAlmostEqual(
                (plus.position-minus.position)/(2*h),
                zero.velocity, delta=1e-7)
            self.assertAlmostEqual(
                (plus.velocity-minus.velocity)/(2*h),
                zero.acceleration, delta=1e-7)
            self.assertAlmostEqual(
                (plus.acceleration-minus.acceleration)/(2*h),
                zero.jerk, delta=1e-5)

    def test_sample_includes_exact_end_without_duplicate(self):
        p = MinimumJerk(0, 1, duration=1, start_time=2)
        points = list(p.sample(.3))
        self.assertEqual([t for t, _ in points], [2, 2.3, 2.6, 2.9, 3])
        self.assertEqual(points[-1], (3, Reference(1, 0, 0, 0)))
        evenly_divisible = list(p.sample(.25))
        self.assertEqual(len(evenly_divisible), 5)
        self.assertEqual(evenly_divisible[-1][0], 3)

    def test_invalid_inputs_rejected(self):
        invalid = (
            (0, 1, 0, 0), (0, 1, -1, 0),
            (0, 1, math.inf, 0), (math.nan, 1, 1, 0),
            (0, 1, 1, math.inf), (1e308, -1e308, 1, 0),
            (0, 1, 1e308, 1e308),
        )
        for values in invalid:
            with self.subTest(values=values):
                with self.assertRaises(ValueError):
                    MinimumJerk(*values)
        p = MinimumJerk(0, 1, 1)
        for invalid_time in (float("inf"), float("nan")):
            with self.assertRaises(ValueError):
                p.evaluate(invalid_time)
        for bad_step in (-1, 0, math.nan, math.inf, 1e-12):
            with self.assertRaises(ValueError):
                list(p.sample(bad_step))

    def test_csv_export_and_columns(self):
        with TemporaryDirectory() as directory:
            output = export_csv(
                MinimumJerk(0, 5, 1, start_time=3),
                Path(directory)/"nested"/"traj.csv", step_s=.3)
            with output.open(newline="", encoding="utf-8") as handle:
                reader = csv.DictReader(handle)
                self.assertEqual(reader.fieldnames,
                    ["time_s", "position_ref", "velocity_ref",
                     "acceleration_ref", "jerk_ref"])
                rows = list(reader)
            self.assertEqual(len(rows), 5)
            self.assertEqual(float(rows[0]["time_s"]), 3)
            self.assertEqual(float(rows[-1]["time_s"]), 4)
            self.assertEqual(float(rows[-1]["position_ref"]), 5)
            self.assertEqual(float(rows[-1]["velocity_ref"]), 0)


if __name__ == "__main__":
    unittest.main()
