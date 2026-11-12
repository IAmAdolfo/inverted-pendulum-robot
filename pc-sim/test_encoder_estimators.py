"""No-hardware regression tests for encoder_estimator_benchmark.py."""
import math
import tempfile
import unittest
from pathlib import Path

from encoder_estimator_benchmark import (
    AlphaBetaEstimator, DT, LowPassEstimator, METERS_PER_COUNT,
    RawEstimator, SCENARIOS, WindowEstimator, candidates, evaluate,
    run, synthesize, truth_velocity,
)


class EncoderEstimatorTests(unittest.TestCase):
    def test_stationary_counts_return_zero(self):
        for estimator in candidates().values():
            estimator.update(1000, 0)
            for _ in range(30):
                self.assertAlmostEqual(estimator.update(1000, DT), 0, places=12)

    def test_raw_signed_velocity_and_actual_dt(self):
        est = RawEstimator()
        self.assertEqual(est.update(1000, 0), 0)
        self.assertAlmostEqual(est.update(1004, .01), 4 * METERS_PER_COUNT / .01)
        self.assertAlmostEqual(est.update(1002, .02), -2 * METERS_PER_COUNT / .02)

    def test_current_lowpass_30ms_coefficient(self):
        est = LowPassEstimator(.03)
        est.update(0, 0)
        raw = METERS_PER_COUNT / DT
        self.assertAlmostEqual(est.update(1, DT), .25 * raw)
        self.assertAlmostEqual(est.update(2, DT), (.25 + .75 * .25) * raw)

    def test_window_position_difference(self):
        est = WindowEstimator(2)
        est.update(100, 0)
        est.update(101, .008)
        self.assertAlmostEqual(est.update(104, .012), 4 * METERS_PER_COUNT / .020)
        self.assertAlmostEqual(est.update(105, .010), 4 * METERS_PER_COUNT / .022)

    def test_alpha_beta_bidirectional_and_bounded(self):
        est = AlphaBetaEstimator(.3, .05)
        est.update(0, 0)
        values = [est.update(k, DT) for k in range(1, 100)]
        self.assertTrue(all(math.isfinite(v) for v in values))
        self.assertGreater(values[-1], 0)
        values = [est.update(100-k, DT) for k in range(1, 200)]
        self.assertLess(values[-1], 0)

    def test_repeatable_seed_and_nonzero_jitter(self):
        a = synthesize("accelerate", seed=31)
        b = synthesize("accelerate", seed=31)
        c = synthesize("accelerate", seed=32)
        self.assertEqual(a, b)
        self.assertNotEqual(a, c)
        self.assertTrue(any(abs(row[1] - DT) > 1e-6 for row in a[1:-1]))

    def test_scenarios_and_results_are_finite(self):
        for scenario in SCENARIOS:
            traces, summary = evaluate(scenario)
            self.assertGreater(len(traces), 350)
            self.assertEqual(len(summary), len(candidates()))
            self.assertTrue(all(row["time_s"] >= 0 for row in traces))
            for stats in summary.values():
                self.assertTrue(all(math.isfinite(v) and v >= 0 for v in stats.values()))
        self.assertEqual(truth_velocity("stationary", 2), 0)

    def test_low_speed_quantization_is_visible(self):
        traces, _ = evaluate("creep", jitter_s=0)
        raw = [row["raw"] for row in traces[40:]]
        self.assertTrue(any(v == 0 for v in raw))
        self.assertTrue(any(v > 0 for v in raw))

    def test_noise_injection_is_deterministic(self):
        a = synthesize("stationary", seed=1, count_glitch_probability=1)
        b = synthesize("stationary", seed=1, count_glitch_probability=1)
        self.assertEqual(a, b)
        self.assertTrue(any(row[2] != 0 for row in a[1:]))

    def test_invalid_parameters_rejected(self):
        with self.assertRaises(ValueError):
            synthesize("accelerate", jitter_s=.01)
        with self.assertRaises(ValueError):
            synthesize("other")
        with self.assertRaises(ValueError):
            WindowEstimator(0)
        with self.assertRaises(ValueError):
            AlphaBetaEstimator(0, .2)
        with self.assertRaises(ValueError):
            LowPassEstimator(-.01)

    def test_csv_outputs(self):
        with tempfile.TemporaryDirectory() as temp:
            summary = run(Path(temp))
            self.assertEqual(len(summary), len(SCENARIOS) * len(candidates()))
            path = Path(temp) / "encoder_estimator_summary.csv"
            self.assertTrue(path.is_file())
            self.assertIn("lowpass_30ms_current", path.read_text())
            self.assertTrue((Path(temp) / "encoder_reverse.csv").exists())


if __name__ == "__main__":
    unittest.main()
