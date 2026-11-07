"""Focused regression checks for the headless evaluation CSV.

Requires the same Windows C compiler as the live simulator. These tests do not
connect to, flash, or control any hardware.
"""
import csv
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import native
from controller_sweep import (
    FIELDNAMES, POLICIES, run_case, validate_case, write_sweep,
)
from compare_controllers import chart_svg, write_report


class SweepTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.controller = native.build()

    def test_zero_lean_recovers_in_every_policy(self):
        for policy in POLICIES:
            with self.subTest(policy=policy):
                row = run_case(self.controller, 0, 11.1, policy, duration=1.2)
                self.assertEqual(row["outcome"], "recovered")
                self.assertEqual(row["settled_1s"], 1)
                self.assertEqual(row["balanced_at_end"], 1)
                self.assertEqual(row["controller_status"], 0)
                self.assertEqual(row["max_command_current_abs_A"], 0)
                self.assertAlmostEqual(row["elapsed_s"], 1.2, places=5)

    def test_fixed_inputs_are_deterministic(self):
        a = run_case(self.controller, 5, 12, "warn_only", duration=0.3)
        b = run_case(self.controller, 5, 12, "warn_only", duration=0.3)
        self.assertEqual(a, b)
        self.assertEqual(a["policy"], "warn_only")
        self.assertLessEqual(
            a["max_command_current_abs_A"],
            self.controller.config["current_cap"] + 1e-5,
        )
        self.assertGreaterEqual(a["max_plant_current_abs_A"], 0)

    def test_bad_inputs_rejected_before_sweep(self):
        for angle, voltage, policy, duration in (
            (0, 7.99, "auto_stop", 1),
            (0, 12.8, "auto_stop", 1),
            (90, 11.1, "auto_stop", 1),
            (0, 11.1, "unknown", 1),
            (0, 11.1, "warn_only", 0),
            (0, 11.1, "warn_only", float("nan")),
        ):
            with self.subTest(angle=angle, voltage=voltage, policy=policy,
                              duration=duration):
                with self.assertRaises(ValueError):
                    validate_case(
                        self.controller, angle, voltage, duration, policy)

    def test_detailed_motor_diagnostics_and_html_comparison(self):
        with TemporaryDirectory() as temp:
            traces, summary = {}, {}
            for policy in ("warn_only", "balance_aware"):
                path = Path(temp) / (policy + ".csv")
                summary[policy] = run_case(
                    self.controller, angle=5, voltage=12, policy=policy,
                    duration=.3, trace_path=path)
                with path.open(newline="", encoding="utf-8") as stream:
                    traces[policy] = list(csv.DictReader(stream))
                self.assertGreater(len(traces[policy]), 0)
                for row in traces[policy]:
                    requested = float(row["requested_force_N"])
                    delivered = float(row["limited_force_N"])
                    self.assertAlmostEqual(
                        float(row["force_shortfall_N"]),
                        requested - delivered, places=5)
                    self.assertAlmostEqual(
                        float(row["abs_force_shortfall_N"]),
                        abs(requested - delivered), places=5)
                    self.assertAlmostEqual(
                        float(row["brake_guideline_speed_m_s"]),
                        self.controller.config["current_cap"]
                        * self.controller.config["R"]
                        * self.controller.config["radius"]
                        / self.controller.config["ke"], places=5)
            out = Path(temp) / "comparison.html"
            write_report(summary, traces, .3, 5, 12, out,
                         self.controller.config["current_cap"])
            report = out.read_text(encoding="utf-8")
            self.assertIn("Mode B", report)
            self.assertIn("Mode C", report)
            self.assertIn("Zero-PWM brake-current estimate", report)
            self.assertIn("<svg", report)
            svg = chart_svg("Force", "requested_force_N", "N",
                            traces, .3)
            self.assertIn("<polyline", svg)

    def test_csv_sweep_and_optional_detailed_traces(self):
        with TemporaryDirectory() as temp:
            out = Path(temp) / "summary.csv"
            trace_dir = Path(temp) / "traces"
            count, outcomes = write_sweep(
                self.controller, angles=[0], voltages=[11.1],
                policies=["warn_only", "balance_aware"],
                duration=1.1, output=out, trace_dir=trace_dir,
                announce=lambda _: None)
            self.assertEqual(count, 2)
            self.assertEqual(outcomes, {"recovered": 2})
            with out.open(newline="", encoding="utf-8") as stream:
                reader = csv.DictReader(stream)
                rows = list(reader)
            self.assertEqual(reader.fieldnames, list(FIELDNAMES))
            self.assertEqual(len(rows), 2)
            self.assertEqual(rows[0]["initial_angle_deg"], "0")
            self.assertEqual(len(list(trace_dir.glob("*.csv"))), 2)


if __name__ == "__main__":
    unittest.main()
