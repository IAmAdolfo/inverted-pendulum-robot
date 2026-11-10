"""Tests for PC-only balance-priority trajectory scheduling.

Does not compile C, open browser, connect to or arm any hardware.
Run: py -3 -m unittest discover -s pc-sim -p "test_time_warp.py" -v
"""
import math
import unittest

from time_warp import TimeWarpedTrajectory


class WarpTests(unittest.TestCase):
    def test_disabled_is_stationary_reference(self):
        warp=TimeWarpedTrajectory()
        self.assertEqual(warp.step([1, 0, 0, 0], .01), (0, 0, 0, 0))
        self.assertFalse(warp.snapshot().enabled)
        self.assertEqual(warp.snapshot().phase_s, 0)

    def test_balanced_progresses_and_reaches_target(self):
        warp=TimeWarpedTrajectory(True, 5, 3)
        x=[0,0,0,0]
        for i in range(1000):
            ref=warp.step(x,.01)
            x[0]=ref[0]  # idealized position following, only tests scheduler
        self.assertTrue(warp.snapshot().completed)
        self.assertAlmostEqual(warp.snapshot().phase_s,3)
        self.assertAlmostEqual(warp.snapshot().position_ref_m,5)

    def test_large_lean_freezes_phase_but_not_position_blend(self):
        warp=TimeWarpedTrajectory(True, 5, 8)
        for _ in range(100):
            warp.step([0,0,0,0],.01)
        phase=warp.snapshot().phase_s
        ref=warp.step([.3,0,math.radians(12),0],.01)
        self.assertEqual(warp.snapshot().rate,0)
        self.assertEqual(warp.snapshot().phase_s,phase)
        self.assertAlmostEqual(ref[0],.3)
        self.assertAlmostEqual(ref[1],0)
        self.assertTrue(warp.snapshot().frozen_for_balance)

    def test_rate_and_saturation_slow_progress(self):
        warp=TimeWarpedTrajectory(True,5,8)
        for _ in range(100):warp.step([0,0,0,0],.01)
        before=warp.snapshot().phase_s
        warp.step([0,0,0,0],.01,saturation=True)
        self.assertLessEqual(warp.snapshot().rate,.25)
        self.assertLessEqual(warp.snapshot().phase_s-before,.0025+1e-12)
        warp.step([0,0,0,0],.01,headroom=True)
        self.assertLessEqual(warp.snapshot().rate,.25)

    def test_configuration_validation_and_reset(self):
        warp=TimeWarpedTrajectory(True, -3, 6)
        for _ in range(20):warp.step([0,0,0,0],.01)
        warp.configure(False,2,7)
        self.assertEqual(warp.snapshot().phase_s,0)
        self.assertFalse(warp.snapshot().enabled)
        for values in [(True,21,8),(True,5,0),(True,5,math.inf),
                       (True,math.nan,8),("yes",5,8)]:
            with self.subTest(values=values):
                with self.assertRaises(ValueError):
                    warp.configure(*values)


if __name__ == "__main__":
    unittest.main()
