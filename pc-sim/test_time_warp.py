"""Deterministic checks for smooth time-warped PC simulation references.

No C build, browser or hardware needed. Integrated closed-loop plant behavior
still requires manual validation before PR merge.
"""
import math
import unittest
from time_warp import TimeWarpedTrajectory
from minimum_jerk import MinimumJerk


class WarpTests(unittest.TestCase):
    def test_disabled_preserves_old_stationary_reference(self):
        w=TimeWarpedTrajectory()
        self.assertEqual(w.step([1,0,0,0],.01),(0,0,0,0))
        self.assertFalse(w.snapshot().enabled)

    def test_raw_quintic_completes_without_jerky_reference(self):
        w=TimeWarpedTrajectory(True,1,8)
        x=[0,0,0,0]
        for _ in range(1500):
            ref=w.step(x,.01)
            x[0],x[1]=ref[0],ref[1]  # ideal following: scheduler only
        self.assertTrue(w.snapshot().completed)
        self.assertAlmostEqual(w.snapshot().raw_position_ref_m,1)
        self.assertAlmostEqual(w.snapshot().position_ref_m,1,delta=.02)

    def test_balance_freeze_does_not_inject_large_velocity(self):
        w=TimeWarpedTrajectory(True,5,8)
        x=[0,0,0,0]
        for _ in range(200):w.step(x,.01)
        before=w.snapshot()
        x=[-.6,.3,math.radians(12),0]
        after=w.step(x,.01)
        self.assertLess(w.snapshot().rate,before.rate)
        self.assertLessEqual(
            abs(after[1]-before.velocity_ref_m_s),
            w.MAX_REFERENCE_ACCEL_M_S2*.01+1e-12)
        self.assertLessEqual(
            abs(w.snapshot().acceleration_ref_m_s2-before.acceleration_ref_m_s2),
            w.MAX_REFERENCE_JERK_M_S3*.01+1e-12)
        for _ in range(400):w.step(x,.01)
        self.assertLess(w.snapshot().rate,.05)

    def test_phase_rate_and_tracking_weight_are_separate(self):
        w=TimeWarpedTrajectory(True,1,8)
        x=[0,0,0,0]
        for _ in range(100):w.step(x,.01)
        w.step([0,0,math.radians(12),0],.01)
        self.assertNotAlmostEqual(w.snapshot().rate,
                                  w.snapshot().tracking_weight,places=4)

    def test_saturation_and_headroom_reduce_clock_progress(self):
        w=TimeWarpedTrajectory(True,1,8)
        x=[0,0,0,0]
        for _ in range(200):w.step(x,.01)
        old_rate=w.snapshot().rate
        for _ in range(100):w.step(x,.01,saturation=True)
        self.assertLess(w.snapshot().rate,old_rate)
        self.assertLess(w.snapshot().rate,.3)
        for _ in range(100):w.step(x,.01,headroom=True)
        self.assertLess(w.snapshot().rate,.3)

    def test_kinematic_derivatives_consistent_discretely(self):
        w=TimeWarpedTrajectory(True,1,8)
        x=[0,0,0,0]
        dt=.01
        prev=w.snapshot()
        for _ in range(300):
            w.step(x,dt)
            current=w.snapshot()
            # Trapezoidal integration is exact for a linearly changing
            # velocity across a single discrete controller interval.
            self.assertAlmostEqual(
                (current.position_ref_m-prev.position_ref_m)/dt,
                (current.velocity_ref_m_s+prev.velocity_ref_m_s)/2,
                places=9)
            self.assertAlmostEqual(
                (current.velocity_ref_m_s-prev.velocity_ref_m_s)/dt,
                current.acceleration_ref_m_s2,places=9)
            prev=current

    def test_raw_quintic_velocity_and_acceleration_include_warp(self):
        w=TimeWarpedTrajectory(True,1,8)
        for _ in range(140):w.step([0,0,0,0],.01)
        s=w.snapshot()
        raw=MinimumJerk(0,1,8).evaluate(s.phase_s)
        self.assertAlmostEqual(s.raw_velocity_ref_m_s,raw.velocity*s.rate)
        self.assertAlmostEqual(
            s.raw_acceleration_ref_m_s2,
            raw.acceleration*s.rate*s.rate+
            raw.velocity*s.rate_derivative_s_inv)

    def test_reference_speed_acceleration_and_jerk_bounded(self):
        w=TimeWarpedTrajectory(True,5,8)
        prev=w.snapshot()
        for _ in range(2000):
            w.step([-2,1,math.radians(7),0],.01)
            s=w.snapshot()
            self.assertLessEqual(abs(s.velocity_ref_m_s),
                                 w.MAX_REFERENCE_SPEED_M_S+0.02)
            self.assertLessEqual(abs(s.acceleration_ref_m_s2),
                                 w.MAX_REFERENCE_ACCEL_M_S2+1e-8)
            self.assertLessEqual(
                abs(s.acceleration_ref_m_s2-prev.acceleration_ref_m_s2),
                w.MAX_REFERENCE_JERK_M_S3*.01+1e-8)
            prev=s

    def test_validation_and_reset(self):
        w=TimeWarpedTrajectory(True,1,8)
        for _ in range(100):w.step([0,0,0,0],.01)
        w.configure(False,2,7)
        self.assertEqual(w.snapshot().phase_s,0)
        self.assertEqual(w.snapshot().position_ref_m,0)
        for params in [(True,21,8),(True,5,0),(True,5,math.inf),
                       (True,math.nan,8),("yes",5,8)]:
            with self.subTest(params=params):
                with self.assertRaises(ValueError):w.configure(*params)
        with self.assertRaises(ValueError):w.step([0,0,0,0],0)
        w.configure(True,1,8)
        with self.assertRaises(ValueError):w.step([0,0,math.nan,0],.01)


if __name__=="__main__":
    unittest.main()
