"""Regression checks for PC-only corrected effective time-warp references.

No physical hardware. The time-warp controller still needs integrated nonlinear
simulation and hardware validation before being accepted for the finished rover.
"""
import math
import unittest
from time_warp import TimeWarpedTrajectory
from minimum_jerk import MinimumJerk


class WarpTests(unittest.TestCase):
    def test_disabled_is_stationary_reference(self):
        w=TimeWarpedTrajectory()
        self.assertEqual(w.step([1,0,0,0],.01), (0,0,0,0))
        self.assertFalse(w.snapshot().enabled)
        self.assertEqual(w.snapshot().phase_s,0)

    def test_balanced_progresses_to_target(self):
        w=TimeWarpedTrajectory(True,5,3)
        x=[0,0,0,0]
        for _ in range(1200):
            r=w.step(x,.01)
            x[0]=r[0]  # idealized following is ONLY a scheduler test
        self.assertTrue(w.snapshot().completed)
        self.assertAlmostEqual(w.snapshot().phase_s,3)
        self.assertAlmostEqual(w.snapshot().raw_position_ref_m,5)
        self.assertAlmostEqual(w.snapshot().position_ref_m,5,delta=.003)
        self.assertAlmostEqual(w.snapshot().velocity_ref_m_s,0,delta=.003)

    def test_freeze_is_smooth_and_tracks_moving_rover_reference(self):
        w=TimeWarpedTrajectory(True,5,8)
        for _ in range(160):w.step([0,0,0,0],.01)
        previous=w.snapshot()
        x=[.3,.5,math.radians(12),0]
        r=w.step(x,.01)
        # New behavior: clock slows continuously, not an instantaneous
        # 100% -> 0% jump when lean crosses the threshold.
        self.assertLess(w.snapshot().rate,previous.rate)
        self.assertGreater(w.snapshot().rate,0)
        self.assertLess(abs(w.snapshot().rate-previous.rate),.03)
        for _ in range(250):r=w.step(x,.01)
        end=w.snapshot()
        self.assertLess(end.rate,.05)
        self.assertTrue(end.frozen_for_balance)
        self.assertAlmostEqual(r[0],x[0],delta=.03)
        self.assertAlmostEqual(r[1],x[1],delta=.05)
        # A frozen clock DOES NOT imply zero velocity reference when
        # effective position is blended toward the moving rover!

    def test_saturation_and_headroom_reduce_clock_speed(self):
        w=TimeWarpedTrajectory(True,5,8)
        for _ in range(200):w.step([0,0,0,0],.01)
        old=w.snapshot().rate
        for _ in range(100):w.step([0,0,0,0],.01,saturation=True)
        self.assertLess(w.snapshot().rate,old)
        self.assertLess(w.snapshot().rate,.3)
        for _ in range(100):w.step([0,0,0,0],.01,headroom=True)
        self.assertLess(w.snapshot().rate,.3)

    def test_analytic_effective_reference_formulas(self):
        w=TimeWarpedTrajectory(True,5,8)
        x=[.4,.3,math.radians(3),0]
        for _ in range(120):
            w.step(x,.01,base_acceleration_m_s2=.2)
        shot=w.snapshot()
        raw=MinimumJerk(0,5,8).evaluate(shot.phase_s)
        a=shot.rate
        da=shot.rate_derivative_s_inv
        dda=shot.rate_second_derivative_s_inv2
        want_position=a*raw.position+(1-a)*x[0]
        want_velocity=a*a*raw.velocity+(1-a)*x[1]+da*(raw.position-x[0])
        want_acceleration=(
            a**3*raw.acceleration+3*a*da*raw.velocity
            +(1-a)*.2-2*da*x[1]+dda*(raw.position-x[0]))
        self.assertAlmostEqual(shot.position_ref_m,want_position,places=12)
        self.assertAlmostEqual(shot.velocity_ref_m_s,want_velocity,places=12)
        self.assertAlmostEqual(shot.acceleration_ref_m_s2,want_acceleration,places=12)

    def test_static_rover_numerical_position_derivative(self):
        # With constant rover state and near-steady clock, numerical
        # derivative of reported position matches reported velocity.
        w=TimeWarpedTrajectory(True,5,8)
        x=[0,0,0,0]
        samples=[]
        for _ in range(400):
            w.step(x,.001)
            samples.append(w.snapshot())
        for i in (150,200,300):
            dt=.001
            numerical=(samples[i+1].position_ref_m-samples[i-1].position_ref_m)/(2*dt)
            self.assertAlmostEqual(numerical,samples[i].velocity_ref_m_s,delta=.003)

    def test_no_nonfinite_trajectory_inputs(self):
        w=TimeWarpedTrajectory(True,5,8)
        with self.assertRaises(ValueError):w.step([0,0,0,0],0)
        with self.assertRaises(ValueError):w.step([0,0,math.nan,0],.01)
        with self.assertRaises(ValueError):
            w.step([0,0,0,0],.01,base_acceleration_m_s2=math.inf)

    def test_configuration_validation_and_reset(self):
        w=TimeWarpedTrajectory(True,-3,6)
        for _ in range(20):w.step([0,0,0,0],.01)
        w.configure(False,2,7)
        self.assertEqual(w.snapshot().phase_s,0)
        self.assertFalse(w.snapshot().enabled)
        for values in [(True,21,8),(True,5,0),(True,5,math.inf),
                       (True,math.nan,8),("yes",5,8)]:
            with self.subTest(values=values):
                with self.assertRaises(ValueError):w.configure(*values)


if __name__=="__main__":
    unittest.main()
