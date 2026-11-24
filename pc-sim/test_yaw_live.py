"""PC-only yaw model tests. Run: py -3 -m unittest discover -s pc-sim -p 'test_yaw*.py'"""
import math
import unittest
from yaw_live import LiveYaw, TRACK_WIDTH_M
from plant import motor, rhs, advance, traction_forces

CONFIG=dict(radius=.0485,cpr=1920.,duty_cap=1.,R=2.181818182,
            current_cap=1.375,ke=.3346199795,kt=.2496238182,
            b=.001444685985,motors=4)


class TestLiveYaw(unittest.TestCase):
    def setUp(self):
        self.y=LiveYaw(dict(CONFIG))

    def test_geometry(self):
        self.assertAlmostEqual(TRACK_WIDTH_M,.4064)
        self.assertAlmostEqual(self.y.odometry.radius_m,.0485)

    def test_disabled_straight(self):
        for i in range(100):
            self.y.mix([0,0],11.1,0,.01)
            self.y.advance(i*.001,(i+1)*.001,.01)
        self.assertAlmostEqual(self.y.psi,0,places=8)
        self.assertEqual(self.y.left_counts,self.y.right_counts)

    def test_turn_sign_and_independent_encoders(self):
        self.y.configure(True,-90,6)
        for i in range(250):
            self.y.mix([0,0],11.1,0,.01)
            self.y.advance(0,0,.01)
        self.assertLess(self.y.psi,0)
        self.assertNotEqual(self.y.left_counts,self.y.right_counts)
        self.assertLess(self.y.odometry.yaw_rad,0)

    def test_balance_priority(self):
        self.y.configure(True,-90,6)
        self.y.time=3
        out=self.y.mix([10,10],11.1,0,.01)
        self.assertAlmostEqual(out[0],3.0,places=5)
        self.assertAlmostEqual(out[1],3.0,places=5)
        self.assertAlmostEqual(out[0],out[1],places=9)
        self.assertTrue(self.y.limited)
        self.assertAlmostEqual(self.y.applied_moment,0.0)

    def test_turning_side_emf_changes_currents(self):
        x=[0.0,0.0,0.0,0.0]
        force,currents=motor(x,[0.0,0.0],CONFIG,yaw_rate=1.0)
        self.assertAlmostEqual(force,0.0,places=8)
        self.assertGreater(currents[0],0)
        self.assertLess(currents[1],0)
        self.assertAlmostEqual(currents[0],-currents[1],places=8)

    def test_yaw_inertial_coupling_under_asymmetric_drive(self):
        x=[0.0,0.2,0.01,0.0]
        straight=rhs(x,[1.0,0.0],CONFIG)[1]
        turning=rhs(x,[1.0,0.0],CONFIG,yaw_rate=1.0)[1]
        m,L,J,M=2.,.875,5./3.,5.
        sn,cs=math.sin(x[2]),math.cos(x[2])
        den=J*(M+m)-m*m*L*L*cs*cs
        for rate in (1.,-1.):
            delta_force=motor(x,[1.,0.],CONFIG,yaw_rate=rate)[0]-motor(x,[1.,0.],CONFIG)[0]
            expected=(J*delta_force-m*L*cs*J*rate**2*sn*cs)/den
            self.assertAlmostEqual(rhs(x,[1.,0.],CONFIG,yaw_rate=rate)[1]-straight,expected,places=8)
        upright=[0.,.2,0.,0.]
        delta_force=motor(upright,[1.,0.],CONFIG,yaw_rate=1.)[0]-motor(upright,[1.,0.],CONFIG)[0]
        self.assertAlmostEqual(rhs(upright,[1.,0.],CONFIG,yaw_rate=1.)[1]-rhs(upright,[1.,0.],CONFIG)[1],
                               J*delta_force/(J*(M+m)-m*m*L*L),places=8)
        y,fell,dt,peak=advance(x,[1.0,0.0],dict(CONFIG,dt=.01,
            balance_failure_angle=math.pi/2,angle_limit=math.pi/2),
            yaw_rate=1.0)
        self.assertFalse(fell)
        self.assertGreater(peak,0)
        self.assertAlmostEqual(dt,.01)

    def test_scrub_and_lateral_diagnostics(self):
        self.y.configure(True,-90,6)
        self.y.rate=-0.4
        self.y.mix([0,0],11.1,0.5,.01)
        self.y.advance(0,0.005,.01)
        snap=self.y.snapshot()
        self.assertLess(snap['modeled_scrub_resistance_Nm'],0)
        self.assertLess(snap['lateral_acceleration_m_s2'],0)
        self.assertAlmostEqual(snap['estimated_chassis_lateral_force_N'],
                               7*snap['lateral_acceleration_m_s2'])
        self.assertEqual(snap['lateral_force_model'],
                         'diagnostic_only_not_applied_to_pendulum')

    def test_traction_budget_reduces_forward_force_during_turn(self):
        x=[0.0,2.0,0.03,0.0]
        straight,_,normal=traction_forces(x,[8.0,8.0],CONFIG,0.0)
        turning,_,corner=traction_forces(x,[8.0,8.0],CONFIG,3.0)
        # The selected operating point is braking: reduced traction makes
        # the negative force smaller in magnitude, not more negative.
        self.assertLess(abs(sum(turning)),abs(sum(straight)))
        self.assertTrue(corner['traction_limited'])
        self.assertLess(corner['longitudinal_grip_per_side_N'],
                        normal['longitudinal_grip_per_side_N'])
        self.assertNotAlmostEqual(rhs(x,[8.0,8.0],CONFIG)[1],
                                  rhs(x,[8.0,8.0],CONFIG,yaw_rate=3.0)[1])

    def test_straight_traction_does_not_change_low_force(self):
        x=[0.0,0.0,0.0,0.0]
        actual,_,status=traction_forces(x,[1.0,1.0],CONFIG)
        self.assertFalse(status['traction_limited'])
        self.assertGreater(sum(actual),0)

    def test_plant_uncertainty_independent_of_controller(self):
        other=LiveYaw(dict(CONFIG))
        other.configure_plant(1.5,1.5,2.)
        for y in (self.y,other):
            y.configure(True,-90,6)
            y.time=2.
            y.rate=-.4
        self.assertEqual(self.y.mix([0,0],11.1,0,.01),
                         other.mix([0,0],11.1,0,.01))
        for y in (self.y,other):y.advance(0,0,.01)
        self.assertNotAlmostEqual(self.y.rate,other.rate)
        self.assertGreater(abs(other.scrub_resistance),abs(self.y.scrub_resistance))
        self.assertEqual(self.y.c.get('tire_scrub_scale',1.),1.)
        self.assertEqual(other.snapshot()['plant_inertia_scale'],1.5)
        with self.assertRaises(ValueError):other.configure_plant(0,1,1)

    def test_four_contacts(self):
        for rate in (-.5,.5):
            _,_,t=traction_forces([0.,0.,0.,0.],[1.,-1.],CONFIG,yaw_rate=rate)
            self.assertEqual(len(t['wheels']),4)
            self.assertLess(t['scrub_moment_Nm']*rate,0)
            for w in t['wheels']:
                self.assertLessEqual(math.hypot(w['fx'],w['fy']),.65*7*9.81/4+1e-9)

    def test_configuration_validation(self):
        with self.assertRaises(ValueError):
            self.y.configure(True,-90,0)
        with self.assertRaises(ValueError):
            self.y.configure(True,float('nan'),6)


if __name__=='__main__':
    unittest.main()
