"""PC-only yaw model tests. Run: py -3 -m unittest discover -s pc-sim -p 'test_yaw*.py'"""
import math
import unittest
from yaw_live import LiveYaw, TRACK_WIDTH_M

CONFIG=dict(radius=.0485,cpr=1920.,duty_cap=1.,R=2.181818182,
            current_cap=1.375,ke=.3346199795,kt=.2496238182,
            b=.001444685985,motors=4)


class TestLiveYaw(unittest.TestCase):
    def setUp(self):
        self.y=LiveYaw(CONFIG)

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

    def test_configuration_validation(self):
        with self.assertRaises(ValueError):
            self.y.configure(True,-90,0)
        with self.assertRaises(ValueError):
            self.y.configure(True,float('nan'),6)


if __name__=='__main__':
    unittest.main()
