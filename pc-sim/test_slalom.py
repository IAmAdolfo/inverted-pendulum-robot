import math
import unittest
from native import build
from server import Simulation
from course_geometry import cone_clearances, rectangle, polygon_gap, FINISH

class SlalomTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):cls.controller=build()

    def test_geometry_contact_and_rotation(self):
        box=rectangle(0,0,0,.25,.25)
        self.assertEqual(polygon_gap(box,box),0)
        self.assertAlmostEqual(polygon_gap(box,rectangle(1,0,0,.25,.25)),.75)
        self.assertAlmostEqual(min(cone_clearances(1.5,-5,math.pi/2)),.175)
        self.assertLess(min(cone_clearances(1.5,-5,0)),.175)

    def test_full_route_clearance_and_hold(self):
        for angle,battery in ((0,12),(1,11.1),(-1,12)):
            with self.subTest(angle=angle,battery=battery):
                s=Simulation(self.controller)
                s.action(dict(action='configure_run',slalom_enabled=True,initial=angle,battery=battery))
                x=y=0.;minimum=100.;stages=[0];hold_start=None
                for _ in range(100000):
                    oldp=s.x[0];oldh=s.yaw.psi;s.tick()
                    ds=s.x[0]-oldp;h=(oldh+s.yaw.psi)/2
                    x+=ds*math.cos(h);y+=ds*math.sin(h)
                    minimum=min(minimum,*cone_clearances(x,y,s.yaw.psi))
                    self.assertFalse(s.status or s.fell or s.stop_complete,(s.t,s.course_stage))
                    self.assertTrue(all(abs(v)<=battery+1e-5 for v in s.applied_voltages))
                    if s.course_stage!=stages[-1]:stages.append(s.course_stage)
                    if s.course_stage==21 and hold_start is None:hold_start=s.t
                    if s.course_stage==22:break
                self.assertEqual(stages,list(range(23)))
                self.assertGreaterEqual(minimum,.15)
                self.assertGreaterEqual(s.t-hold_start,30-1e-4)
                self.assertAlmostEqual(x,FINISH[0],delta=.05)
                self.assertAlmostEqual(y,FINISH[1],delta=.05)
                self.assertAlmostEqual(s.yaw.psi,FINISH[2],delta=math.radians(.1))
                self.assertTrue(s.snapshot()['course_complete'])
                s.tick();self.assertEqual(s.course_stage,22);self.assertFalse(s.post_control)
                s.action(dict(action='pause'))
                self.assertFalse(s.running)
                print(f'Slalom simulation: lean={angle} V={battery} min_gap={minimum:.6f} m finish=({x:.4f},{y:.4f}) time={s.t:.2f} s')

    def test_hold_resets_when_balance_is_lost(self):
        s=Simulation(self.controller);s.slalom_enabled=True;s.course_enabled=True;s.reset()
        s.course_stage=21;s.course_phase='slalom_21';s.course_dwell=29.9
        s.x=[0,.1,0,0]
        s.slalom_reference(.01,False,0)
        self.assertEqual(s.course_stage,21);self.assertEqual(s.course_hold_s,0)

    def test_stage_timeout_does_not_advance(self):
        s=Simulation(self.controller);s.slalom_enabled=True;s.course_enabled=True;s.reset()
        s.course_stage=1;s.course_phase='slalom_1';s.t=121
        s.slalom_reference(.01,False,0)
        self.assertNotEqual(s.status,0);self.assertEqual(s.course_stage,1)

if __name__=='__main__':unittest.main()
