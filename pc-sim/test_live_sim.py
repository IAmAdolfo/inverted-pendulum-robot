"""Exercise compiled C, nonlinear recovery, limits and source rebuilds."""
import math
from pathlib import Path
import shutil
import subprocess
import sys
import time
import unittest
import native
from server import Simulation

class LiveTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.controller = native.build()

    def test_nominal_recovery_and_continuous_duration(self):
        sim = Simulation(self.controller)
        for _ in range(1200):
            sim.tick()
            self.assertFalse(sim.fell)
            self.assertEqual(sim.status, 0)
            self.assertLessEqual(max(map(abs, sim.command[4:6])), .250001)
        self.assertGreater(sim.t, 11.99)
        self.assertLess(max(map(abs, sim.x)), 1e-5)
        self.assertLess(sim.peak_current, .381)

    def test_five_degree_recovery_without_arbitrary_force_cap(self):
        sim = Simulation(self.controller)
        sim.action(dict(action='reset', initial=5))
        for _ in range(1200):
            sim.tick()
            self.assertFalse(sim.fell)
            self.assertEqual(sim.status, 0)
            self.assertLessEqual(max(map(abs, sim.command[4:6])), self.controller.config['duty_cap']+1e-6)
        self.assertLess(max(map(abs, sim.x)), 1e-4)

    def test_tilt_stop(self):
        sim = Simulation(self.controller)
        sim.action(dict(action='reset', initial=14))
        sim.x[3] = 3.0
        for _ in range(100):
            sim.tick()
            if sim.fell: break
        self.assertTrue(sim.fell)
        self.assertAlmostEqual(abs(sim.x[2]), self.controller.config['angle_limit'], places=7)
        with self.assertRaises(ValueError): sim.action(dict(action='run'))

    def test_push_and_invalid_input(self):
        sim = Simulation(self.controller)
        sim.action(dict(action='run'))
        sim.action(dict(action='push', direction=-1))
        sim.tick()
        self.assertLess(sim.push, 0)
        self.assertNotEqual(sim.x[1], 0)
        for values in [dict(initial=float('nan')), dict(battery=100), dict(initial=90)]:
            with self.assertRaises(ValueError): sim.action(dict(action='reset', **values))
        status, output = self.controller.step([0,0,1,0], 11.1)
        self.assertEqual(status, 4)
        self.assertEqual(output[4:6], [0,0])

    def test_rebuild_changed_and_broken_source_in_isolated_copy(self):
        # Never edit the user's controller for a test. A child process releases
        # Windows DLL handles at exit; the ignored fixture remains for inspection.
        root = native.BUILD / ('test_copy_' + str(time.time_ns()))
        pc = root / 'pc-sim'; fw = root / 'review/lqr-spi-package/firmware'
        pc.mkdir(parents=True); fw.mkdir(parents=True)
        (root/'shared').mkdir()
        shutil.copy2(native.HERE.parent/'shared/rover_config.h',root/'shared/rover_config.h')
        for name in ['native.py','native_bridge.c','controller_parameters.h','server.py','plant.py']:
            shutil.copy2(native.HERE/name, pc/name)
        for name in ['rover_control.c','rover_control.h']:
            shutil.copy2(native.FIRMWARE/name, fw/name)
        script = '''
import math, threading, time
import native
from server import Simulation
c=native.build(); original=c.step([0,0,math.radians(1),0],11.1)[1][0]
s=Simulation(c); s.action({'action':'run'})
worker=threading.Thread(target=s.worker); worker.start()
p=native.HERE.parent/'shared/rover_config.h'
p.write_text(p.read_text().replace('-448.5639414f','-224.2819707f'))
time.sleep(.8)
assert s.stale and not s.running
s.stop.set(); worker.join()
s.action({'action':'rebuild'})
assert not s.stale
changed=s.controller.step([0,0,math.radians(1),0],11.1)[1][0]
assert abs(changed-original/2)<1e-5
p.write_text(p.read_text()+'\\n#error intentional test compile failure\\n')
s.action({'action':'rebuild'})
assert s.stale and not s.running
try: s.action({'action':'run'})
except ValueError: pass
else: raise AssertionError('Old binary was allowed to run')
print('changed gain, source watcher, failed build: passed')
'''
        result = subprocess.run([sys.executable,'-c',script],cwd=pc,capture_output=True,text=True,timeout=90)
        self.assertEqual(result.returncode,0,result.stdout+result.stderr)

if __name__ == '__main__': unittest.main()
