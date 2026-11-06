"""Exercise compiled C, nonlinear recovery, limits and source rebuilds."""
import math
from pathlib import Path
import shutil
import subprocess
import sys
import time
import unittest
from unittest.mock import patch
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
            self.assertLessEqual(max(map(abs, sim.command[4:6])), self.controller.config['duty_cap']+1e-6)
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

    def test_no_fixed_tilt_cutoff(self):
        from plant import advance
        self.assertEqual(self.controller.config['angle_limit'], 0)
        for angle in (-45, -20, 20, 45):
            sim = Simulation(self.controller)
            sim.action(dict(action='reset', initial=angle))
            sim.tick()
            self.assertEqual(sim.status, 0)
            self.assertFalse(sim.fell)
            self.assertGreater(sim.t, 0)
        # Crossing the former 15-degree boundary must not truncate integration.
        x = [0, 0, math.radians(14.9), 3]
        y, stopped, dt, peak = advance(x, [0, 0], self.controller.config)
        self.assertGreater(y[2], math.radians(15))
        self.assertFalse(stopped)
        self.assertAlmostEqual(dt, self.controller.config['dt'])
        # Other users of the plant can still explicitly request a tilt cutoff.
        limited = dict(self.controller.config, angle_limit=math.radians(15))
        y, stopped, dt, peak = advance(x, [0, 0], limited)
        self.assertTrue(stopped)
        self.assertLess(dt, limited['dt'])

    def test_external_force_range_and_duration(self):
        sim = Simulation(self.controller)
        sim.action(dict(action='run'))
        for continuous in (False, True):
            for force in (-100, -20.25, 0, 20.25, 100):
                with self.subTest(force=force, continuous=continuous):
                    sim.action(dict(action='force', force=force, duration=.5, continuous=continuous))
                    self.assertEqual(sim.push, force)
                    self.assertEqual(sim.push_until, math.inf if continuous else sim.t+.5)
            before = (sim.push, sim.push_until)
            for force in (-100.01, 100.01, float('nan'), float('inf'), -float('inf')):
                with self.assertRaisesRegex(ValueError, '100 N'):
                    sim.action(dict(action='force', force=force, continuous=continuous))
                self.assertEqual((sim.push, sim.push_until), before)
        for duration in (0, 10.01, float('nan'), float('inf')):
            with self.assertRaisesRegex(ValueError, 'Duration'):
                sim.action(dict(action='force', force=100, duration=duration))
        sim.action(dict(action='pause'))
        with self.assertRaisesRegex(ValueError, 'Run before'):
            sim.action(dict(action='force', force=100))
        sim.action(dict(action='force', force=0))
        self.assertEqual(sim.push, 0)

    def test_push_and_invalid_input(self):
        sim = Simulation(self.controller)
        sim.action(dict(action='run'))
        sim.action(dict(action='push', direction=-1))
        sim.tick()
        self.assertLess(sim.push, 0)
        self.assertNotEqual(sim.x[1], 0)
        for values in [dict(initial=float('nan')), dict(battery=100), dict(initial=float('inf'))]:
            with self.assertRaises(ValueError): sim.action(dict(action='reset', **values))
        status, output = self.controller.step([0,0,float('nan'),0], 11.1)
        self.assertEqual(status, 2)
        self.assertEqual(output[4:6], [0,0])

    def test_simulation_disturbance_range_is_independent_of_motor_limits(self):
        sim=Simulation(self.controller)
        sim.action(dict(action='run'))
        for force in (-100,100):
            sim.action(dict(action='force',force=force,duration=.01))
            self.assertEqual(sim.push,force)
        for invalid in (-100.01,100.01,float('nan'),float('inf')):
            with self.assertRaises(ValueError):
                sim.action(dict(action='force',force=invalid,duration=.01))
        self.assertEqual(self.controller.config['current_cap'],1.375)

    def test_failed_fifteen_degree_run_preserves_sample_and_brake_preview(self):
        sim = Simulation(self.controller)
        sim.action(dict(action='reset', initial=15, battery=12))
        # Explicitly disable the guard and failure boundary here to retain
        # the original failure as a baseline; production has no disable switch.
        with patch.object(self.controller,'needs_early_stop',return_value=False), patch.dict(self.controller.config,balance_failure_angle=float('inf')):
            for _ in range(1000):
                sim.tick()
                if sim.status:break
        self.assertEqual(sim.status, 5)
        self.assertAlmostEqual(sim.t, 2.66, places=5)
        snap=sim.snapshot();d=snap['current_diagnostics']
        self.assertAlmostEqual(snap['command'][2], -12, places=5)
        self.assertAlmostEqual(d['predicted_A'][0], 1.46057, places=3)
        self.assertAlmostEqual(d['brake_estimate_A'][0], 6.96057, places=3)
        self.assertLessEqual(abs(d['command_A'][0]), d['limit_A']+1e-5)
        self.assertTrue(d['run_over_limit']);self.assertTrue(d['over_limit'])
        self.assertTrue(d['brake_over_limit']);self.assertIsNone(d['measured_A'])
        self.assertEqual(d['fault_output_pwm'],0)
        self.assertEqual(d['output_state'],'fault_brake_preview')
        frozen=sim.x[:];t=sim.t;sim.tick()
        self.assertNotEqual(sim.x,frozen);self.assertGreater(sim.t,t)
        self.assertEqual(sim.command[2:6],[0,0,0,0]);self.assertEqual(sim.shutdown_sample["x"],frozen)
        with self.assertRaises(ValueError):sim.action(dict(action='run'))
        sim.action(dict(action='reset', initial=1))
        self.assertFalse(sim.snapshot()['current_diagnostics']['run_over_limit'])

    def test_stop_brake_estimate_sign_and_interval_limit_detection(self):
        from plant import motor
        c=self.controller.config
        for speed in (-2,0,2):
            force,current=motor([0,speed,0,0],[0,0],c)
            self.assertAlmostEqual(current[0],-c['ke']*speed/c['radius']/c['R'])
        sim=Simulation(self.controller)
        sim.x=[0,1,0,0]
        snap=sim.snapshot()
        self.assertGreater(abs(snap['current_diagnostics']['brake_estimate_A'][0]),c['current_cap'])
        # A normal UI pause freezes a simulation; it is not a hardware coast command.
        sim.action(dict(action='pause'))
        self.assertEqual(sim.x[1],1)

    def test_shared_normal_stop_current_direction_completion_and_faults(self):
        for speed in (-1,1):
            status,cmd,done,timer=self.controller.normal_stop(speed,12,[0,0])
            self.assertEqual(status,0);self.assertFalse(done)
            self.assertLess(cmd[6]*speed,0)
            self.assertLessEqual(abs(cmd[6]),self.controller.config['current_cap']+1e-5)
        status,cmd,done,timer=self.controller.normal_stop(2.3,12,[0,0])
        self.assertEqual(status,5);self.assertEqual(cmd[4:6],[0,0])
        timer=[0,0]
        for _ in range(310):
            status,cmd,done,timer=self.controller.normal_stop(1,12,timer)
            if status:break
        self.assertEqual(status,6)
        timer=[0,0]
        for _ in range(15):
            status,cmd,done,timer=self.controller.normal_stop(0,12,timer)
            if done:break
        self.assertEqual(status,0);self.assertTrue(done)
        self.assertEqual(cmd[4:6],[0,0])

    def test_simulation_normal_stop_and_immediate_pause(self):
        sim=Simulation(self.controller)
        with self.assertRaises(ValueError):sim.action(dict(action='stop'))
        sim.action(dict(action='reset',initial=0,battery=12))
        sim.action(dict(action='run'));sim.action(dict(action='stop'))
        for _ in range(20):
            sim.tick()
            if sim.post_control:break
        self.assertTrue(sim.stop_complete);self.assertTrue(sim.running)
        sim.action(dict(action='reset',initial=0));sim.action(dict(action='run'))
        sim.x[1]=1;sim.action(dict(action='stop'));sim.tick()
        timer=sim.stop_state[:];sim.action(dict(action='stop'))
        self.assertEqual(sim.stop_state,timer)
        with self.assertRaises(ValueError):sim.action(dict(action='force',force=1))
        sim.action(dict(action='pause'))
        self.assertFalse(sim.stopping);self.assertFalse(sim.running)

    def test_early_stop_voltage_derivation_and_signed_failed_run(self):
        c=self.controller.config
        threshold=(12*c['duty_cap']-c['R']*c['current_cap'])/c['ke']*c['radius']
        for sign in (-1,1):
            self.assertFalse(self.controller.needs_early_stop(sign*threshold*.99,12))
            self.assertTrue(self.controller.needs_early_stop(sign*threshold*1.01,12))
        self.assertTrue(self.controller.needs_early_stop(1.15,10))
        self.assertFalse(self.controller.needs_early_stop(1.15,12))
        for angle in (-15,15):
            sim=Simulation(self.controller)
            sim.action(dict(action='reset',initial=angle,battery=12));sim.action(dict(action='run'))
            for _ in range(600):
                sim.tick()
                if sim.post_control:break
            self.assertTrue(sim.auto_stop)
            self.assertAlmostEqual(sim.auto_stop_time,.33,places=4)
            # Falling ends the virtual experiment before further plant integration.
            # This is not a claim that the physical motor has settled.
            self.assertTrue(sim.fell or sim.status==6)
            self.assertFalse(sim.stop_complete)
            d=sim.snapshot()['current_diagnostics']
            self.assertTrue(math.isfinite(d['brake_estimate_A'][0]))
            self.assertEqual(d['run_over_limit'], d['run_peak_A'] > d['limit_A'] + 1e-5)
            with self.assertRaises(ValueError):sim.action(dict(action='run'))
            sim.action(dict(action='reset',initial=1));self.assertFalse(sim.auto_stop)

    def test_selectable_headroom_policy_keeps_shared_limits(self):
        sim=Simulation(self.controller)
        self.assertEqual(sim.headroom_policy,'auto_stop')
        sim.action(dict(action='set_headroom_policy',policy='warn_only'))
        self.assertEqual(sim.headroom_policy,'warn_only')
        for angle in (-11,11):
            sim.action(dict(action='reset',initial=angle,battery=12))
            sim.action(dict(action='run'))
            for _ in range(400):
                sim.tick()
                if sim.post_control:break
            self.assertTrue(sim.headroom_warning)
            self.assertFalse(sim.auto_stop)
            self.assertIsNotNone(sim.headroom_warning_time)
            self.assertEqual(sim.snapshot()['headroom_policy'],'warn_only')
            self.assertLessEqual(max(map(abs,sim.snapshot()['current_diagnostics']['command_A'])),
                                 self.controller.config['current_cap']+1e-5)
            # The allocator may legitimately return NO_FEASIBLE_FORCE; a
            # warning-only experiment must never bypass that safety failure.
        sim.action(dict(action='reset',initial=11,battery=12))
        sim.action(dict(action='run'))
        with self.assertRaises(ValueError):
            sim.action(dict(action='set_headroom_policy',policy='auto_stop'))
        sim.action(dict(action='pause'))
        with self.assertRaises(ValueError):
            sim.action(dict(action='set_headroom_policy',policy='invalid'))
        sim.action(dict(action='set_headroom_policy',policy='auto_stop'))
        self.assertEqual(sim.headroom_policy,'auto_stop')
        self.assertFalse(sim.headroom_warning)

    def test_mode_c_speed_bias_keeps_allocator_and_fall_boundary(self):
        for angle in (-11,11):
            sim=Simulation(self.controller)
            sim.action(dict(action='set_headroom_policy',policy='balance_aware'))
            sim.action(dict(action='reset',initial=angle,battery=12))
            sim.action(dict(action='run'))
            for _ in range(250):
                sim.tick()
                if sim.post_control:break
            snap=sim.snapshot()
            self.assertEqual(snap['headroom_policy'],'balance_aware')
            self.assertFalse(sim.auto_stop)
            self.assertTrue(math.isfinite(snap['balance_assist_force_N']))
            self.assertLessEqual(abs(snap['balance_assist_force_N']),20.0001)
            self.assertLessEqual(max(map(abs,snap['current_diagnostics']['command_A'])),
                                 self.controller.config['current_cap']+1e-5)
            # No claim that Mode C restores recovery; outcome must be compared.
        sim=Simulation(self.controller)
        sim.action(dict(action='set_headroom_policy',policy='balance_aware'))
        sim.x=[0,1.2,0,0]
        sim.control_tick()
        self.assertTrue(sim.balance_assist_active)
        self.assertLess(sim.balance_assist_force_N,0)
        self.assertFalse(sim.auto_stop)

    def test_failed_balance_continues_to_floor(self):
        for sign in (-1,1):
            sim=Simulation(self.controller)
            sim.action(dict(action='reset',initial=sign*89,battery=12))
            sim.x[3]=sign*5;sim.action(dict(action='run'))
            sim.tick();self.assertTrue(sim.fell);self.assertTrue(sim.running)
            self.assertAlmostEqual(abs(sim.x[2]),self.controller.config['balance_failure_angle'],places=6)
            fallen=sim.x[:];sim.tick();self.assertNotEqual(sim.x,fallen)
            for _ in range(800):sim.tick()
            from plant import GEOMETRY
            contact_angle=math.acos(-GEOMETRY['pivot_height_m']/GEOMETRY['rod_length_m'])
            self.assertTrue(sim.contact)
            self.assertAlmostEqual(sim.x[2],sign*contact_angle,places=6)
            self.assertEqual(sim.x[3],0)
            self.assertLess(abs(sim.x[1]),1e-4)
            self.assertTrue(sim.running)
            sim.action(dict(action='pause'));self.assertFalse(sim.running)
            with self.assertRaises(ValueError):sim.action(dict(action='run'))
            with self.assertRaises(ValueError):sim.action(dict(action='reset',initial=180))

    def test_rebuild_changed_and_broken_source_in_isolated_copy(self):
        # Never edit the user's controller for a test. A child process releases
        # Windows DLL handles at exit; the ignored fixture remains for inspection.
        root = native.BUILD / ('test_copy_' + str(time.time_ns()))
        pc = root / 'pc-sim'; fw = root / 'review/lqr-spi-package/firmware'
        pc.mkdir(parents=True); fw.mkdir(parents=True)
        (root/'shared').mkdir()
        shutil.copy2(native.HERE.parent/'shared/rover_config.h',root/'shared/rover_config.h')
        shutil.copy2(native.HERE.parent/'shared/rover_stop.h',root/'shared/rover_stop.h')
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
