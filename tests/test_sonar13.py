"""Only virtual devices. The program's counter does not imply a retained ring."""
import json
import shutil
import subprocess
import unittest
from pathlib import Path

try:
    from run_viewer import Sim
    from twin.stack13 import protocol
except ModuleNotFoundError as exc:
    if exc.name not in ('mujoco', 'cv2', '_curses'):
        raise
    raise unittest.SkipTest(str(exc)) from exc


class SonarTest(unittest.TestCase):
    def setUp(self):
        self.sim = Sim(stack13='sonar')
        self.addCleanup(lambda: self.sim.stack.close() if self.sim.stack else None)

    def test_sonar_interlock_and_feedback(self):
        s = self.sim
        for _ in range(220):
            s.step()
        stack = s.stack
        status = stack.status()
        self.assertTrue(status['ads'] and status['sonars'] and status['near_ok'])
        self.assertEqual(status['blockers'], [])
        self.assertEqual(len(status['measured']), 3)
        self.assertEqual(status['observed'][0]['color'], 'зелёный')
        port = stack.port
        port.sensors['sonar_c'] = 95.
        for i in range(4):
            port.ping(1+i*.04)
        port.measure()
        stack.link.poll()
        self.assertEqual(stack.link.dist, 10)
        self.assertTrue(stack.link.status & protocol.ST_OBSTACLE)
        port.write(protocol.make_command(25, -25, protocol.HOME))
        self.assertEqual((s.br.tw.pi.vl, s.br.tw.pi.vr), (25, -25))
        self.assertEqual(stack.status()['allowed'], dict(forward=False, reverse=True, left=True, right=True))
        port.write(protocol.make_command(25, 25, protocol.HOME))
        self.assertEqual((s.br.tw.pi.vl, s.br.tw.pi.vr), (0, 0))
        port.sensors['sonar_c'] = -1.
        for i in range(4):
            port.ping(1.3+i*.04)
        self.assertFalse(port.blocked)
        port.write(protocol.make_command(25, 25, protocol.HOME))
        self.assertEqual((s.br.tw.pi.vl, s.br.tw.pi.vr), (0, 0))
        self.assertTrue(stack.status()['locked'])
        port.sensors['sonar_c'] = 95.
        for i in range(4):
            port.ping(1.6+i*.04)
        port.write(protocol.make_command(-25, -25, protocol.HOME))
        self.assertEqual((s.br.tw.pi.vl, s.br.tw.pi.vr), (-25, -25))
        port.sensors['sonar_l'] = 65.
        for i in range(4):
            port.ping(2+i*.04)
        self.assertFalse(stack.status()['allowed']['left'])
        port.write(protocol.make_command(-25, 25, protocol.HOME))
        self.assertEqual((s.br.tw.pi.vl, s.br.tw.pi.vr), (0, 0))
        port.write(protocol.make_command(25, -25, protocol.HOME))
        self.assertEqual((s.br.tw.pi.vl, s.br.tw.pi.vr), (25, -25))
        self.assertEqual(stack.robot.auto.grasp.plan.__func__.__globals__['PRE_M'],.05)
        s._apply({'cmd':'stack13'})
        self.assertEqual(s.stack.robot.auto.grasp.plan.__func__.__globals__['PRE_M'],.25)
        self.assertFalse(s.br.sonar_adr)
        self.assertFalse(s.stack.robot.auto.grasp.calib.ok)

    def test_clock_and_calibration_are_local_to_stack(self):
        from twin.stack13 import Stack13, app, build_bridge
        sonar = self.sim.stack
        other = Stack13(build_bridge('v6', []), pre_m=.04, tol=.003, tol_x=.001, sim_clock=True)
        self.addCleanup(other.close)
        with sonar.clock_context():
            self.assertEqual(app.time.monotonic(), 100)
            with other.clock_context():
                self.assertEqual(app.time.monotonic(), 0)
            self.assertEqual(app.time.monotonic(), 100)
        self.assertEqual(sonar.robot.auto.grasp.plan.__func__.__globals__['PRE_M'], .05)
        self.assertEqual(sonar.robot.auto.grasp._fine.__func__.__globals__['TOL_X'], .015)
        self.assertEqual(other.robot.auto.grasp.plan.__func__.__globals__['PRE_M'], .04)
        self.assertEqual(other.robot.auto.grasp._fine.__func__.__globals__['TOL_X'], .001)

    def test_profile_reset_and_pending_launch(self):
        s = self.sim
        self.assertEqual(s.br.m.nmocap, 0)
        self.assertTrue(s.br.rangefinders)
        for profile in ('original', 'tight', 'contact', 'loaded', 'sonar'):
            s._apply({'cmd': 'demo13', 'profile': profile})
            self.assertTrue(s.demo_pending)
            self.assertEqual(s.stack.pre_m, .25 if profile == 'original' else .05)
            self.assertEqual(s.stack.contact, profile in ('loaded', 'contact'))
            self.assertEqual(s.stack.compensate, profile == 'loaded')
            s._apply({'cmd': 'stop'})
            self.assertFalse(s.demo_pending)
        s._apply({'cmd': 'demo13', 'profile': 'loaded'})
        s._apply({'cmd': 'reset'})
        self.assertEqual(s.stack.profile, 'loaded')
        self.assertFalse(s.demo_pending)
        old = s.br
        with self.assertRaises(ValueError):
            s._apply({'cmd': 'demo13', 'profile': 'bad'})
        self.assertIs(s.br, old)
        s._apply({'cmd': 'course', 'preset': 'front'})
        self.addCleanup(s.collection.close)
        self.assertFalse(s.br.rangefinders)
        self.assertGreater(s.br.m.nmocap, 0)
        self.assertAlmostEqual(s.br.tw.uno.sonar_mm[0], 233, delta=1)

    def test_contact_and_home(self):
        s = self.sim
        s._apply({'cmd':'demo13','profile':'loaded'})
        peak = 0.
        seen = set()
        for i in range(10500):
            s.step()
            peak = max(peak,s.br.body_pos('target_0')[2])
            if i%50 == 0:
                q = s.stack.status()
                self.assertFalse(q['error'])
                seen.add(q['stage'])
                if q['correction']:
                    self.assertTrue(q['bilateral'])
                    self.assertEqual(q['correction'],-5)
        self.assertTrue({'ЦЕЛЬ','ЗАХВАТ','ПРОВЕРКА','ГОТОВО'} <= seen)
        self.assertGreater(peak,.12)
        self.assertEqual(q['collected'],1)
        self.assertFalse(q['bilateral'])
        self.assertLess(s.br.body_pos('target_0')[2],.02)
        self.assertEqual(s.stack.robot.arm_target,list(protocol.HOME))
        self.assertFalse(any(s.br.d.warning.number))
        s._publish()
        self.assertTrue(s.snapshot['tel']['on_floor'])
        self.assertAlmostEqual(s.snapshot['tel']['height_mm'], 13.5, delta=.5)
        if shutil.which('node'):
            subprocess.run(['node',str(Path(__file__).with_name('viewer_frames.mjs'))],
                input=json.dumps(dict(model=s.describe(),snapshot=s.snapshot),allow_nan=False).encode(),check=True)
