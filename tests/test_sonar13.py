"""Only virtual devices. The program's counter does not imply a retained ring."""
import json
import shutil
import subprocess
import unittest
from pathlib import Path

from run_viewer import Sim
from twin.stack13 import protocol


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
        self.assertEqual((s.br.tw.pi.vl,s.br.tw.pi.vr),(0,-25))
        self.assertEqual(stack.robot.auto.grasp.plan.__func__.__globals__['PRE_M'],.05)
        s._apply({'cmd':'stack13'})
        self.assertEqual(s.stack.robot.auto.grasp.plan.__func__.__globals__['PRE_M'],.25)
        self.assertFalse(s.br.sonar_adr)
        self.assertFalse(s.stack.robot.auto.grasp.calib.ok)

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
        if shutil.which('node'):
            subprocess.run(['node',str(Path(__file__).with_name('viewer_frames.mjs'))],
                input=json.dumps(dict(model=s.describe(),snapshot=s.snapshot),allow_nan=False).encode(),check=True)

