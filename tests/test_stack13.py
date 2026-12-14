"""Проверки 13_3 на реальной модели MuJoCo без доступа к оборудованию."""
import json
import math
from pathlib import Path
import shutil
import subprocess
import unittest

try:
    from run_viewer import Sim
    from twin.stack13 import protocol
    IMPORT_ERROR = ''
except ImportError as exc:                      # без MuJoCo, cv2 или curses модуль не импортируется
    Sim = protocol = None
    IMPORT_ERROR = str(exc)


@unittest.skipUnless(protocol is not None, 'нужны mujoco, cv2 и curses: ' + IMPORT_ERROR)
class TestStack13(unittest.TestCase):
    def setUp(self):
        self.sim = Sim(stack13=True)

    def tearDown(self):
        if self.sim.stack:
            self.sim.stack.close()

    def test_strict_auto_and_camera(self):
        s = self.sim
        s._apply({'cmd': 'start'})
        s._apply({'cmd': 'drive', 'vl': 90, 'vr': 80})
        self.assertTrue(s.stack.mission.pending_start)
        for _ in range(5100):
            s.step()
        s._publish()
        status = s.snapshot['stack13']
        json.dumps(s.snapshot, allow_nan=False)
        self.assertFalse(status['error'])
        self.assertFalse(status['pending'])
        self.assertIn('отклонён', status['message'])
        self.assertIn('arm_feedback.json', status['message'])
        self.assertFalse(status['sonars'])
        self.assertFalse(status['ads'])
        self.assertTrue(any('grasp_calib' in v for v in status['blockers']))
        self.assertGreaterEqual(status['frames'], 200)
        self.assertGreater(status['camera'], 0)
        self.assertTrue(s.stack.cam.jpeg.startswith(b'\xff\xd8'))
        self.assertTrue(s.stack.robot.auto.worker.perc.near_ok)
        self.assertIn('красный', [o.color for o in s.stack.robot.auto.worker.perc.tubes])
        self.assertLess(abs(s.br.tw.x), .002)
        self.assertEqual((s.br.tw.pi.vl, s.br.tw.pi.vr), (0, 0))
        self.assertFalse(any(s.br.d.warning.number))

    def test_manual_protocol_and_profiles(self):
        s = self.sim
        tw, stack = s.br.tw, s.stack
        self.assertEqual(tw.P('wheel.d'), .072)
        self.assertAlmostEqual(2 * tw.P('motor.ppr') * tw.P('motor.gear'), 469)
        self.assertAlmostEqual(stack.robot.auto.odom.m_per_tick, math.pi * .072 / 469)
        for wheel in s.br.wheels:
            self.assertAlmostEqual(s.br.m.geom(wheel['name'] + '_geom').size[0], .036)
        corrupt = bytearray(protocol.make_command(80, 90, protocol.HOME))
        corrupt[-1] ^= 1
        with self.assertRaises(ValueError):
            stack.port.write(corrupt)
        s._apply({'cmd': 'start'})
        s._apply({'cmd': 'stop'})
        self.assertFalse(stack.mission.pending_start)
        s._apply({'cmd': 'manual'})
        s._apply({'cmd': 'arm', 'angles': [115, 180, 0, 40]})
        s._apply({'cmd': 'drive', 'vl': 30, 'vr': 30})
        for _ in range(250):
            s.step()
        self.assertEqual(stack.robot.arm_target[1:], [167, 13, 40])
        self.assertGreater(tw.x, .06)
        self.assertTrue(all(v > 0 for v in stack.link.wheel_cnt))
        self.assertGreater(tw.uno.frames_ok, 0)
        self.assertGreater(stack.robot.battery.volts, 5)
        s._apply({'cmd': 'stop'})
        self.assertEqual((tw.pi.vl, tw.pi.vr), (0, 0))
        s._apply({'cmd': 'reset'})
        self.assertIsNotNone(s.stack)
        s._apply({'cmd': 'classic'})
        self.assertIsNone(s.stack)
        self.assertEqual(s.br.tw.P('wheel.d'), .066)

    @unittest.skipUnless(shutil.which('node'), 'нужен Node.js')
    def test_visibility(self):
        s = self.sim
        s._apply({'cmd': 'start'})
        s.step()
        s._publish()
        subprocess.run(['node', str(Path(__file__).with_name('viewer_frames.mjs'))],
                       input=json.dumps(dict(model=s.describe(), snapshot=s.snapshot)).encode(), check=True)
