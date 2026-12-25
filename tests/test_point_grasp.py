"""Замкнутый цикл с кадрами и физикой MuJoCo, без подключения оборудования."""
from contextlib import redirect_stdout
import io
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import run_point_grasp as pg


class TestPointGrasp(unittest.TestCase):
    def run_trial(self, **settings):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        with patch.object(pg.sim.protocol.Link, 'open_real', side_effect=AssertionError('USB')), \
                redirect_stdout(io.StringIO()):
            result = pg.run(output=folder.name, **settings)
        self.assertFalse(any(result['warnings']))
        trace = json.loads((Path(folder.name)/'telemetry.json').read_text(encoding='utf8'))
        return result, trace

    def test_grasp_by_camera_and_potentiometers(self):
        result, trace = self.run_trial()
        self.assertEqual(result['status'], 'held', result['message'])
        self.assertEqual(result['route']['name'], 'red_left')
        self.assertEqual(set(result['reached']), {'start','hover','pick','grip','lift'})
        for name in ('start', 'hover'):
            pair = result['reached'][name]
            self.assertIsNotNone(pair['target'])
            self.assertLessEqual(max(map(abs, pair['offset_ms'])), 180)
            self.assertLessEqual(max(pair['offset_ms'])-min(pair['offset_ms']), 320)
            self.assertTrue(all(10 < x < 5100 for x in pair['mv']))
            self.assertIsNotNone(pair['paired_deg'])
        self.assertEqual(result['hold_s'], 5)
        self.assertEqual(result['contacts_both'], result['physics_steps'])
        self.assertEqual(result['physics_steps'], 2500)
        self.assertGreater(result['clearance_lower_bound_mm'], 0.)
        self.assertEqual({r['goal'][1] for r in trace}, {97})
        self.assertTrue(all(abs(r['angles'][1]-97) <= 4 for r in trace if r['angles']))
        self.assertNotEqual(result['reached']['lift']['angles'], result['reached']['lift']['goal'])
        self.assertGreater(result['reached']['lift']['tip_mm'][2]-result['reached']['pick']['tip_mm'][2], 40)
        for a,b in zip(trace, trace[1:]):
            self.assertLessEqual(sum(abs(x-y) for x,y in zip(a['goal'],b['goal'])), 4)

    def test_no_motion_without_elbow_sensor(self):
        result, _ = self.run_trial(free_elbow=True)
        self.assertEqual(result['status'], 'stop')
        self.assertIn('CH8', result['message'])
        self.assertEqual(result['commands'], 0)

    def test_visible_target_outside_teaching_area(self):
        result, trace = self.run_trial(left_mm=0)
        self.assertTrue(any(r['target'] for r in trace))
        self.assertEqual(result['status'], 'stop')
        self.assertIn('в допуске', result['message'])
        self.assertEqual(result['commands'], 0)


if __name__ == '__main__':
    unittest.main()
