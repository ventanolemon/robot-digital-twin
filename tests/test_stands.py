"""Switch scenes and drive the actual rover, including wheel contacts on each lane."""
from itertools import product
import json
from pathlib import Path
import shutil
import subprocess
import unittest

try:
    import mujoco as mj
except ModuleNotFoundError as exc:
    raise unittest.SkipTest('нужен пакет mujoco') from exc

from run_viewer import Sim
from twin.stands import CUBES, DRIVE_HOME, LANES, WALLS


class TestStands(unittest.TestCase):
    def test_switch_and_reset(self):
        s = Sim(stand='empty')
        self.assertIsNone(s.snapshot['tel']['obj'])
        self.assertEqual(s.manual['th'], DRIVE_HOME)
        self.assertFalse(any(p for p in s.snapshot['drive']['blocks']))
        self.assertEqual(s.br.n_targets, 0)
        bodies = s.describe()['bodies']
        self.assertEqual(bodies[0]['name'], 'chassis')
        room = {g['name'] for g in bodies[-1]['geoms']}
        self.assertEqual(room, {f'perimeter_{i}{end}' for i in range(4) for end in ('','_edge')})
        start = s.scene_id
        s._apply(dict(cmd='drive', vl=30, vr=30))
        s._apply(dict(cmd='stand', stand='blocks'))
        self.assertEqual(sum(p is not None for p in s.snapshot['drive']['blocks']), len(CUBES))
        self.assertEqual(sum(g['name'].startswith('partition_') and not g['name'].endswith('_edge')
                             for g in s.describe()['bodies'][-1]['geoms']), len(WALLS))
        s._apply(dict(cmd='drive', vl=30, vr=30, scene=start))
        self.assertEqual((s.manual['vl'],s.manual['vr']), (0,0))
        s._apply(dict(cmd='block', clear=True))
        s._apply(dict(cmd='reset'))
        self.assertEqual(sum(p is not None for p in s.snapshot['drive']['blocks']), len(CUBES))
        s._apply(dict(cmd='stand',stand='terrain',lane='stairs'))
        s._apply(dict(cmd='reset'))
        self.assertEqual((s.snapshot['stand'], s.snapshot['lane']), ('terrain', 'stairs'))
        self.assertAlmostEqual(s.br.d.qpos[1], LANES['stairs'])
        for change in [dict(stand='unknown'), dict(stand='terrain',lane='unknown')]:
            with self.assertRaises(ValueError):
                s._apply(dict(cmd='stand', **change))
        self.assertEqual(s.stand, 'terrain')
        s._apply(dict(cmd='classic'))
        self.assertIsNone(s.snapshot['drive'])
        self.assertIsNotNone(s.snapshot['tel']['obj'])

    def test_drag_stays_in_room_and_clear_of_walls(self):
        s = Sim(stand='blocks')
        s._apply(dict(cmd='block', index=0, x=.45, y=.04))
        for x, y in [(2.39, 0), (.55,.49), (.33,-.44), (0,0)]:
            with self.assertRaises(ValueError):
                s._apply(dict(cmd='block', index=0, x=x, y=y))
        self.assertEqual(s.br.course.layout()['blocks'][0], [.45,.04])

    def test_block_hits_cad_bumper_and_rear_deck(self):
        b = Sim(stand='blocks').br
        b.course.clear()
        # Inject overlaps for collision detection only. Never step from these poses.
        for x, part in ((.19, 'sonar_mount'), (-.16, 'lower_plate')):
            with self.subTest(part=part):
                b.d.mocap_pos[0] = (x, 0, b.course.h)
                mj.mj_forward(b.m, b.d)
                pair = {b.m.geom('block_0').id, b.m.geom(part).id}
                self.assertTrue(any(pair == set(c.geom) and c.dist < 0 for c in b.d.contact))

    def test_stop_then_escape(self):
        s = Sim(stand='blocks')
        s._apply(dict(cmd='drive', vl=40, vr=40))
        for _ in range(800):
            s.step()
        course = s.br.course
        self.assertFalse(course.status()['allowed']['forward'])
        self.assertIsNone(course.contact)
        x = s.br.d.qpos[0]
        self.assertGreater(x, .10)
        self.assertGreaterEqual(s.br.tw.uno.sonar_mm[0], 150)
        self.assertEqual(course.status()['allowed'],
                         dict(forward=False, reverse=True, left=True, right=True))
        s._apply(dict(cmd='drive', vl=40, vr=40))
        self.assertEqual(s.manual['vl'],0)
        s._apply(dict(cmd='drive', vl=-40, vr=-40))
        for _ in range(320):
            s.step()
        self.assertLess(s.br.d.qpos[0], x-.12)
        self.assertTrue(course.status()['allowed']['forward'])
        s._apply(dict(cmd='stop'))
        self.assertEqual((s.manual['vl'], s.manual['vr']), (0,0))
        self.assertFalse(any(s.br.d.warning.number))

    def test_full_power_approach(self):
        s = Sim(stand='blocks')
        s._apply(dict(cmd='drive', vl=100, vr=100))
        for _ in range(900):
            s.step()
        self.assertTrue(s.br.tw.uno.drive_locked)
        self.assertIsNone(s.br.course.contact)
        brake = s.br.course.status()['braking']
        self.assertEqual(brake['phase'], 'hold')
        self.assertGreater(brake['trigger']['distance_mm'], 190)
        self.assertLess(brake['last_mm'], brake['trigger']['path_mm'])
        self.assertGreaterEqual(s.br.tw.uno.sonar_mm[0], 150)
        self.assertLess(s.br.tw.uno.sonar_mm[0], 200)
        self.assertLess(abs(s.br.d.qvel[0]), .01)

    def test_terrain_has_load_bearing_surfaces(self):
        for tyres, (lane, y) in product(('rigid', 'tread'), LANES.items()):
            with self.subTest(tyres=tyres, lane=lane):
                s = Sim(stand='terrain', lane=lane, tyres=tyres)
                b = s.br
                self.assertAlmostEqual(b.d.qpos[1], y)
                # Compare vertical lift to the loaded flat-floor position.
                # The CAD reset pose is unloaded and differs for the two tyres after settling.
                for _ in range(round(1/b.mj_dt)):
                    s.step()
                level = float(b.d.qpos[2])
                s._apply(dict(cmd='drive', vl=42, vr=42))
                hits = set()
                peak = tilt = 0.
                for step in range(3100):
                    s.step()
                    if step % 4 == 0:
                        peak = max(peak, b.d.qpos[2]-level)
                        tilt = max(tilt, abs(b.d.body('chassis').xmat[7]))
                        for contact in b.d.contact:
                            g1, g2 = sorted(b.m.geom(g).name for g in contact.geom)
                            if g1.startswith(lane+'_') and g2.startswith('wheel_'):
                                hits.add(g1)
                    if b.d.qpos[0] >= 1.99:
                        break
                self.assertGreaterEqual(b.d.qpos[0], 1.99)
                self.assertGreaterEqual(len(hits), dict(hill=3,stairs=9,rough=10,curbs=5,slope=3)[lane])
                self.assertGreater(peak, dict(hill=.07,stairs=.025,rough=.003,curbs=.007,slope=.11)[lane])
                if lane == 'rough':
                    self.assertGreater(tilt,.02)
                self.assertFalse(any(b.d.warning.number))

    @unittest.skipUnless(shutil.which('node'), 'для проверки кадров нужен Node.js')
    def test_terrain_browser_controls(self):
        s = Sim(stand='terrain',lane='curbs')
        payload = json.dumps(dict(model=s.describe(),snapshot=s.snapshot)).encode()
        result = subprocess.run(['node',str(Path(__file__).with_name('viewer_frames.mjs'))],
                                input=payload,capture_output=True,timeout=45)
        self.assertEqual(result.returncode,0,result.stderr[-1500:].decode('utf-8','replace'))
