"""User-placed obstacles are scene geometry, independent from collection targets."""
import unittest

import numpy as np

from run_viewer import Sim
from twin.sonars import CAPACITY
from twin.stand_objects import retire
from twin.stands import CUBES, WALLS


def edit(sim, action, **kw):
    sim._apply(dict(cmd='obstacle', action=action, scene=sim.scene_id, **kw))
    return sim.snapshot['obstacles']


class TestStandObstacles(unittest.TestCase):
    def test_sonar_and_collision_for_each_kind(self):
        for kind, half in [('cube', .036), ('wall_x', .225), ('wall_y', .025)]:
            with self.subTest(kind=kind):
                s = Sim(stand='empty')
                item, = edit(s, 'add', kind=kind, x=.295+half, y=0)
                self.assertEqual(item['kind'], kind)
                self.assertFalse(s.snapshot['objects'])
                b = s.br
                self.assertLess(b.tw.uno.sonar_mm[0], 150)
                self.assertFalse(b.course.status()['allowed']['forward'])
                gid = b.m.geom(item['name']).id
                # Probe an overlap against the actual shell without stepping.
                b.d.qpos[0] = .145
                b.mujoco.mj_forward(b.m, b.d)
                self.assertTrue(any(gid in c.geom and c.dist < 0 for c in b.d.contact))
                b.d.qpos[0] = 0.
                b.mujoco.mj_forward(b.m, b.d)
                moved, = edit(s, 'move', index=item['index'], x=.82, y=.48)
                self.assertEqual(moved['name'], item['name'])
                self.assertGreater(s.br.tw.uno.sonar_mm[0], 1500)
                self.assertTrue(s.br.course.status()['allowed']['forward'])
                self.assertEqual(edit(s, 'remove', index=item['index']), [])

    def test_stable_ids_defaults_and_reset(self):
        s = Sim(stand='blocks')
        stock = s.snapshot['obstacles']
        self.assertEqual(len(stock), len(CUBES) + len(WALLS))
        self.assertEqual(len(s.snapshot['objects']), 2)
        old_scene = s.scene_id
        edit(s, 'remove', index=0)
        edit(s, 'remove', index=CAPACITY)
        edited = edit(s, 'add', kind='wall_y', x=1.75, y=-.75)
        self.assertEqual(edited[len(CUBES)-1]['index'], CAPACITY)
        self.assertEqual(edited[-1], stock[-1])
        s._apply(dict(cmd='obstacle', action='clear', scene=old_scene))
        self.assertEqual(s.snapshot['obstacles'], edited)
        s._apply(dict(cmd='stand', stand='terrain'))
        self.assertEqual(s.snapshot['obstacles'], [])
        s._apply(dict(cmd='stand', stand='blocks'))
        self.assertEqual(s.snapshot['obstacles'], edited)
        s._apply(dict(cmd='gather', restart=True))
        self.assertTrue(s.explorer.mission)
        self.assertEqual(s.snapshot['obstacles'], edited)
        self.assertEqual(edit(s, 'clear'), [])
        self.assertFalse(s.explorer.active)
        self.assertEqual(len(s.snapshot['objects']), 2)
        s._apply(dict(cmd='reset'))
        self.assertEqual(s.snapshot['obstacles'], [])
        self.assertEqual(edit(s, 'reset'), stock)

    def test_reject_intersections_and_invalid_edits_atomically(self):
        s = Sim(stand='blocks')
        old = s.snapshot
        for action, fields in [
            ('add', dict(kind='cube', x=2.39, y=0.)),
            ('add', dict(kind='wall_x', x=.34, y=.02)),  # chassis
            ('add', dict(kind='wall_y', x=.34, y=.0)),   # red ring
            ('add', dict(kind='cube', x=.34, y=.02)),
            ('add', dict(kind='cube', x=.55, y=.49)),    # partition
            ('add', dict(kind='wall_y', x=.52, y=.0)),   # cube
            ('add', dict(kind='wall_x', x=float('nan'), y=.8)),
            ('add', dict(kind='cube')), ('add', dict(kind='ring', x=.3, y=.8)),
            ('move', dict(index=CAPACITY, x=-.55, y=-.55)),
            ('move', dict(index=0, x=.33, y=-.44)),
            ('remove', dict(index=40)), ('remove', dict(index=None)),
            ('unknown', {})]:
            with self.subTest(action=action, fields=fields), self.assertRaises(ValueError):
                edit(s, action, **fields)
            self.assertIs(s.snapshot, old)
            self.assertEqual(s.scene_id, old['scene'])
        edit(s, 'clear')
        edit(s, 'add', kind='wall_y', x=.61, y=.3)
        with self.assertRaises(ValueError):
            s._apply(dict(cmd='object', action='add', kind='cube', x=.6, y=.35))
        self.assertEqual(len(s.snapshot['objects']), 2)
        s._apply(dict(cmd='object', action='add', kind='cube', x=.52, y=0.))
        with self.assertRaises(ValueError):
            edit(s, 'reset')  # original block would occupy the payload site
        self.assertEqual(len(s.snapshot['obstacles']), 1)

    def test_terrain_supports_and_independent_layouts(self):
        s = Sim(stand='terrain')
        cube, = edit(s, 'add', kind='cube', x=1., y=0.)
        self.assertAlmostEqual(cube['z'] - cube['dz']/2, .075)
        _, wall = edit(s, 'add', kind='wall_x', x=1.08, y=.6)
        self.assertAlmostEqual(wall['z'] - wall['dz']/2, .030)
        for item in (cube, wall):
            np.testing.assert_allclose(s.br.d.geom(item['name']).xpos, [item[k] for k in 'xyz'])
        s._apply(dict(cmd='stand', stand='empty'))
        self.assertEqual(s.snapshot['obstacles'], [])
        s._apply(dict(cmd='stand', stand='terrain', lane='curbs'))
        self.assertEqual(s.snapshot['obstacles'], [cube, wall])
        changed = edit(s, 'move', index=cube['index'], x=.55, y=0.)[0]
        self.assertAlmostEqual(changed['z'] - changed['dz']/2, (.55+.036-.31)*.075/.55, places=5)
        with self.assertRaises(ValueError):
            edit(s, 'move', index=cube['index'], x=0., y=0.)  # alternate lane start

    def test_change_obstacles_preserves_cargo_rover_and_retired_target(self):
        s = Sim(stand='empty', objects=[dict(kind='cube', x=.5, y=0.),
                                      dict(kind='flex', x=.35, y=.2)])
        b = s.br
        retire(b, 0)
        b.d.qpos[0] = -.42
        b.d.joint('target_1').qpos[:] = (-.399, -.00115, .1735, 1., 0., 0., 0.)
        b.cargo.add(1)
        b.mujoco.mj_forward(b.m, b.d)
        pose = b.d.qpos.copy()
        with self.assertRaises(ValueError):
            edit(s, 'add', kind='cube', x=-.42, y=0.)
        edit(s, 'add', kind='wall_y', x=1.2, y=.18)
        self.assertEqual(s.br.cargo, {1})
        self.assertEqual(s.br.object_kinds, [None, 'flex'])
        np.testing.assert_array_equal(s.br.d.qpos, pose)
        self.assertFalse(s.snapshot['objects'])
        self.assertEqual(s.snapshot['cargo'][0]['index'], 1)
        self.assertFalse(s.br.d.warning.number.any())
