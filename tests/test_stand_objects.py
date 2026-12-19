"""The same payload editor is available on the three driving stands."""
import unittest

import numpy as np

from run_viewer import Sim
from twin.spatial import SpatialMemory
from twin.stands import CUBES, STANDS


class TestObjects(unittest.TestCase):
    def test_each_stand_retains_its_own_reset_layout(self):
        sim = Sim(stand='empty')
        for i,stand in enumerate(STANDS):
            sim._apply(dict(cmd='stand',stand=stand))
            sim._apply(dict(cmd='object',action='clear'))
            self.assertEqual(sim.snapshot['objects'], [])
            sim._apply(dict(cmd='object',action='add',kind='flex',x=.95,y=.15*i))
            item, = sim.snapshot['objects']
            self.assertEqual(item['kind'], 'flex')
            self.assertAlmostEqual(item['x'], .95)
            self.assertEqual(sim.br.m.joint('target_0_fold_15_bend').type[0],1)
            if stand == 'blocks':
                self.assertEqual(sim.snapshot['drive']['blocks'][:len(CUBES)], list(map(list,CUBES)))
        for i,stand in enumerate(STANDS):
            sim._apply(dict(cmd='stand',stand=stand))
            sim._apply(dict(cmd='reset'))
            item, = sim.snapshot['objects']
            self.assertAlmostEqual(item['y'], .15*i)
            sim._apply(dict(cmd='object',action='remove',index=item['index']))
            self.assertEqual(sim.snapshot['objects'], [])

    def test_edit_keeps_loaded_fold_coordinates_and_reset_empties_bin(self):
        sim = Sim(stand='blocks')
        b = sim.br
        # Fixture for the editor, independent of the pickup controller.
        b.d.joint('target_0').qpos[:] = (.021, -.00115, .1735, 1., 0., 0., 0.)
        b.mujoco.mj_step(b.m, b.d, nstep=150)
        b.cargo.add(0)
        folds = b.d.qpos[int(b.m.joint('target_0').qposadr[0]):int(b.m.joint('target_1').qposadr[0])].copy()
        sim._apply(dict(cmd='object', action='add', kind='cube', x=.61, y=.08))
        self.assertEqual(sim.br.cargo, {2})
        self.assertEqual(len(sim.snapshot['objects']), 2)
        self.assertEqual(sim.snapshot['cargo'][0]['index'], 2)
        np.testing.assert_array_equal(sim.br.d.qpos[-len(folds):], folds)
        sim._apply(dict(cmd='object', action='clear'))
        self.assertEqual(sim.br.cargo, {0})
        self.assertFalse(sim.snapshot['objects'])
        np.testing.assert_array_equal(sim.br.d.qpos[-len(folds):], folds)
        sim._apply(dict(cmd='reset'))
        self.assertFalse(sim.snapshot['cargo'])

    def test_placement_on_terrain_and_multiple_kinds(self):
        sim = Sim(stand='terrain')
        for kind,x,y,z in [('flex',1.,0.,.086),('oval',1.24,-1.2,.1255),
                           ('ring',1.08,.6,.0405),('cube',-.5,.1,.0365)]:
            sim._apply(dict(cmd='object',action='add',kind=kind,x=x,y=y))
            last = sim.snapshot['objects'][-1]
            self.assertEqual(last['kind'],kind)
            self.assertAlmostEqual(last['z'],z,places=4)
        sim._apply(dict(cmd='object',action='move',index=0,x=.55,y=.0))
        flex = sim.snapshot['objects'][0]
        self.assertGreater(flex['z'],.04)
        self.assertLess(flex['z'],.086)
        self.assertFalse(sim.br.d.warning.number.any())
        self.assertEqual(len(sim.snapshot['objects']),4)

    def test_invalid_placement_is_atomic_and_stale_commands_are_ignored(self):
        s = Sim(stand='blocks')
        start = s.snapshot
        for change in [dict(action='add',kind=k,x=x,y=y) for k,x,y in
                       [('cube',.55,.49), ('oval',.52,0.), ('ring',.34,.0214),
                        ('flex',0.,0.), ('flex',2.40,0.), ('ring',float('nan'),0.),
                        ('bad',.7,.0)]] + [dict(action='remove',index=19)]:
            with self.subTest(change=change), self.assertRaises(ValueError):
                s._apply(dict(cmd='object',**change))
            self.assertEqual(s.scene_id,start['scene'])
            self.assertEqual(s.snapshot['objects'],start['objects'])
        s._apply(dict(cmd='object',action='move',index=0,x=.38,y=.12))
        s._apply(dict(cmd='object',action='clear',scene=start['scene']))
        self.assertEqual(len(s.snapshot['objects']),2)
        self.assertAlmostEqual(s.snapshot['objects'][0]['y'],.12)

    def test_edit_preserves_chassis_pose_and_edited_barriers(self):
        s = Sim(stand='blocks',objects=[])
        s._apply(dict(cmd='block', index=1,x=.68,y=-.22))
        s._apply(dict(cmd='drive',vl=-30,vr=-30))
        for _ in range(225):
            s.step()
        pose = s.br.d.qpos[:7].copy()
        self.assertLess(pose[0],-.01)
        s._apply(dict(cmd='object',action='add',kind='oval',x=.34,y=.01))
        np.testing.assert_allclose(s.br.d.qpos[:7],pose)
        self.assertEqual(s.snapshot['drive']['blocks'][1], [.68,-.22])
        self.assertEqual((s.manual['vl'],s.manual['vr']), (0.,0.))

    def test_target_can_replace_site_of_moved_obstacle(self):
        s = Sim(stand='blocks', objects=[])
        s._apply(dict(cmd='block',index=0,x=.71,y=-.12))
        s._apply(dict(cmd='object',action='add',kind='flex',x=.52,y=0.))
        s._apply(dict(cmd='reset'))
        self.assertEqual(s.snapshot['drive']['blocks'][0],[.71,-.12])
        self.assertEqual(s.snapshot['objects'][0]['x'],.52)

    def test_tracks_never_switch_type(self):
        m = SpatialMemory()
        for t in (0.,.1):
            m.update(t,(0.,0.,0.),[(0.,.5,'flex')])
        for t in (.2,.3):
            m.update(t,(0.,0.,0.),[(0.,.53,'cube')])
        self.assertEqual([(p.id,p.kind,p.hits) for p in m.items],[(1,'flex',2),(2,'cube',2)])
