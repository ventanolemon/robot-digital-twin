"""Short Sim command sequences around the handoff from navigation to pickup."""
import unittest

import numpy as np

try:
    import mujoco  # noqa: F401
except ModuleNotFoundError as exc:
    raise unittest.SkipTest('нужен пакет mujoco') from exc

from run_viewer import Sim
from twin.stands import CUBES, DRIVE_HOME


class TestGatherSim(unittest.TestCase):
    def test_all_stands_and_only_current_scene_can_start_gathering(self):
        sim = Sim(stand='empty')
        old = sim.scene_id
        for name in ('empty', 'terrain', 'blocks'):
            sim._apply(dict(cmd='stand', stand=name))
            sim._apply(dict(cmd='gather'))
            self.assertTrue(sim.explorer.mission)
            sim._apply(dict(cmd='stop'))
        sim._apply(dict(cmd='gather', scene=old))
        self.assertFalse(sim.explorer.active)
        sim._apply(dict(cmd='gather', scene=sim.scene_id))
        self.assertTrue(sim.explorer.mission)
        sim._apply(dict(cmd='explore'))
        self.assertTrue(sim.explorer.active)
        self.assertFalse(sim.explorer.mission)
        sim._apply(dict(cmd='stop'))
        self.assertFalse(sim.explorer.active)
        self.assertEqual((sim.manual['vl'], sim.manual['vr']), (0, 0))

    def test_gather_from_start_begins_at_zero_in_current_layout(self):
        sim = Sim(stand='blocks')
        initial = sim.br.d.qpos.copy()
        old = sim.scene_id
        sim.br.step()
        sim._apply(dict(cmd='gather', restart=True, scene=old))
        self.assertGreater(sim.scene_id, old)
        self.assertTrue(sim.explorer.mission)
        self.assertEqual(sim.br.t, 0.)
        np.testing.assert_array_equal(sim.br.d.qpos, initial)
        sim._apply(dict(cmd='gather', restart=True, scene=old))
        self.assertEqual(sim.scene_id, old + 1)

    def begin_pickup(self):
        sim = Sim(stand='blocks',objects=[dict(kind='cube',x=.365,y=0.)])
        self.addCleanup(lambda: sim.monitor and sim.monitor.close())
        self.assertEqual(sim.br.course.layout()['blocks'][0], list(CUBES[0]))
        sim._apply(dict(cmd='gather'))
        nav = sim.explorer
        # Use the real forward camera and sonar. End the search sweep as soon
        # as the already aligned cube has two distinct camera observations.
        while sim.br.t < .60 and not nav.picking:
            sim.step()
            self.assertFalse(sim.command_error, sim.command_error)
            if nav.stage == 'scan' and nav.memory.items and sim.br.motion.valid:
                nav.choose(sim.br.t)
        self.assertTrue(nav.picking, nav.phase)
        self.assertGreaterEqual(nav.selected.hits, 2)
        self.assertEqual(nav.memory.collected, [])
        # No image is consumed during the lift. Avoid rendering unused frames.
        sim.monitor.close()
        sim.monitor = False
        return sim

    def test_manual_takeover_during_lift_restart_edit_and_reset(self):
        sim = self.begin_pickup()
        br, nav = sim.br, sim.explorer
        original = br.d.mocap_pos.copy()
        cube = br.d.joint('target_0').qpos
        while br.t < 2.6 and cube[2] < .076:
            sim.step()
        self.assertGreater(cube[2],.071)
        self.assertIsNotNone(sim.pickup)
        self.assertEqual(nav.memory.collected, [])
        sim._apply(dict(cmd='drive', vl=-15., vr=-15.))
        self.assertIsNone(sim.pickup)
        self.assertAlmostEqual(cube[2],.036,delta=.001)
        self.assertFalse(nav.active or nav.picking or nav.mission)
        self.assertIsNone(nav.selected)
        self.assertEqual(nav.memory.items[0].state, 'seen')
        self.assertEqual(nav.memory.collected, [])
        np.testing.assert_array_equal(br.d.mocap_pos, original)
        self.assertEqual((sim.manual['vl'], sim.manual['vr']), (-15., -15.))
        self.assertEqual(sim.manual['th'], DRIVE_HOME)

        sim._apply(dict(cmd='gather'))
        self.assertTrue(sim.explorer.mission)
        self.assertEqual((sim.manual['vl'], sim.manual['vr']), (0., 0.))
        self.assertFalse(sim.explorer.picking)
        self.assertTrue(sim.explorer.memory.items)
        sim._apply(dict(cmd='block', index=0, x=.61, y=.08))
        self.assertFalse(sim.explorer.active)
        self.assertEqual(sim.explorer.memory.items, [])
        self.assertEqual(br.course.layout()['blocks'][0], [.61, .08])
        sim._apply(dict(cmd='gather'))
        scene = sim.scene_id
        sim._apply(dict(cmd='reset'))
        self.assertGreater(sim.scene_id, scene)
        self.assertIsNone(sim.pickup)
        self.assertFalse(sim.explorer.active)
        self.assertEqual(sim.snapshot['navigation']['collected'], [])
        self.assertEqual(sim.snapshot['drive']['blocks'][0], list(CUBES[0]))
        self.assertEqual(sim.manual['th'], DRIVE_HOME)

    def test_success_updates_scene_and_memory_once(self):
        sim = self.begin_pickup()
        nav = sim.explorer
        target = nav.selected.id
        while sim.br.t < 3.4 and nav.picking:
            sim.step()
            self.assertFalse(sim.command_error, sim.command_error)
        sim._publish()
        self.assertIsNone(sim.pickup)
        self.assertFalse(nav.picking)
        self.assertTrue(nav.mission)
        self.assertEqual(sim.snapshot['navigation']['collected'], [target])
        self.assertEqual(sim.snapshot['drive']['blocks'][0], list(CUBES[0]))
        self.assertEqual(sim.snapshot['objects'], [])
        self.assertIsNone(sim.br.course.contact)
        sim._apply(dict(cmd='stop'))
        sim._apply(dict(cmd='gather'))
        self.assertTrue(nav.active)
        self.assertFalse(nav.picking)
        self.assertEqual(nav.memory.collected, [target])
        self.assertEqual(nav.memory.items[0].state, 'collected')
