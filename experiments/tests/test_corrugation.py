"""Deformation, recovery and full-cycle checks for the simulated ribbed ring."""

import unittest

import numpy as np

try:
    import mujoco

    from run_viewer import Sim
    from twin.collection import build_scene, place_on_floor
    from twin.corrugation import EXPERIMENTS, dimensions
    from twin.oval import in_bin
except ModuleNotFoundError as exc:
    if exc.name not in ('mujoco', 'cv2'):
        raise
    raise unittest.SkipTest(str(exc)) from exc


class TestCorrugation(unittest.TestCase):
    def test_compression_and_free_recovery(self):
        # Fixture only. Opposing test loads are never used by the viewer.
        br = build_scene((0.55, 0), flex=True)
        m, d = br.m, br.d
        m.opt.gravity[:] = 0
        d.joint('target_0').qpos[2] = 0.2
        mujoco.mj_forward(m, d)
        baseline = dimensions(br)
        self.assertAlmostEqual(baseline['width'], 66.3, places=1)
        self.assertAlmostEqual(m.body_mass[m.geom_bodyid[br.sections]].sum(), 0.020)
        left, right = m.geom_bodyid[br.sections[[[3, 4], [11, 12]]]]
        for _ in range(400):
            # Follow the free ring and keep the force pair collinear. A pair
            # fixed in world coordinates would also spin the test piece.
            axis = d.xipos[left].mean(0) - d.xipos[right].mean(0)
            force = 0.07 * axis / np.linalg.norm(axis)
            d.xfrc_applied[left, :3] = -force
            d.xfrc_applied[right, :3] = force
            mujoco.mj_step(m, d)
        compressed = dimensions(br)
        self.assertLess(compressed['width'], baseline['width'] - 6)
        self.assertGreater(compressed['length'], baseline['length'] + 3)
        self.assertLess(compressed['seam'], 0.3)
        d.xfrc_applied[:] = 0.0
        mujoco.mj_step(m, d, nstep=500)
        self.assertAlmostEqual(dimensions(br)['width'], baseline['width'], delta=0.5)
        self.assertFalse(np.any(d.warning.number))

    def test_non_rigid_replay_and_reset(self):
        sim = Sim(flex=True)
        self.addCleanup(sim.collection.close)
        for name, stiffness in EXPERIMENTS.items():
            with self.subTest(name=name):
                sim._apply({'cmd': 'replay', 'name': name})
                player = sim.replay
                self.assertEqual(sim.br.stiffness, stiffness)
                self.assertGreater(dimensions(sim.br)['width'], 65.0)
                self.assertFalse(in_bin(sim.br))
                player.seek(player.duration)
                sim._publish()
                shape = sim.snapshot['tel']['flex']
                self.assertTrue(shape['atBin'])
                self.assertLess(shape['seam'], 0.25)
                self.assertEqual(player.delivered, in_bin(sim.br))
                self.assertEqual(player.delivered, stiffness != 'firm')
                self.assertEqual(player.delivered, shape['clearance'] > 0)
                if stiffness == 'soft':
                    self.assertLess(shape['width'], 55.0)
                place_on_floor(sim.br, 0.55, 0.0)
                self.assertAlmostEqual(dimensions(sim.br)['width'], 66.3, places=1)
        sim._apply({'cmd': 'lab'})
        self.assertTrue(sim.br.flex)

    def test_pick_with_no_assisted_loads(self):
        sim = Sim(flex=True)
        self.addCleanup(sim.collection.close)
        sim._apply({'cmd': 'collect'})
        while sim.collection.active and sim.br.t < 40:
            sim.step()
        self.assertTrue(sim.collection.inside, sim.collection.message)
        self.assertFalse(sim.br.d.xfrc_applied.any())
        self.assertFalse(sim.br.d.warning.number.any())
        self.assertTrue(sim.last_pick.flex)
        self.assertTrue(in_bin(sim.br))
        sim._apply({'cmd': 'replay', 'name': 'last'})
        self.addCleanup(sim.replay.close)
        sim.replay.seek(sim.replay.duration)
        self.assertTrue(in_bin(sim.br))
