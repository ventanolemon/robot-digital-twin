"""Manual/automatic ownership and a full operator-driven simulator trial."""

import unittest

import numpy as np

try:
    from run_viewer import Sim
    from twin.oval import in_bin
except ModuleNotFoundError as exc:
    if exc.name not in ('mujoco', 'cv2'):
        raise
    raise unittest.SkipTest(str(exc)) from exc


class ManualArmTest(unittest.TestCase):
    def setUp(self):
        self.sim = Sim(flex=True)
        self.lab = self.sim.collection
        self.addCleanup(self.lab.close)

    def command(self, name, **kwargs):
        self.sim._apply({'cmd': name, **kwargs})

    def settled(self, **command):
        self.command('hand', **command)
        self.assertFalse(self.lab.frozen)
        for _ in range(5000):
            self.sim.step()
            if self.lab.frozen:
                break
        self.assertTrue(self.lab.frozen)
        self.assertFalse(self.lab.hand.moving)
        self.assertFalse(self.lab.message, self.lab.message)

    def switch(self, name):
        br = self.sim.br
        positions = br.d.qpos.copy()
        velocity = br.d.qvel.copy()
        time, scene, pose = br.t, self.sim.scene_id, self.lab.pose
        self.command(name)
        self.assertIs(self.sim.br, br)
        self.assertEqual((br.t, self.sim.scene_id, self.lab.pose), (time, scene, pose))
        np.testing.assert_array_equal(br.d.qpos, positions)
        np.testing.assert_array_equal(br.d.qvel, velocity)
        self.assertEqual(self.lab.wheels, (0, 0))
        self.assertEqual(self.lab.rotation, 115)

    def test_operator_steps_and_handoff(self):
        sim = self.sim
        for _ in range(1050):
            sim.step()
        self.switch('manual')
        for name in ('hover', 'down', 'close', 'lift'):
            self.settled(preset=name)
        self.assertTrue(self.lab.gripping())
        self.switch('auto')
        self.assertIsNone(self.lab.hand)
        with self.assertRaises(ValueError):
            self.command('collect')
        self.assertTrue(self.lab.gripping())
        self.switch('manual')
        for name in ('carry', 'rotate', 'release', 'clear'):
            self.settled(preset=name)
        self.assertTrue(self.lab.inside)
        self.assertTrue(in_bin(sim.br))
        self.switch('auto')
        self.assertTrue(in_bin(sim.br))
        self.assertTrue(self.lab.frozen)
        self.assertIsNone(sim.last_pick)
        self.command('place', x=0.42, y=0.08, auto=True)
        self.assertTrue(self.lab.active)
        self.assertFalse(self.lab.frozen)

    def test_axes_pause_stop_and_interruption(self):
        sim = self.sim
        self.command('collect')
        for _ in range(950):
            sim.step()
        self.switch('manual')
        self.assertTrue(self.lab.frozen)
        for axis, value in enumerate((30, 82, 80, 100)):
            self.settled(axis=axis, value=value)
        self.assertAlmostEqual(sim.br.tw.servos[0].angle - 90, 30, delta=1.2)
        np.testing.assert_allclose(self.lab.pose, [82, 80, 100], atol=0.1)
        self.command('place', x=0.4, y=0.05, auto=True)
        self.assertIsNotNone(self.lab.hand)
        self.assertFalse(self.lab.active)
        self.command('hand', axis=0, value=160)
        for _ in range(200):
            sim.step()
        self.command('stop')
        self.assertTrue(self.lab.frozen)
        self.assertFalse(self.lab.hand.moving)
        self.switch('auto')
        self.command('collect')
        self.command('hand', axis=2, value=55)
        self.assertTrue(self.lab.active)
        self.assertIsNone(self.lab.hand)
        self.assertEqual(self.lab.pose, self.lab.observe_pose)

    def test_no_automatic_takeover_or_stale_commands(self):
        self.command('manual')
        self.command('collect')
        self.assertFalse(self.lab.active)
        self.command('hand', scene=-1, axis=2, value=167)
        self.assertFalse(self.lab.hand.moving)
        with self.assertRaises(ValueError):
            self.command('hand', axis=3, value=float('nan'))
        self.command('hand', axis=3, value=999)
        self.assertEqual(self.lab.hand.goal[3], 124)
        self.command('hand', pauseAfter=False)
        self.command('stop')
        self.assertFalse(self.lab.hand.pause_after)
        self.command('hand', paused=False)
        self.assertFalse(self.lab.frozen)
        self.switch('auto')
        self.assertTrue(self.lab.frozen)
        self.command('stop')
        self.assertTrue(self.lab.frozen)
