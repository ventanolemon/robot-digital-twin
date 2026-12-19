"""Tests for the two-camera search and for playback independent of the live scene."""

import json
import unittest

import numpy as np

try:
    import cv2
    import mujoco

    from run_viewer import Sim
    from twin.collection import TITLES, place_on_floor
    from twin.oval import in_bin
    from twin.ring_navigation import Navigator, Observation, green
except ModuleNotFoundError as exc:
    if exc.name not in ('mujoco', 'cv2'):
        raise
    raise unittest.SkipTest(str(exc)) from exc


class TestNavigator(unittest.TestCase):
    def test_loss_brakes_then_sweeps_and_stops(self):
        nav = Navigator()
        self.assertFalse(green(np.zeros((360, 480, 3), np.uint8)).any())
        left, right = nav.update(Observation(0.6, -0.038, 'far'), 0, 0, 0)
        self.assertGreater(min(left, right), 0)
        self.assertEqual(nav.update(None, 0, 0.01, 0), (0, 0))
        for _ in range(37):
            left, right = nav.update(None, -50, 0, -10)
            self.assertGreater(left, 0)
            self.assertEqual(left, -right)
        self.assertEqual(nav.update(None, -50, 0, -10), (0, 0))
        self.assertEqual(nav.phase, 'Цель не найдена')
        nav.update(Observation(0.7, 0.04, 'far'), 0, 0, 0)
        self.assertEqual(nav.side, 1)
        self.assertEqual(nav.sweep, 0)

    def test_round_ring_finishes_approach_before_lock(self):
        nav = Navigator()
        self.assertEqual(nav.update(Observation(.209, .038, 'near'), 0, 0, 0), (1, 1))
        self.assertEqual(nav.update(Observation(.205, .038, 'near'), 0, 0, 0), (0, 0))
        self.assertEqual(nav.phase, 'Остановка')
        self.assertEqual(nav.update(Observation(.209, .038, 'near', True), 0, 0, 0), (0, 0))

    def test_grasp_requires_stable_chassis(self):
        nav = Navigator()
        obs = Observation(0.204, 0.038, 'near')
        for gyro, distance in [(5, 0), (0, 0.004), (0, 0), (0, 0)]:
            self.assertEqual(nav.update(obs, gyro, distance, 0), (0, 0))
            self.assertNotEqual(nav.phase, 'Проверка обода')
        nav.update(obs, 0, 0, 0)
        self.assertEqual(nav.phase, 'Проверка обода')


class TestCollection(unittest.TestCase):
    def setUp(self):
        self.sim = Sim(lab=True)
        self.addCleanup(self.sim.collection.close)

    def test_place_does_not_teleport_robot_or_reset_time(self):
        sim = self.sim
        br = sim.br
        sim._apply({'cmd': 'drive', 'vl': 45, 'vr': 45})
        for _ in range(400):
            sim.step()
        base = br.d.body('chassis').xpos.copy()
        self.assertGreater(base[0], 0.02)
        now = br.t
        sim._apply({'cmd': 'place', 'x': float(base[0]) + 0.5, 'y': 0.1, 'auto': True})
        self.assertTrue(sim.collection.active)
        self.assertEqual(br.t, now)
        np.testing.assert_allclose(br.d.body('chassis').xpos, base, atol=0.001)
        sim._apply({'cmd': 'place', 'x': 0.7, 'y': 0.2, 'auto': False})
        self.assertFalse(sim.collection.active)
        pos = br.d.qpos.copy()
        for x in (float('nan'), float('inf'), 2.8, base[0]):
            with self.assertRaises(ValueError):
                place_on_floor(br, x, 0.0)
        np.testing.assert_array_equal(br.d.qpos, pos)

    def test_replays_seek_pause_and_restore_scene(self):
        sim = self.sim
        live = sim.br
        sim._apply({'cmd': 'collect'})
        for name in TITLES:
            sim._apply({'cmd': 'replay', 'name': name})
            r = sim.replay
            self.assertTrue(0 < r.pick < r.duration)
            sim._apply({'cmd': 'playback', 'position': r.pick, 'paused': True})
            r.update(1)
            self.assertAlmostEqual(r.position, r.pick)
            sim._apply({'cmd': 'playback', 'paused': False})
            r.update(100)
            sim._publish()
            self.assertTrue(sim.snapshot['replay']['ended'])
            self.assertGreater(sim.snapshot['tel']['obj'][2], 0.04)
            if name == 'oval':
                self.assertTrue(r.pick < r.drop < r.duration)
                self.assertTrue(in_bin(sim.br))
            json.dumps(sim.snapshot, allow_nan=False)
        sim._apply({'cmd': 'lab'})
        self.assertIs(live, sim.br)
        self.assertTrue(sim.collection.active)
        self.assertEqual(live.t, 0.0)

    def test_camera_layers_and_replay_seek(self):
        sim = self.sim
        sim._apply({'cmd': 'replay', 'name': 'oval'})
        self.addCleanup(sim.replay.close)
        replay = sim.replay
        replay.seek(replay.pick + 1)
        replay.paused = True
        replay.refresh()
        views = replay.views

        def read(key):
            return cv2.imdecode(np.frombuffer(views.images[key], np.uint8), cv2.IMREAD_COLOR)

        for name in ('near', 'far'):
            self.assertEqual(read(name).shape, (360, 480, 3))
            self.assertGreater(cv2.absdiff(read(name), read(name + '-overlay')).sum(), 10000)
            self.assertGreater((read(name + '-mask')[:, :, 0] > 127).sum(), 500)
        self.assertIsNotNone(replay.point)
        yellow = cv2.inRange(read('near-overlay'), (0, 150, 175), (80, 255, 255))
        self.assertGreater(cv2.countNonZero(yellow), 20)
        replay.seek(0)
        replay.refresh()
        self.assertEqual((read('near-mask')[:, :, 0] > 127).sum(), 0)
        self.assertFalse(in_bin(sim.br))

    def test_oval_transfer_and_bin_score(self):
        sim = self.sim
        sim._apply({'cmd': 'shape', 'shape': 'oval'})
        self.addCleanup(sim.collection.close)
        sim._apply({'cmd': 'collect'})
        stages = set()
        while sim.collection.active and sim.br.t < 40:
            sim.step()
            stages.add(sim.collection.phase)
        self.assertIn('Разжим над контейнером', stages)
        self.assertTrue(sim.collection.inside, sim.collection.message)
        self.assertTrue(sim.last_pick.delivered)
        self.assertTrue(in_bin(sim.br))
        # A suspended object above the opening is not a deposit.
        sim.br.d.joint('target_0').qpos[2] += 0.06
        mujoco.mj_forward(sim.br.m, sim.br.d)
        self.assertFalse(in_bin(sim.br))
        sim._apply({'cmd': 'replay', 'name': 'last'})
        self.addCleanup(sim.replay.close)
        self.assertTrue(sim.br.oval)
        sim.replay.seek(sim.replay.duration)
        self.assertTrue(in_bin(sim.br))

    def test_find_behind_and_hold(self):
        sim = self.sim
        sim._apply({'cmd': 'place', 'x': -0.38, 'y': 0.19, 'auto': True})
        phases = set()
        while sim.collection.active and sim.br.t < 35:
            sim.step()
            phases.add(sim.collection.phase)
        self.assertIn('Поиск по кругу', phases)
        self.assertIn('Подъезд', phases)
        self.assertTrue(sim.collection.frozen, sim.collection.message)
        self.assertGreater(sim.br.body_pos('target_0')[2], 0.04)
        now = sim.br.t
        sim.step()
        self.assertEqual(sim.br.t, now)
        sim._apply({'cmd': 'replay', 'name': 'last'})
        self.assertIn('Поиск по кругу', [frame[0] for frame in sim.replay.frames])
        sim.replay.seek(sim.replay.duration)
        self.assertGreater(sim.br.body_pos('target_0')[2], 0.04)
        sim._apply({'cmd': 'lab'})
        self.assertEqual(sim.br.t, now)
        self.assertTrue(sim.collection.frozen)
        sim._apply({'cmd': 'drive', 'vl': 20, 'vr': 20})
        sim.step()
        self.assertGreater(sim.br.t, now)

    def test_lost_visual_confirmation_only_retries_once(self):
        sim = self.sim
        sim._apply({'cmd': 'place', 'x': 0.20, 'y': 0.0375, 'auto': True})
        c = sim.collection
        recording, start = c.recording, c.start
        original = c.bench.sense
        missed = []

        def occlusion():
            if c.pick and c.pick.stage == 'hover':
                missed.append(sim.br.t)
                return sim.br.t, []
            return original()

        c.bench.sense = occlusion
        while c.active and sim.br.t < 18:
            sim.step()
        self.assertEqual(len(missed), 2)
        self.assertGreater(missed[1] - missed[0], 1.5)
        self.assertIs(c.recording, recording)
        self.assertEqual(c.start, start)
        self.assertFalse(c.active)
        self.assertIsNone(sim.last_pick)
        self.assertEqual(c.wheels, (0, 0))
