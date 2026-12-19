"""Use the driving camera's own renderer and JPEG stream for cube detection."""

import math
import unittest

import numpy as np

try:
    import cv2
    import mujoco
except ModuleNotFoundError as exc:
    raise unittest.SkipTest(str(exc)) from exc

from run_viewer import Sim
from twin.camera_views import CameraViews
from twin.cube_vision import cube_observation, cube_observations
from twin.stands import CUBES, LANES


class TestCubeVision(unittest.TestCase):
    def stand(self, name):
        br = Sim(stand=name, objects=[]).br
        views = CameraViews(br)
        self.addCleanup(views.close)
        return br, views

    def observations(self, br, views):
        views.capture(br, on_floor=False)
        raw = views.camera._render(br.m, br.d.qpos, 'cam_far', (480, 360))
        return cube_observation(raw), cube_observation(views.images['far'])

    def check_cube(self, br, views, x, y):
        dx, dy = x - br.d.cam('cam_far').xpos[0], y - br.d.cam('cam_far').xpos[1]
        distance = math.hypot(dx, dy)
        for obs in self.observations(br, views):
            self.assertIsNotNone(obs)
            self.assertAlmostEqual(obs[0], math.atan2(dy, dx), delta=math.radians(1))
            self.assertAlmostEqual(obs[1], distance, delta=.06 * distance)

    def test_start_moved_wall_and_close(self):
        br, views = self.stand('blocks')
        self.check_cube(br, views, *CUBES[0])
        br.course.clear()
        for x, y in ((.75, .17), (.75, -.17), (1.03, 0.), (.35, 0.)):
            with self.subTest(x=x, y=y):
                br.course.move(0, x, y)
                self.check_cube(br, views, x, y)

    def test_empty_distant_clipped_and_arm(self):
        br, views = self.stand('empty')
        self.assertEqual(self.observations(br, views), (None, None))
        br.course.move(0, 2.15, 0.)
        self.check_cube(br, views, 2.15, 0.)
        br.course.move(1, 1.45, .50)  # nearer cube at +21 degrees
        self.check_cube(br, views, 1.45, .50)
        detections = cube_observations(views.images['far'])
        self.assertEqual(len(detections), 2)
        self.assertLess(detections[0][1], detections[1][1])
        self.assertGreater(detections[0][0], detections[1][0])
        br.course.clear()
        br.course.move(0, .65, .22)  # left edge outside frame
        self.assertEqual(self.observations(br, views), (None, None))
        br.course.clear()
        br.d.joint('lower_joint').qpos[0] = math.radians(120)
        br.d.joint('middle_joint').qpos[0] = math.radians(79)
        self.assertEqual(self.observations(br, views), (None, None))

    def test_amber_terrain(self):
        br, views = self.stand('terrain')
        for lane in ('curbs', 'rough'):
            for x in (0., .47, .81):
                with self.subTest(lane=lane, x=x):
                    br.d.qpos[:2] = (x, LANES[lane])
                    self.assertEqual(self.observations(br, views), (None, None))

    def test_shape_and_missing_frame(self):
        hsv = np.zeros((360, 480, 3), np.uint8)
        hsv[210:235, 20:460] = (20, 150, 200)  # yellow strip
        hsv[260:310, 90:140] = (11, 220, 200)  # orange square
        self.assertIsNone(cube_observation(cv2.cvtColor(hsv, cv2.COLOR_HSV2BGR)))
        for frame in (None, b'', b'invalid jpeg'):
            self.assertIsNone(cube_observation(frame))
