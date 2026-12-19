"""Perception on the actual unannotated driving cameras, including JPEG compression."""
import math
import unittest

try:
    import cv2
    import mujoco
except ModuleNotFoundError as exc:
    raise unittest.SkipTest(str(exc)) from exc

from twin.camera_views import CameraViews
from twin.object_vision import object_observations
from twin.stands import driving_scene, DRIVE_HOME, LANES


class TestObjectVision(unittest.TestCase):
    def stand(self, stand, *targets):
        objects = [dict(kind=k, x=x, y=y) for k, x, y in targets]
        br = driving_scene('v6', stand, objects=objects)
        views = CameraViews(br)
        self.addCleanup(views.close)
        return br, views

    @staticmethod
    def detect(br, views):
        views.capture(br, on_floor=False)
        return object_observations(views.images['far'], views.images['near'])

    def check(self, detection, kind, x, y, tolerance):
        bearing, distance, identified = detection
        self.assertEqual(identified, kind)
        actual = distance*math.cos(bearing), distance*math.sin(bearing)
        self.assertLessEqual(math.dist(actual, (x, y)), tolerance, (actual, x, y))

    def test_loaded_pickup_positions(self):
        # Drive the real arm to its home pose and let the tread and springs settle.
        for kind, x, y in (('flex', .202, .0214), ('oval', .202, .014),
                           ('ring', .202, .038), ('cube', .370, -.015)):
            with self.subTest(kind=kind):
                br, views = self.stand('blocks', (kind, x, y))
                br.tw.pi.angles = list(DRIVE_HOME)
                for _ in range(round(.42/br.mj_dt)):
                    br.step()
                found = self.detect(br, views)
                self.assertEqual(len(found), 1, found)
                # Only the scorer sees the actual pose after the settling period.
                body = br.d.body('chassis')
                dx, dy, _ = br.d.xpos[br.targets[0]] - body.xpos
                yaw = math.atan2(body.xmat[3], body.xmat[0])
                c, s = math.cos(yaw), math.sin(yaw)
                self.check(found[0], kind, c*dx+s*dy, c*dy-s*dx,
                           .007 if kind == 'cube' else .004)

    def test_near_partial_arc_and_pitch(self):
        br, views = self.stand('empty', ('flex', .202, .0214))
        for pitch in (0., math.radians(1)):
            br.d.qpos[3:7] = math.cos(pitch/2), 0., math.sin(pitch/2), 0.
            for x in (.202, .25):
                with self.subTest(x=x, pitch=pitch):
                    br.d.joint('target_0').qpos[0] = x
                    views.capture(br, on_floor=False)
                    found = object_observations(None, views.images['near'])
                    self.assertEqual(len(found), 1, found)
                    self.check(found[0], 'flex', x, .0214, .005)

    def test_multiple_colours_and_far_only(self):
        targets = [('flex', .202, .0214), ('oval', .56, .105),
                   ('cube', .66, 0.), ('ring', .80, -.17)]
        br, views = self.stand('empty', *targets)
        combined = self.detect(br, views)
        distant = object_observations(views.images['far'])
        for found, expected in ((combined, targets), (distant, targets[1:])):
            self.assertEqual(len(found), len(expected), found)
            for detection, target in zip(found, expected):
                self.check(detection, *target, .045)

    def test_same_colour_overlap_between_cameras(self):
        br, views = self.stand('empty', ('flex', .365, -.057), ('flex', .365, .057))
        found = self.detect(br, views)
        self.assertEqual(len(found), 2, found)
        for detection, y in zip(sorted(found), (-.057, .057)):
            self.check(detection, 'flex', .365, y, .015)

    def test_obstacles_and_terrain_are_not_payloads(self):
        for stand in ('empty', 'blocks', 'terrain'):
            br, views = self.stand(stand)
            for y in LANES.values() if stand == 'terrain' else (0.,):
                with self.subTest(stand=stand, y=y):
                    br.d.qpos[1] = y
                    self.assertEqual(self.detect(br, views), [])

    def test_no_frame(self):
        for frame in (None, b'', b'corrupt JPEG'):
            self.assertEqual(object_observations(frame, frame), [])
