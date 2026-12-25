"""CPU-only checks for the colour detector. No camera, serial port or robot motion."""
import sys
import tempfile
import time
import unittest
from pathlib import Path

import cv2
import numpy as np

MAIN = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(MAIN / folder) for folder in ('common', 'vision', 'manipulator')]
from vision_color_floor_ver_13 import create_vision, sheet_camera, cfd


class TubeDetection(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.v = create_vision(tmp.name)
        # Synthetic undistorted image, 4 pixels/mm. A measured rectangle
        # deliberately narrower than the field of view.
        self.v.size = (640, 480)
        self.v.maps = None
        self.v.H = np.array([[.025, 0, -8], [0, -.025, 13], [0, 0, 1.]])
        self.v.inverse_H = np.linalg.inv(self.v.H)
        self.v.hull = np.float32([[36, 20], [604, 20], [604, 460], [36, 460]]).reshape(-1, 1, 2)
        self.v.floor_hull = cv2.perspectiveTransform(self.v.hull, self.v.H)
        self.v.cam_ground, self.v.axis_height = (0., 1.), 10.
        self.v.cfg['robot_frame'] = {}
        self.img = np.full((480, 640, 3), 165, np.uint8)

    def detect(self):
        # Advance the mock camera by at least one 15 fps frame even on coarse clocks.
        stamp = max(time.monotonic(), self.v._t + 1/15)
        self.v.cam.last = (stamp, self.img, self.img)
        result = self.v.process()
        self.assertTrue(result.near_ok, self.v.error)
        return result.near

    def test_shadow_on_pink_ring(self):
        cv2.ellipse(self.img, (320, 230), (115, 140), 0, 0, 360, (120, 8, 210), 76)
        self.img[:, :320] //= 4
        for _ in range(3):
            obs, = self.detect()
            self.assertTrue(obs.closed)
            self.assertEqual(obs.color, 'розовый')
            mask = cfd.make_mask(self.img, self.v.ranges['PINK'], self.v.cfg['detection'])
            self.assertEqual(mask[230, 320], 0)
            self.assertGreater(len(obs.cands), 8)
            for x, z, _, _ in obs.cands:
                u, v = self.v._pixel_of(x, z, 1.)
                self.assertTrue(self.v._supported((u, v), mask))
            self.assertLess(np.linalg.norm(np.subtract(obs.px, self.v._pixel_of(obs.x, obs.z, 1.))), 1.5)
        self.assertIsNotNone(self.v.images()['near'])
        self.img.fill(140)
        self.assertEqual(self.detect(), [])
        self.assertFalse(self.v._last_rim)

    def test_partial_ring_does_not_aim_outside_the_visible_arc(self):
        cv2.circle(self.img, (45, 220), 130, (15, 185, 24), 62)
        obs, = self.detect()
        self.assertTrue(obs.curved)
        self.assertTrue(cfd.point_in_calibrated_region(obs.px, self.v.hull))
        self.assertGreater(self.img[obs.px[1], obs.px[0], 1], 170)

    def test_multiple_straight_tubes(self):
        # None of the colours have value or saturation 255.
        for i, bgr in enumerate([(20, 22, 150), (180, 55, 21), (20, 142, 34), (105, 8, 185)]):
            y = 68 + 110 * i
            cv2.line(self.img, (175, y), (450, y), bgr, 52)
        detections = self.detect()
        self.assertCountEqual([o.color for o in detections], ['красный', 'синий', 'зелёный', 'розовый'])
        for o in detections:
            self.assertFalse(getattr(o, 'curved', False))
            self.assertGreater(abs(o.phi), 85)
        self.v.filter_rus = ['зелёный']
        self.assertEqual([o.color for o in self.detect()], ['зелёный'])

    def test_shadows_noise_and_objects_outside_calibration(self):
        self.img[:] = np.linspace(12, 235, 640, dtype=np.uint8)[None, :, None]
        cv2.line(self.img, (13, 80), (13, 320), (0, 124, 0), 16)
        cv2.circle(self.img, (300, 260), 2, (0, 0, 240), -1)
        # Green light reflected by the floor inside a ring, HSV near (56, 145, 85).
        cv2.ellipse(self.img, (320, 185), (92, 73), 0, 0, 360, (36, 85, 43), -1)
        self.assertEqual(self.detect(), [])

    def test_floor_round_trip_with_and_without_measured_arm(self):
        self.v.cfg['robot_frame'] = dict(yaw_deg=12, offset_x_cm=-1, offset_y_cm=2)
        for measured in (True, False):
            self.v.frames.calibrated = measured
            self.v.frames.arm_yaw_deg = -7
            for uv in [(170, 130), (280, 385), (488, 234)]:
                for h in [0., 1.]:
                    p = self.v._floor_fn(h)(*uv)
                    self.assertEqual(self.v._pixel_of(*p, h), uv)
                    self.assertTrue(self.v.floor_visible(*p))
        self.assertIsNone(self.v._floor_fn(1)(5, 5))

    def test_estimated_camera_is_not_arm_calibration(self):
        xy = np.float64([(x, y) for y in (3, 7, 11) for x in (-5, -2, 2, 5)])
        K = np.array([[480., 0., 320.], [0., 480., 240.], [0., 0., 1.]])
        uv = np.column_stack((320+40*xy[:, 0], 240-40*(xy[:, 1]-7)))
        meta = dict(undistorted=True, image_width=640, floor_points_cm=xy, image_points_px=uv)
        np.testing.assert_allclose(sheet_camera(meta, K), [0., 7., 12.], atol=1e-5)
        self.assertFalse(self.v.frames.calibrated)
        self.assertIsNone(sheet_camera(meta, None))
        uv[1] += 120
        self.assertIsNone(sheet_camera(meta, K))

    def test_pi_profile_with_reference_height_uses_mount_from_calib_dir(self):
        profile = Path(cfd.__file__).with_name('detector_config_raspberry_pi.yaml')
        calib_dir = str(MAIN / 'calib' / 'data')
        default = create_vision(calib_dir).frames
        explicit = create_vision(calib_dir, config=str(profile)).frames
        self.assertEqual(explicit.cam_height_cm, default.cam_height_cm)
        self.assertEqual(explicit.cam_pitch_deg, default.cam_pitch_deg)


if __name__ == '__main__':
    unittest.main()
