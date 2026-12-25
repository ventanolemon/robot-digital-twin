"""Point-profile regressions on synthetic rectified masks. No camera or USB."""

import sys
import unittest
from pathlib import Path

import cv2
import numpy as np

MAIN = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(MAIN / name) for name in ("common", "vision", "manipulator")]
from vision_color_floor_ver_13 import create_vision


class PointBandTest(unittest.TestCase):
    def setUp(self):
        config = MAIN.parents[1] / "color_floor_robot_v2/detector_config_points.yaml"
        self.vision = create_vision(str(MAIN / "calib/data"), config=str(config))
        self.mask = np.zeros((960, 1280), np.uint8)
        cv2.ellipse(self.mask, (630, 400), (160, 155), 0, 0, 360, 255, 96)
        self.mask[:380, 602:658] = 0

    def test_visible_band_does_not_jump_when_hole_flickers(self):
        _, first = self.vision._curved_obs(self.mask, "PINK", 1.)
        # A thin bridge closes the contour without revealing the missing rim.
        self.mask[275:279, 500:760] = 255
        _, second = self.vision._curved_obs(self.mask, "PINK", 1.25)
        self.assertEqual(first.px, second.px)
        self.assertAlmostEqual(first.phi, second.phi)
        self.assertTrue(second.cut)
        self.assertFalse(second.closed)
        u, v = second.px
        self.assertLess(u, 630)
        self.assertTrue(self.mask[v, u])
        _, shifted = self.vision._curved_obs(np.roll(self.mask, 30, axis=1), "PINK", 1.5)
        self.assertEqual(shifted.px, (u + 30, v))

    def test_occluded_grip_point_is_not_interpolated(self):
        self.mask[380:420, 450:480] = 0
        curved, obs = self.vision._curved_obs(self.mask, "PINK", 1.)
        self.assertTrue(curved)
        self.assertIsNone(obs)

    def test_no_point_outside_calibrated_region(self):
        self.vision.hull = np.array([[[1, 1]], [[200, 1]], [[200, 200]]], np.float32)
        _, obs = self.vision._curved_obs(self.mask, "PINK", 1.)
        self.assertIsNone(obs)


if __name__ == "__main__":
    unittest.main()
