"""The physical arm must reach and lift before removing a kinematic cube."""
import unittest

import numpy as np

try:
    import mujoco
except ModuleNotFoundError as exc:
    raise unittest.SkipTest('нужен пакет mujoco') from exc

from run_viewer import Sim
from twin.cube_pickup import CubePickup
from twin.stands import DRIVE_HOME


class TestCubePickup(unittest.TestCase):
    def setUp(self):
        self.sim = Sim(stand='blocks')
        self.br = self.sim.br
        self.course = self.br.course
        self.cube = self.br.d.mocap_pos[0]
        self.pickup = CubePickup()

    def step_pickup(self):
        angles, result = self.pickup.tick(self.br)
        if angles is not None:
            self.sim.manual['th'] = angles
        self.sim.step()
        return result

    def test_stopped_in_sonar_zone_only_lift_and_release_score(self):
        self.course.move(0, .357, 0.)
        initial = self.br.d.mocap_pos.copy()
        for _ in range(200):
            self.sim.step()
        self.assertTrue(self.br.tw.uno.drive_locked)
        np.testing.assert_array_equal(self.br.d.mocap_pos, initial)
        start, peak = self.br.t, self.cube[2]
        tip_low = float('inf')
        for _ in range(1500):
            result = self.step_pickup()
            tip_z = self.br.d.site('grip_tip').xpos[2]
            tip_low = min(tip_low, tip_z)
            self.assertIsNone(self.course.contact)
            if result is not None:
                break
            self.assertGreaterEqual(self.cube[2], self.course.h)
            if self.br.t - start < 1.:
                np.testing.assert_array_equal(self.cube, initial[0])
            if self.cube[2] > self.course.h + .01:
                self.assertLessEqual(self.cube[2] - self.course.h, tip_z - tip_low + .002)
            peak = max(peak, self.cube[2])
        self.assertEqual(result, 'ok')
        self.assertGreater(self.br.t - start, 2.)
        self.assertGreater(peak - self.course.h, .075)
        self.assertLess(self.cube[2], 0)
        self.assertEqual(self.sim.manual['th'], DRIVE_HOME)
        np.testing.assert_array_equal(self.br.d.mocap_pos[1:], initial[1:])
        self.assertFalse(self.br.d.warning.number.any())
        self.assertEqual(CubePickup().tick(self.br), (None, 'failed'))

    def test_off_axis_out_of_range_moving_or_absent(self):
        self.course.clear()
        self.assertEqual(CubePickup().tick(self.br), (None, 'failed'))
        for x, y in ((.365, .060), (.365, -.060), (.31, 0.), (.435, 0.)):
            with self.subTest(x=x, y=y):
                self.course.move(0, x, y)
                self.assertEqual(CubePickup().tick(self.br), (None, 'failed'))
                self.assertEqual(self.course.layout()['blocks'][0], [x, y])
        self.course.move(0, .365, 0.)
        self.br.d.qvel[0] = .3
        self.assertEqual(CubePickup().tick(self.br), (None, 'failed'))

    def test_partition_occludes_in_range_cube(self):
        self.course.clear()
        # partition_0 at x=.55 crosses the line between chassis and cube.
        self.br.d.qpos[:2] = (.30, .40)
        mujoco.mj_forward(self.br.m, self.br.d)
        self.course.move(0, .67, .40)
        self.assertEqual(self.pickup.tick(self.br), (None, 'failed'))
        self.assertEqual(self.course.layout()['blocks'][0], [.67, .40])

    def test_time_without_arm_motion_is_not_a_pickup(self):
        self.course.move(0, .37, 0.)
        initial = self.cube.copy()
        for _ in range(1000):
            _, result = self.pickup.tick(self.br)
            if result is not None:
                break
            # Simulate an unresponsive arm by withholding the commands.
            self.sim.step()
        self.assertEqual(result, 'failed')
        np.testing.assert_array_equal(self.cube, initial)

    def test_manual_takeover_during_lift_restores_cube(self):
        self.course.move(0, .39, -.03)
        initial = self.cube.copy()
        for _ in range(1100):
            self.assertIsNone(self.step_pickup())
            if self.cube[2] > self.course.h + .04:
                break
        self.assertGreater(self.cube[2], self.course.h + .04)
        self.pickup.cancel(self.br)
        np.testing.assert_array_equal(self.cube, initial)
        np.testing.assert_array_equal(self.br.d.body('block_0').xpos, initial)
        self.assertEqual(self.pickup.tick(self.br), (None, 'failed'))

    def test_moved_target_is_not_removed(self):
        self.course.move(0, .37, 0.)
        self.assertIsNone(self.step_pickup())
        self.course.move(0, .59, .1)
        self.assertEqual(self.step_pickup(), 'failed')
        self.assertEqual(self.course.layout()['blocks'][0], [.59, .1])
