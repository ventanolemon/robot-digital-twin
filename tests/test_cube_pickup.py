"""The physical arm must reach and lift before removing a purple cube."""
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
        self.sim = Sim(stand='blocks', objects=[dict(kind='cube',x=.365,y=0.)])
        self.br = self.sim.br
        self.course = self.br.course
        self.cube = self.br.d.joint('target_0').qpos[:3]
        self.pickup = CubePickup()

    def move_cube(self,x,y):
        self.cube[:] = x,y,.0365
        self.br.d.joint('target_0').qvel[:] = 0.
        mujoco.mj_forward(self.br.m,self.br.d)

    def step_pickup(self):
        angles, result = self.pickup.tick(self.br)
        if angles is not None:
            self.sim.manual['th'] = angles
        self.sim.step()
        return result

    def test_stopped_in_sonar_zone_only_lift_and_release_score(self):
        self.move_cube(.357, 0.)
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
            self.assertGreaterEqual(self.cube[2], .035)
            if self.br.t - start < 1.:
                np.testing.assert_allclose(self.cube, [.357,0.,.036],atol=.002)
            if self.cube[2] > self.course.h + .01:
                self.assertLessEqual(self.cube[2] - self.course.h, tip_z - tip_low + .002)
            peak = max(peak, self.cube[2])
        self.assertEqual(result, 'ok')
        self.assertGreater(self.br.t - start, 2.)
        self.assertGreater(peak - self.course.h, .075)
        from twin.stand_objects import retire
        self.assertEqual(self.pickup.index,0)
        retire(self.br, self.pickup.index)
        self.assertLess(self.cube[2], 0)
        self.assertEqual(self.sim.manual['th'], DRIVE_HOME)
        np.testing.assert_array_equal(self.br.d.mocap_pos, initial)
        self.assertFalse(self.br.d.warning.number.any())
        self.assertEqual(CubePickup().tick(self.br), (None, 'failed'))

    def test_yellow_block_is_never_eligible(self):
        barrier = Sim(stand='blocks',objects=[]).br
        barrier.course.move(0,.365,0.)
        self.assertEqual(CubePickup().tick(barrier),(None,'failed'))
        self.assertEqual(barrier.course.layout()['blocks'][0],[.365,0.])

    def test_off_axis_out_of_range_moving_or_absent(self):
        self.course.clear()
        self.move_cube(1.,.25)
        self.assertEqual(CubePickup().tick(self.br), (None, 'failed'))
        for x, y in ((.365, .060), (.365, -.060), (.31, 0.), (.435, 0.)):
            with self.subTest(x=x, y=y):
                self.move_cube(x, y)
                self.assertEqual(CubePickup().tick(self.br), (None, 'failed'))
                self.assertEqual(self.cube[:2].tolist(), [x, y])
        self.move_cube(.365, 0.)
        self.br.d.qvel[0] = .3
        self.assertEqual(CubePickup().tick(self.br), (None, 'failed'))

    def test_partition_occludes_in_range_cube(self):
        self.course.clear()
        # partition_0 at x=.55 crosses the line between chassis and cube.
        self.br.d.qpos[:2] = (.30, .40)
        mujoco.mj_forward(self.br.m, self.br.d)
        self.move_cube(.67, .40)
        self.assertEqual(self.pickup.tick(self.br), (None, 'failed'))
        self.assertEqual(self.cube[:2].tolist(), [.67, .40])

    def test_time_without_arm_motion_is_not_a_pickup(self):
        self.move_cube(.37, 0.)
        initial = self.cube.copy()
        for _ in range(1000):
            _, result = self.pickup.tick(self.br)
            if result is not None:
                break
            # Simulate an unresponsive arm by withholding the commands.
            self.sim.step()
        self.assertEqual(result, 'failed')
        np.testing.assert_allclose(self.cube, initial,atol=.001)

    def test_manual_takeover_during_lift_restores_cube(self):
        self.move_cube(.39, -.03)
        initial = self.cube.copy()
        for _ in range(1100):
            self.assertIsNone(self.step_pickup())
            if self.cube[2] > self.course.h + .04:
                break
        self.assertGreater(self.cube[2], self.course.h + .04)
        self.pickup.cancel(self.br)
        np.testing.assert_allclose(self.cube, initial,atol=.001)
        np.testing.assert_array_equal(self.br.d.body('target_0').xpos, initial)
        self.assertEqual(self.pickup.tick(self.br), (None, 'failed'))

    def test_moved_target_is_not_removed(self):
        self.move_cube(.37, 0.)
        self.assertIsNone(self.step_pickup())
        self.move_cube(.59, .1)
        self.assertEqual(self.step_pickup(), 'failed')
        self.assertEqual(self.cube[:2].tolist(), [.59, .1])
