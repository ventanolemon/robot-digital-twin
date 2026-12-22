"""Containment, support and relative motion in the stock 4WD reservoir."""
import math
import unittest

import numpy as np

try:
    import mujoco as mj
except ModuleNotFoundError as exc:
    raise unittest.SkipTest('нужен пакет mujoco') from exc

from twin.cargo import contained, in_bin, load_snapshot
from twin.ring_delivery import RingDelivery
from twin.stands import driving_scene


class TestCargo(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.br = driving_scene('v6', 'empty', objects=[
            dict(kind='flex', x=.34, y=.0214), dict(kind='flex', x=.47, y=.0214)])
        m, d = cls.br.m, cls.br.d
        # Fixture only. Let the walls compress the two initially flat loops
        # and gravity settle the stack. No grasp or drive sequence is involved.
        for i in range(2):
            d.joint(f'target_{i}').qpos[:] = (.021, -.00115, .1735 + .021*i, 1., 0., 0., 0.)
        mj.mj_step(m, d, nstep=200)
        cls.positions = d.qpos.copy()

    def setUp(self):
        self.m, self.d = self.br.m, self.br.d
        self.br.cargo = {0}
        self.br.object_kinds = ['flex', 'flex']
        self.d.qpos[:] = self.positions
        self.d.qvel[:] = 0.
        mj.mj_forward(self.m, self.d)

    def test_physical_support_via_previous_layer_only(self):
        self.assertTrue(in_bin(self.br, 0))
        self.assertTrue(in_bin(self.br, 1))
        self.br.cargo.clear()
        self.assertFalse(in_bin(self.br, 1))
        self.assertTrue(in_bin(self.br, 0))
        self.br.cargo.update((0, 1))
        # Still touching one another, but now neither touches the bottom.
        for i in range(2):
            self.d.joint(f'target_{i}').qpos[2] += .002
        mj.mj_forward(self.m, self.d)
        for i in range(2):
            self.assertTrue(contained(self.br, i))
            self.assertFalse(in_bin(self.br, i))

    def test_top_lip_side_and_bottom(self):
        # The centres still fit when the outer surface protrudes.
        for i, axis, delta in ((1, 2, .006), (0, 1, .002), (0, 2, -.001)):
            with self.subTest(layer=i, axis=axis):
                self.d.qpos[:] = self.positions
                self.d.joint(f'target_{i}').qpos[axis] += delta
                mj.mj_forward(self.m, self.d)
                self.assertFalse(contained(self.br, i))
                self.assertFalse(in_bin(self.br, i))

    def test_contact_with_gripper_prevents_credit(self):
        # Static contact query only. Do not integrate through the gripper.
        self.d.joint('base_yaw').qpos[0] = math.pi
        self.d.joint('lower_joint').qpos[0] = math.radians(18)
        self.d.joint('middle_joint').qpos[0] = math.radians(126)
        mj.mj_forward(self.m, self.d)
        self.assertTrue(any(self.m.geom('jaw_l_geom').id in c.geom for c in self.d.contact))
        self.assertTrue(contained(self.br, 1))
        self.assertFalse(in_bin(self.br, 1))

    def test_shared_translation_and_rotation_are_not_slip(self):
        chassis = self.d.body('chassis')
        v, omega = np.array([.50, -.30, 0.]), np.array([0., 0., 1.5])
        self.d.qvel[:3] = v
        self.d.qvel[3:6] = chassis.xmat.reshape(3, 3).T @ omega
        for i in range(2):
            body = self.d.body(f'target_{i}')
            vel = self.d.joint(f'target_{i}').qvel
            vel[:3] = v + np.cross(omega, body.xpos - chassis.xpos)
            vel[3:] = body.xmat.reshape(3, 3).T @ omega
        mj.mj_forward(self.m, self.d)
        self.assertTrue(in_bin(self.br, 0))
        self.assertTrue(in_bin(self.br, 1))
        self.d.joint('target_1').qvel[0] += .05
        mj.mj_forward(self.m, self.d)
        self.assertTrue(contained(self.br, 1))
        self.assertFalse(in_bin(self.br, 1))

    def test_delivery_waits_for_consecutive_checks_and_never_awards_on_timeout(self):
        # Test the controller on the settled fixture. Skipping the trajectory
        # here isolates its sampling clock and the release confirmation gate.
        b = self.br
        b.k = b.t = 0
        ctrl = RingDelivery(.202, .0214)
        ctrl.pick.index = 1
        ctrl.pick.poses = [(125, 80, 79)]
        ctrl.start_transfer(b)
        ctrl.transfer.i = len(ctrl.transfer.plan)
        for sample in range(12):
            b.k = 25 * sample
            b.t = b.k * b.mj_dt
            _, outcome = ctrl.tick(b)
            self.assertEqual(outcome, 'ok' if sample == 11 else None)
        self.assertEqual(b.cargo, {0})
        self.assertEqual(ctrl.index, 1)
        ctrl.result = None
        ctrl.samples = 11
        b.d.joint('target_1').qpos[2] += .06
        mj.mj_forward(b.m, b.d)
        b.k += 25
        self.assertIsNone(ctrl.tick(b)[1])
        self.assertEqual(ctrl.samples, 0)
        b.k += 12000
        b.t = b.k * b.mj_dt
        self.assertEqual(ctrl.tick(b)[1], 'unseated')
        self.assertEqual(b.cargo, {0})
        b.k = b.t = 0

    def test_snapshot_uses_confirmed_indices(self):
        self.assertEqual(load_snapshot(self.br), [dict(index=0, kind='flex')])
        self.br.cargo.add(1)
        self.assertEqual(load_snapshot(self.br), [dict(index=i, kind='flex') for i in (0, 1)])
        self.br.object_kinds[0] = None
        self.assertFalse(contained(self.br, 0))
        self.assertFalse(in_bin(self.br, 0))
        self.assertEqual(load_snapshot(self.br), [dict(index=1, kind='flex')])

    def corrections(self, dx=0., dy=0., dz=0.):
        """Phases that are added before the arm leaves the bin."""
        b = self.br
        b.k = b.t = 0
        ctrl = RingDelivery(.202, .0214)
        ctrl.pick.index = 1
        ctrl.pick.poses = [(125, 80, 79)]
        ctrl.start_transfer(b)
        move = ctrl.transfer
        move.i = next(i for i, row in enumerate(move.plan) if row[0] == 'Возврат руки')
        before = len(move.plan)
        self.d.joint('target_1').qpos[:3] += (dx, dy, dz)
        mj.mj_forward(self.m, self.d)
        state = self.d.qpos.copy()
        ctrl.correct(b)
        np.testing.assert_array_equal(self.d.qpos, state)
        return ctrl, move.plan[move.i:move.i + len(move.plan)-before]

    def test_seated_loop_is_not_touched_again(self):
        ctrl, rows = self.corrections(dz=-.0015)
        self.assertEqual(rows, [])
        self.assertEqual(ctrl.presses, 0)

    def test_raised_loop_is_pressed_and_forward_loop_is_pulled_back(self):
        ctrl, rows = self.corrections(dz=.012)
        self.assertEqual({row[0] for row in rows}, {'Повторный прижим'})
        self.assertGreater(ctrl.extra, 0.)
        ctrl, rows = self.corrections(dx=.030, dz=.015)
        self.assertEqual({row[0] for row in rows}, {'Сдвиг кольца к середине'})

    def test_corrections_are_limited(self):
        ctrl, _ = self.corrections(dz=.012)
        for _ in range(60):
            ctrl.transfer.i = next(i for i, row in enumerate(ctrl.transfer.plan) if row[0] == 'Возврат руки')
            ctrl.correct(self.br)
        self.assertEqual(ctrl.presses, 20)
