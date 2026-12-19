"""Physical arm stops and bin contacts on the 4WD model."""
import math
import unittest

try:
    import mujoco as mj
except ModuleNotFoundError as exc:
    raise unittest.SkipTest('нужен пакет mujoco') from exc

from run_viewer import contact_pairs
from twin.assembly import ARM_CONTACT
from twin.mujoco_bridge import MuJoCoBridge


class ArmClearance(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.br = MuJoCoBridge(contacts=True)
        cls.m, cls.d = cls.br.m, cls.br.d

    def pose(self, yaw, shoulder, elbow, opening):
        m, d, g = self.m, self.d, self.br.geo['arm']['gripper']
        mj.mj_resetDataKeyframe(m, d, 0)
        for name, degrees in (('base_yaw', yaw), ('lower_joint', shoulder - 40),
                              ('middle_joint', 180 - elbow)):
            d.joint(name).qpos[0] = math.radians(degrees)
        for side in ('l', 'r'):
            d.joint('jaw_' + side).qpos[0] = g['angle_max'] * opening / 180
        d.ctrl[self.br.act['servo_lower']] = d.joint('lower_joint').qpos[0]
        d.ctrl[self.br.act['servo_middle']] = d.joint('middle_joint').qpos[0]
        d.ctrl[self.br.act['servo_gripper']] = g['open_max'] * opening / 180
        mj.mj_forward(m, d)

    def contacts(self):
        return [({self.m.geom(int(g)).name for g in c.geom}, c.dist)
                for c in self.d.contact if any(self.m.geom_contype[c.geom] & ARM_CONTACT)]

    def test_bin_rim_and_floor_detect_cad_not_only_fingertips(self):
        # Deliberately inject impossible poses just for collision detection.
        # No time integration from a penetrating configuration.
        for pose, surface in (((180, 90, 90, 90), 'reservoir_wall_b'),
                              ((180, 68, 26, 79), 'reservoir_bottom')):
            with self.subTest(surface=surface):
                self.pose(*pose)
                pairs = [pair for pair, distance in self.contacts() if distance < 0]
                for side in ('l', 'r'):
                    self.assertIn({surface, f'jaw_{side}_cad'}, pairs)

    def test_side_wall_stops_rotation_and_allows_withdrawal(self):
        m, d = self.m, self.d
        for sign, side in ((1, 'l'), (-1, 'r')):
            with self.subTest(side=side):
                self.pose(sign * 90, 90, 90, 90)
                self.assertFalse(self.contacts())
                d.ctrl[self.br.act['servo_base']] = sign * math.pi
                mj.mj_step(m, d, nstep=450)
                stopped = sign * math.degrees(d.joint('base_yaw').qpos[0])
                self.assertGreater(stopped, 140)
                self.assertLess(stopped, 165)
                self.assertTrue(any('reservoir_wall_' + side in pair for pair, _ in self.contacts()))
                self.assertTrue(any(name == 'reservoir_wall_' + side for _, name in contact_pairs(self.br)))
                self.assertTrue(all(dist >= -.0001 for _, dist in self.contacts()))
                d.ctrl[self.br.act['servo_base']] *= -1
                mj.mj_step(m, d, nstep=100)
                self.assertLess(abs(math.degrees(d.joint('base_yaw').qpos[0])), stopped - 10)
                self.assertFalse(self.contacts())
                self.assertFalse(any(d.warning.number))

    def test_start_and_transfer_clear_the_bin(self):
        for pose in ((0, 10, 20, 0), (0, 35, 60, 55), (0, 90, 90, 90),
                     (180, 45, 80, 72), (171, 36, 55, 88), (171, 36, 55, 108),
                     (171, 45, 80, 124)):
            with self.subTest(pose=pose):
                self.pose(*pose)
                self.assertFalse(self.contacts())

    def test_folded_servo_stays_clear_under_load(self):
        self.pose(0, 10, 20, 0)
        mj.mj_step(self.m, self.d, nstep=400)
        # The gripper servo starts intersecting the fork below 19.97°.
        self.assertGreater(180 - math.degrees(self.d.joint('middle_joint').qpos[0]), 19.97)
        self.assertFalse(any(self.d.warning.number))

    def test_out_of_range_command_brakes_before_the_elbow_stop(self):
        br = MuJoCoBridge(contacts=True, stand='empty')
        br.tw.pi.angles = [115, 40, 0, 40]
        for _ in range(450):
            br.step()
            elbow = 180 - math.degrees(br.d.joint('middle_joint').qpos[0])
            self.assertGreater(elbow, 19.97)
        self.assertAlmostEqual(elbow, 20., delta=.1)
        self.assertFalse(any(br.d.warning.number))
