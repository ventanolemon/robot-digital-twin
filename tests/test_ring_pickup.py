"""Real driving-stand dynamics with free, unassisted payloads."""
import unittest

import numpy as np

try:
    import mujoco as mj
except ModuleNotFoundError as exc:
    raise unittest.SkipTest('нужен пакет mujoco') from exc

from twin.ring_pickup import RingPickup
from twin.stand_objects import retire
from twin.stands import DRIVE_HOME, driving_scene


class TestRingPickup(unittest.TestCase):
    def check_pick(self, objects, forward, left):
        b = driving_scene('v6', 'blocks', objects=objects)
        i = len(objects) - 1
        m, d = b.m, b.d
        sections = [k for k in range(m.ngeom) if m.geom(k).name.startswith(f'target_{i}_geom_')]
        pads = {m.geom(name).id for name in ('jaw_l_geom', 'jaw_r_geom')}
        guards = [m.geom(name).id for name in ('sonar_mount', 'sonar_c_guard', 'sonar_l_guard', 'sonar_r_guard')]
        b.tw.pi.angles = DRIVE_HOME.copy()
        for _ in range(160):
            b.step()
        self.assertLess(d.geom_xpos[sections, 2].mean(), .012)
        kind = objects[i]['kind']
        ctrl = RingPickup(kind, forward, left)
        held = 0
        clearance = .050
        while b.t < 6.:
            pose, result = ctrl.tick(b)
            if result:
                break
            b.tw.pi.angles = pose
            b.step()
            self.assertFalse(d.xfrc_applied.any())
            if b.k % 10 == 0:
                # These collision masks normally exclude the target. Check
                # geometric clearance separately, without changing dynamics.
                old = m.opt.enableflags
                try:
                    m.opt.enableflags |= int(mj.mjtEnableBit.mjENBL_NATIVECCD)
                    for guard in guards:
                        for section in sections:
                            clearance = min(clearance, mj.mj_geomDistance(m, d, guard, section, .050, None))
                finally:
                    m.opt.enableflags = old
            if d.geom_xpos[sections, 2].mean() > .040:
                touching = set()
                for c in d.contact:
                    if any(g in sections for g in c.geom):
                        touching.update(pads.intersection(c.geom))
                held = held + 1 if touching == pads else 0
        self.assertEqual(result, 'ok')
        self.assertEqual(ctrl.index, i)
        self.assertGreaterEqual(held * b.mj_dt, .59)
        self.assertGreater(clearance, 0.)
        self.assertFalse(d.warning.number.any())
        self.assertEqual(b.object_kinds[i], kind)
        if kind == 'flex':
            with self.assertRaises(ValueError):
                retire(b, ctrl.index)
            self.assertEqual(b.object_kinds[i], kind)
        else:
            retire(b, ctrl.index)
            self.assertIsNone(b.object_kinds[i])
        self.assertEqual(pose, DRIVE_HOME)
        b.tw.pi.angles = pose
        for _ in range(300):
            b.step()
        self.assertLess(abs(b.tw.servos[0].angle - 90.), 1.5)
        self.assertFalse(d.warning.number.any())

    def test_corrugated_loop(self):
        self.check_pick([dict(kind='flex', x=.202, y=.0214)], .202, .0214)

    def test_offset_measurement_and_second_target(self):
        self.check_pick([dict(kind='oval', x=.32, y=.58),
                         dict(kind='flex', x=.209, y=.0214)], .214, .024)

    def test_oval_and_round(self):
        for kind, x, y in [('oval', .199, .014), ('ring', .212, .0375)]:
            with self.subTest(kind=kind):
                self.check_pick([dict(kind=kind, x=x, y=y)], x, y)

    def test_rejection_and_cancel_do_not_move_payload(self):
        b = driving_scene('v6', 'empty', objects=[dict(kind='flex', x=.202, y=.0214)])
        pose = b.d.qpos.copy()
        for args in [('oval',), ('flex', .35, .0214), ('flex', .202, 0.)]:
            ctrl = RingPickup(*args)
            self.assertEqual(ctrl.tick(b), (None, 'failed'))
            self.assertIsNone(ctrl.index)
        ctrl = RingPickup('flex')
        self.assertIsNone(ctrl.tick(b)[1])
        ctrl.cancel(b)
        self.assertEqual(ctrl.tick(b), (None, 'failed'))
        self.assertIsNone(ctrl.index)
        np.testing.assert_array_equal(b.d.qpos, pose)
        self.assertEqual(b.object_kinds, ['flex'])
