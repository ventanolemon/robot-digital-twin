"""Checks on the stand controller, including real MuJoCo contacts."""
import math
import unittest

from twin.braking import stopping_path
from twin.stands import SURFACES


class TestStoppingPath(unittest.TestCase):
    def test_closing_speed_grip_grade_and_latency(self):
        for mu in SURFACES.values():
            curve = [stopping_path(i / 100, mu, .044) for i in range(101)]
            self.assertEqual(curve[0], 0.)
            self.assertTrue(all(a < b for a, b in zip(curve, curve[1:])))
        dry, smooth, slick = (stopping_path(.70, mu, .044) for mu in (.9, .4, .16))
        self.assertLess(dry, smooth)
        self.assertLess(smooth, slick)
        self.assertGreater(stopping_path(.70, .4, .044, .15), smooth)
        self.assertAlmostEqual(stopping_path(.70, .16, 0), slick - .70*.044)
        self.assertEqual(stopping_path(-.70, .16, .044), 0.)


class TestBrakeGuard(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        try:
            import mujoco
        except ImportError as exc:
            raise unittest.SkipTest('нужен пакет mujoco') from exc
        from run_viewer import Sim
        cls.Sim = Sim

    def test_actual_contact_friction_and_surface_reset(self):
        s = self.Sim(stand='empty')
        for tyres in ('rigid', 'tread'):
            for surface, mu in SURFACES.items():
                s._apply(dict(cmd='stand', stand='terrain', lane='curbs',
                              tyres=tyres, surface=surface))
                self.assertEqual(s.snapshot['surface'], surface)
                b = s.br
                for _ in range(70):
                    s.step()
                contacts = [c for c in b.d.contact if b.m.geom('floor').id in c.geom]
                self.assertTrue(contacts)
                for c in contacts:
                    self.assertAlmostEqual(c.friction[0], mu)
                self.assertAlmostEqual(b.m.geom('curbs_0').friction[0], mu)
                self.assertEqual(b.course.status()['braking']['mu'], .16)
                self.assertEqual(b.course.status()['braking']['confidence'], 0.)
        scene = s.scene_id
        for invalid in ['ice', None, []]:
            with self.assertRaises(ValueError):
                s._apply(dict(cmd='stand', stand='blocks', surface=invalid))
        self.assertEqual(s.scene_id, scene)
        s._apply(dict(cmd='reset'))
        self.assertEqual(s.snapshot['surface'], 'slick')
        self.assertIsNone(s.snapshot['drive']['braking']['last_mm'])

    def test_yaw_changes_side_limits_without_wheel_rotation(self):
        b = self.Sim(stand='empty').br
        from twin.sonars import measure
        b.motion.velocity, b.motion.yaw_rate = .30, 2.
        # Physical state alone must not override the estimated motion.
        b.d.qvel[0], b.d.qvel[5] = -.45, -2.
        measure(b)
        _, left, right = b.course.limits
        self.assertLess(left, right)
        b.motion.yaw_rate = -2.
        measure(b)
        self.assertEqual(b.course.limits[1:], (right, left))
        b.motion.velocity = b.motion.yaw_rate = 0.
        for wheel in b.wheels:
            b.d.qvel[wheel['dof']] = 20.
        measure(b)
        self.assertEqual(b.braking.current['speed_mm_s'], 0)

    def test_between_axial_beams_and_manual_escape(self):
        s = self.Sim(stand='blocks')
        b = s.br
        b.course.move(0, .52, .042)
        data = b.course.status()
        self.assertLess(data['mm'][0], 330)
        self.assertAlmostEqual(data['ray_axes'][0][1], math.sin(math.radians(8)))
        s._apply(dict(cmd='drive', vl=100, vr=100))
        for _ in range(600):
            s.step()
        self.assertTrue(b.tw.uno.drive_locked)
        self.assertIsNone(b.course.contact)
        self.assertGreaterEqual(b.tw.uno.sonar_mm[0], 150)
        b.course.clear()
        for _ in range(50):
            s.step()
        self.assertTrue(b.tw.uno.drive_locked)
        self.assertTrue(b.course.status()['allowed']['forward'])
        self.assertEqual(s.manual['vl'], 0)

    def test_sudden_obstacle_at_speed_on_slick_floor(self):
        s = self.Sim(stand='empty', surface='slick')
        b = s.br
        s._apply(dict(cmd='drive', vl=100, vr=100))
        for _ in range(650):
            s.step()
        self.assertGreater(b.d.qvel[0], .65)
        # A new echo between the fixed stop threshold and the forecast.
        # The editor can be used while paused, so no extra step is needed.
        x = b.d.qpos[0]
        b.course.move(0, x + .171 + b.course.h + .340, 0.)
        trigger = b.course.status()['braking']['trigger']
        self.assertTrue(b.tw.uno.drive_locked)
        self.assertTrue(all(h.braking for h in b.tw.bridges))
        self.assertGreater(trigger['distance_mm'], 320)
        self.assertGreater(trigger['threshold_mm'], trigger['distance_mm'])
        self.assertEqual(b.d.qpos[0], x)
        from twin.sonars import measure
        grade = b.braking.grade
        for _ in range(75):
            measure(b)
        self.assertEqual(b.braking.grade, grade)
        self.assertEqual(b.braking.last_mm, 0.)
        for _ in range(450):
            s.step()
        stop = b.course.status()
        self.assertIsNone(b.course.contact)
        self.assertFalse(stop['allowed']['forward'])
        self.assertTrue(stop['allowed']['reverse'])
        self.assertGreater(stop['mm'][0], 150)
        self.assertEqual(stop['braking']['phase'], 'hold')
        self.assertGreater(stop['braking']['last_mm'], 120)
        self.assertLess(stop['braking']['last_mm'], trigger['path_mm'])
        self.assertAlmostEqual(stop['braking']['last_mm'], 1000*(b.d.qpos[0] - x), delta=1)

    def test_rigid_wheels_hold_despite_inertial_bias(self):
        s = self.Sim(stand='terrain', lane='slope', tyres='rigid')
        b = s.br
        for _ in range(500):
            s.step()
        s._apply(dict(cmd='drive', vl=42, vr=42))
        for _ in range(3500):
            s.step()
        self.assertTrue(b.tw.uno.drive_locked)
        x = b.d.qpos[0]
        for _ in range(800):
            s.step()
        self.assertAlmostEqual(x, b.d.qpos[0], delta=.005)
        self.assertGreater(b.tw.uno.sonar_mm[0], 120)
        self.assertLess(abs(b.d.qvel[0]), .005)

    def test_downhill_does_not_creep_into_wall(self):
        s = self.Sim(stand='terrain', lane='slope', surface='slick')
        b = s.br
        s._apply(dict(cmd='drive', vl=100, vr=100))
        wall = b.m.geom('perimeter_1').id
        for _ in range(4800):
            s.step()
            self.assertNotIn(wall, b.d.contact.geom)
        self.assertTrue(b.tw.uno.drive_locked)
        self.assertGreater(b.d.qpos[0], 1.9)
        self.assertGreater(b.tw.uno.sonar_mm[0], 120)
        self.assertLess(abs(b.d.qvel[0]), .005)
        self.assertLess(b.tw.hill_hold, 0.)
        self.assertEqual(b.braking.phase, 'hold')
        s._apply(dict(cmd='drive', vl=-40, vr=-40))
        s.step()
        self.assertEqual(b.tw.hill_hold, 0.)
