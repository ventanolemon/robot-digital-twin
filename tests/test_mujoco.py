# -*- coding: utf-8 -*-
"""Тесты геометрии, MJCF и совместной симуляции с MuJoCo.

Запуск в окружении с MuJoCo:  .venv\Scripts\python.exe -m unittest discover -s tests
Без MuJoCo тесты этого файла пропускаются.
"""
import math
import os
import sys
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

try:
    import mujoco
    HAS_MUJOCO = True
except ImportError:
    HAS_MUJOCO = False

from twin.twin import Twin, load_model
from twin.geometry import (angles_to_joints, arm_fk, check, find_overlaps, joints_to_angles, load_geometry,
                           pose_for_target, total_mass)

MODEL = load_model()
GEO = load_geometry()
P = lambda n: MODEL['params'][n]['v']


class TestGeometryChecks(unittest.TestCase):
    def test_no_overlaps(self):
        self.assertEqual(find_overlaps(GEO), [])

    def test_mass_matches_model(self):
        tm = total_mass(GEO)
        self.assertGreater(tm['unaccounted'], 0.0)
        self.assertAlmostEqual(tm['sum'] + tm['unaccounted'], P('chassis.mass'), places=9)

    def test_stability(self):
        r = check(GEO)
        self.assertGreater(r['stability_margin_m'], 0.03)

    def test_reach_requirement(self):
        r = check(GEO)
        self.assertGreaterEqual(r['reach_floor']['reach_from_front'], GEO['params']['reach_req']['v'])

    def test_reach_covers_e03_cases(self):
        """E-03: центр цели на 9,5…13,5 см от переднего края — все случаи должны быть достижимы."""
        r = check(GEO)
        self.assertGreaterEqual(r['reach_floor']['reach_from_front'], 0.135)

    def test_cameras_cover_required_marks(self):
        r = check(GEO)
        near = r['cameras']['cam_near']
        self.assertLessEqual(near['near_from_front'], 0.07)
        self.assertGreaterEqual(near['far_from_front'], 0.30)
        far = r['cameras']['cam_far']
        self.assertLessEqual(far['near_from_front'], 0.30)
        self.assertEqual(far['far_from_front'], float('inf'))

    def test_place_pose_above_reservoir(self):
        r = check(GEO)
        self.assertLess(r['place']['dist'], 0.01)

    def test_angle_mapping_roundtrip(self):
        for angles in ([115, 90, 90, 90], [115, 20, 160, 0], [100, 170, 10, 180], [130, 45, 45, 60]):
            j = angles_to_joints(GEO, angles)
            back = joints_to_angles(GEO, 0.0, j['q1'], j['q2'], j['opening'])
            self.assertAlmostEqual(back[0], 90.0, places=9)
            for k in (1, 2, 3):
                self.assertAlmostEqual(back[k], angles[k], places=9)

    def test_fk_matches_analytic(self):
        j = angles_to_joints(GEO, [115, 120, 60, 0])
        tip = arm_fk(GEO, 0.0, j['q1'], j['q2'])['tip']
        self.assertGreater(tip[0], GEO['arm']['base']['pos'][0])
        self.assertLess(tip[2], GEO['arm']['base']['pos'][2] + 0.2)


@unittest.skipUnless(HAS_MUJOCO, 'нужен пакет mujoco')
class TestMjcf(unittest.TestCase):
    def _model(self, variant):
        from twin.mjcf import build_mjcf
        m = mujoco.MjModel.from_xml_string(build_mjcf(GEO, MODEL, variant))
        d = mujoco.MjData(m)
        mujoco.mj_resetDataKeyframe(m, d, 0)
        mujoco.mj_forward(m, d)
        return m, d

    def test_loads(self):
        for variant in ('v6', 'ont'):
            m, d = self._model(variant)
            self.assertEqual(m.nq, 16)
            self.assertEqual(m.nv, 15)
            self.assertEqual(m.nu, 8)

    def test_mass_and_shared_params(self):
        m, d = self._model('v6')
        self.assertAlmostEqual(float(m.body_mass.sum()), P('chassis.mass'), delta=1e-3)
        wheel_r = P('wheel.d') / 2.0
        for w in GEO['wheels']:
            gid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, w['name'] + '_geom')
            self.assertAlmostEqual(float(m.geom_size[gid, 0]), wheel_r, places=6)
            bid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, w['name'])
            self.assertAlmostEqual(abs(float(m.body_pos[bid, 1])), P('chassis.track') / 2.0, places=6)
        jid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, GEO['wheels'][0]['joint'])
        self.assertAlmostEqual(float(m.dof_armature[m.jnt_dofadr[jid]]), P('motor.j') * P('motor.gear') ** 2, places=7)

    def test_contacts_are_wheels_only(self):
        m, d = self._model('v6')
        for _ in range(500):
            mujoco.mj_step(m, d)
        names = [mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, i) for i in range(m.ngeom)]
        for i in range(d.ncon):
            pair = {names[d.contact[i].geom1], names[d.contact[i].geom2]}
            self.assertIn('floor', pair)
            self.assertTrue(any(n.startswith('wheel_') for n in pair), pair)
        self.assertGreaterEqual(d.ncon, 4)

    def test_mjcf_matches_analytic_fk(self):
        """Положение кончика захвата в MuJoCo совпадает с аналитической кинематикой."""
        m, d = self._model('v6')
        tip_site = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, 'grip_tip')
        names = ('base_yaw', 'lower_joint', 'middle_joint')
        for yaw, q1, q2 in ((0.0, -0.5, 2.8), (0.0, 1.43, 1.57), (1.2, 0.3, 0.9), (-2.3, -0.4, 2.4), (0.0, 0.0, 0.0)):
            for n, v in zip(names, (yaw, q1, q2)):
                jid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n)
                d.qpos[m.jnt_qposadr[jid]] = v
            mujoco.mj_forward(m, d)
            got = d.site_xpos[tip_site]
            want = arm_fk(GEO, yaw, q1, q2)['tip']
            for k in range(3):
                self.assertLess(abs(float(got[k]) - want[k]), 1e-3, (yaw, q1, q2, k))

    def test_stands_still(self):
        m, d = self._model('v6')
        for _ in range(1000):
            mujoco.mj_step(m, d)
        self.assertLess(abs(float(d.qpos[2])), 0.002)
        self.assertLess(abs(float(d.qpos[0])), 0.002)
        self.assertLess(abs(float(d.qvel[0])), 0.01)


@unittest.skipUnless(HAS_MUJOCO, 'нужен пакет mujoco')
class TestBridge(unittest.TestCase):
    def _drive(self, vl, vr, t_end=3.0):
        from twin.mujoco_bridge import MuJoCoBridge

        def scen(br, t):
            br.tw.pi.vl, br.tw.pi.vr = vl, vr
        br = MuJoCoBridge(MODEL, 'v6')
        return br, br.run(t_end, scen)

    def test_forward_drive_signs_and_speed(self):
        br, s = self._drive(50, 50)
        qv = s['mujoco']['wheel_qvel']
        self.assertTrue(all(v > 0 for v in qv), qv)
        self.assertGreater(s['mujoco']['x'], 1.0)
        v_mj = qv[0] * P('wheel.d') / 2.0
        tw = Twin(MODEL, 'v6')
        tw.run(3.0, lambda t_, t: setattr(t_.pi, 'vl', 50) or setattr(t_.pi, 'vr', 50))
        v_ref = tw.motors['mlf'].wheel_speed
        self.assertLess(abs(v_mj - v_ref) / v_ref, 0.05)
        self.assertLess(abs(qv[0] - qv[1]) / qv[0], 0.05)

    def test_encoder_counts_match_distance(self):
        br, s = self._drive(50, 50)
        dist = s['mujoco']['x']
        n_rev = 2.0 * P('motor.ppr') * P('motor.gear')
        expected = n_rev * dist / (math.pi * P('wheel.d'))
        self.assertLess(abs(br.tw.uno.enc_count[0] - expected) / expected, 0.01)
        self.assertLess(abs(br.tw.uno.enc_count[1] - expected) / expected, 0.01)

    def test_turn_in_place(self):
        br, s = self._drive(-30, 30, 2.0)
        self.assertGreater(s['mujoco']['yaw_deg'], 60.0)
        self.assertLess(abs(s['mujoco']['x']), 0.15)

    def test_watchdog_stops(self):
        from twin.mujoco_bridge import MuJoCoBridge

        def scen(br, t):
            br.tw.pi.vl = br.tw.pi.vr = 40 if t < 0.6 else 0
            br.tw.pi.mute = t >= 0.6
        br = MuJoCoBridge(MODEL, 'v6')
        s = br.run(2.6, scen)
        self.assertEqual(s['watchdog_trips'], 1)
        self.assertLess(max(abs(v) for v in s['mujoco']['wheel_qvel']), 0.5)

    def test_arm_follows_commands(self):
        from twin.mujoco_bridge import MuJoCoBridge

        def scen(br, t):
            br.tw.pi.angles = [115, 120, 60, 180] if t >= 0.2 else [115, 60, 20, 0]
        br = MuJoCoBridge(MODEL, 'v6')
        s = br.run(1.6, scen)
        arm = s['mujoco']['arm_deg']
        self.assertAlmostEqual(arm[1], 30.0, delta=3.0)
        self.assertAlmostEqual(arm[2], 120.0, delta=3.0)
        self.assertAlmostEqual(s['mujoco']['opening_m'], 0.05, delta=0.004)

    def test_ont_feedback_reaches_target(self):
        """В целевом варианте потенциометры должны подтвердить достижение заданных углов."""
        from twin.mujoco_bridge import MuJoCoBridge

        def scen(br, t):
            br.tw.pi.angles = [115, 120, 60, 180] if t >= 0.2 else [115, 60, 20, 0]
        br = MuJoCoBridge(MODEL, 'ont')
        br.run(2.5, scen)
        self.assertTrue(br.tw.uno.reached, br.tw.uno.meas)
        self.assertLess(abs(br.tw.uno.meas[1] - 120.0), 3.0)
        self.assertLess(abs(br.tw.uno.meas[2] - 60.0), 3.0)


@unittest.skipUnless(HAS_MUJOCO, 'нужен пакет mujoco')
class TestGrasp(unittest.TestCase):
    """Захват цели с контактами: подъезд, сжатие, перенос, размещение в резервуаре."""

    def _run(self, **kw):
        from twin.grasp import run_case
        return run_case(MODEL, **kw)

    def test_grasp_and_place(self):
        br, sc, res = self._run(variant='v6', stop=0.10, length=0.05)
        self.assertTrue(res['inside_reservoir'], res)
        self.assertGreater(res['max_object_z'], 0.15)
        self.assertLess(abs(res['stop_error_m']), 0.01)
        fmax = GEO['arm']['gripper']['stall_nm'] / GEO['arm']['gripper']['lever_m']
        self.assertLessEqual(res['max_squeeze_n'], fmax + 1e-6)
        self.assertLessEqual(res['max_servo_current_a'], P('servo.i_stall') + 1e-9)

    def test_e03_cases(self):
        """Все четыре сочетания «остановка 7/10 см × длина цели 5/7 см» (находка E-03).

        Для цели 5 см проверяется попадание в резервуар; для цели 7 см — только подъём и завершение
        сценария: исход размещения не утверждается (цель приезжает стоя и ложится как придётся, см. T-25).
        """
        for stop, length in ((0.07, 0.05), (0.07, 0.07), (0.10, 0.05), (0.10, 0.07)):
            br, sc, res = self._run(variant='v6', stop=stop, length=length)
            self.assertEqual(res['step'], 'done', (stop, length, res['step']))
            self.assertGreater(res['max_object_z'], 0.15, (stop, length, res['max_object_z']))
            self.assertLess(abs(res['stop_error_m']), 0.01, (stop, length, res['stop_error_m']))
            if length < 0.06:
                self.assertTrue(res['inside_reservoir'], (stop, length, res['object_pos']))
            # находки журнала: цель в переносе наклонена (T-30), в v6 цель 7 см застревает на стенке (T-26)
            self.assertGreater(res['carry_tilt_deg'], 45.0, (stop, length, res['carry_tilt_deg']))
            if length > 0.06:
                self.assertLess(res['yaw_rotate_end_deg'], 133.0, (stop, length, res['yaw_rotate_end_deg']))

    def test_target_variant(self):
        br, sc, res = self._run(variant='ont', stop=0.10, length=0.05)
        self.assertTrue(res['inside_reservoir'], res)
        self.assertGreater(res['min_5v'], 5.0)
        self.assertGreaterEqual(res['yaw_rotate_end_deg'], 133.0)      # обратная связь держит позу: поворот не застревает

    def test_target_across_motion_is_not_placed(self):
        """Цель поперёк движения: губки сжимают её торцы, цель выбрасывает."""
        br, sc, res = self._run(variant='v6', stop=0.10, length=0.05, axis='y')
        self.assertFalse(res['inside_reservoir'])
        far = math.hypot(res['object_pos'][0] - res['robot_x'], res['object_pos'][1])
        self.assertTrue(res['max_object_z'] > 0.1 or far > 0.5, res)

    def test_e12_reservoir_outside_near_camera(self):
        """E-12: резервуар вне поля зрения ближней камеры (угол от оптической оси больше 45°)."""
        cam = next(c for c in GEO['cameras'] if c['name'] == 'cam_near')
        resv = next(p for p in GEO['parts'] if p['name'] == 'reservoir')
        pitch = math.radians(cam['pitch_deg'])
        d = (math.cos(pitch), 0.0, math.sin(pitch))
        v = [resv['pos'][k] - cam['pos'][k] for k in range(3)]
        cosang = sum(d[k] * v[k] for k in range(3)) / math.sqrt(sum(x * x for x in v))
        self.assertGreater(math.degrees(math.acos(max(-1.0, min(1.0, cosang)))), 45.0)


if __name__ == '__main__':
    unittest.main()
