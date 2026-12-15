# -*- coding: utf-8 -*-
r"""Исследование размещения камер цифрового двойника.

Отвечает на два вопроса:
  1) под каким углом ставить ближнюю камеру (Pi Camera) и какой участок пола она видит;
  2) какой должна быть вторая камера, куда её поставить и под каким углом, чтобы она начинала
     видеть там, где заканчивает первая.

Считается три вещи:
  * аналитически — полоса пола в поле зрения камеры (точечное отверстие): ближний и дальний край,
    ширина, миллиметры на пиксель, размер трубки на кадре;
  * в сцене MuJoCo двойника — карта видимости пола трассировкой лучей от объектива: что закрывают
    детали робота, рука в дорожной позе и корпус второй камеры;
  * кадры с камеры и штатный детектор 13_3 (гомография): видит ли он трубку и с какой ошибкой.

Запуск: .venv\Scripts\python.exe tools\camera_study.py [--quick]
Результат: out/camera_study/report.md, results.json, *.png. Калибровки кандидатов — build/camera_study/.
"""
import argparse
import copy
import json
import math
import os
import sys
import time
import xml.etree.ElementTree as ET

import cv2
import mujoco
import numpy as np
import yaml

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
from twin.geometry import angles_to_joints, arm_fk, load_geometry          # noqa: E402
from twin.mjcf import build_mjcf                                           # noqa: E402
from twin.twin import load_model                                           # noqa: E402

MAIN = os.path.join(ROOT, 'sources', 'robot_ver_13_3', 'robot', 'main')
for _sub in ('common', 'vision', 'manipulator', 'auto', 'robot_main_ver_13'):
    sys.path.insert(0, os.path.join(MAIN, _sub))
DET = os.path.join(ROOT, 'sources', 'robot_ver_13_3', 'color_floor_robot_v2')
sys.path.insert(0, DET)
import color_floor_detector as cfd                                          # noqa: E402
from vision_color_floor_ver_13 import create_vision                         # noqa: E402

W, H = 1280, 960
TUBE_R, TUBE_L = 0.010, 0.050            # трубка двойника: диаметр 2 см, длина 5 см
TRAVEL = [115.0, 90.0, 90.0, 120.0]      # дорожная поза комплекса 13_3, захват открыт
OUT = os.path.join(ROOT, 'out', 'camera_study')
TMP = os.path.join(ROOT, 'build', 'camera_study')
DROP = ('cam_mount', 'cam_near_body', 'near_lens', 'far_lens', 'cam_far_body', 'cam_near_mass', 'cam_far_mass')
UPPER = (0.15078, 0.0, 0.12017)          # верхнее крепление друга (Fixed_45): оптический центр
LOWER = (0.140, 0.0, 0.0855)             # нижний ряд: объектив на линии переднего края
LOWER_OUT = (0.150, 0.0, 0.0855)         # нижний ряд друга: объектив выступает на 1 см за край
KINDS = (('Pi Camera v2, 4:3', 48.8, (1280, 960)), ('Pi по калибровке комплекса, 4:3', 52.8, (1280, 960)),
         ('Pi Camera v1, 4:3', 41.4, (1280, 960)), ('Pi Camera v3, 4:3', 56.0, (1280, 960)),
         ('Pi Camera v3 wide, 4:3', 67.0, (1280, 960)),
         ('веб-камера 4:3, 56° по горизонтали', 43.5, (640, 480)),
         ('веб-камера 16:9, 56° по горизонтали', 33.3, (1280, 720)))
ZONE = 0.08                              # «объект не далее 8 см перед роботом» (от переднего края)
DIFFUSE = 0.45                            # фоновая составляющая света для варианта «рассеянный свет»
REACH = 0.10                             # вылет руки от переднего края (phy067)


class Cam:
    """Камера: оптический центр в системе робота (x вперёд, y влево, z вверх), наклон вниз, поле."""

    def __init__(self, name, pos, tilt, fovy, size=(W, H)):
        self.name, self.pos, self.tilt, self.fovy = name, tuple(float(v) for v in pos), float(tilt), float(fovy)
        self.w, self.h = size
        self.f = (self.h / 2.0) / math.tan(math.radians(fovy / 2.0))

    def floor_range(self):
        """Ближний и дальний края полосы пола по центральной вертикали кадра (x робота, м)."""
        lo, hi = self.tilt + self.fovy / 2.0, self.tilt - self.fovy / 2.0
        near = self.pos[0] if abs(lo - 90.0) < 1e-6 else self.pos[0] + self.pos[2] / math.tan(math.radians(lo))
        far = self.pos[0] + self.pos[2] / math.tan(math.radians(hi)) if hi > 0.25 else float('inf')
        return near, far

    def depth(self, x):
        t = math.radians(self.tilt)
        return math.cos(t) * (x - self.pos[0]) + math.sin(t) * self.pos[2]

    def half_width(self, x, margin=12):
        return (self.w / 2.0 - margin) / self.f * self.depth(x)

    def scale(self, x):
        """Миллиметры на пиксель в точке пола x: (поперёк кадра, вдоль пола)."""
        dx, dz = x - self.pos[0], self.pos[2]
        s = math.hypot(dx, dz)
        return 1000.0 * s / self.f, 1000.0 * s / (self.f * dz / s)

    def elevation(self, x):
        return math.degrees(math.atan2(self.pos[2], x - self.pos[0]))


def project(C, R, cam, p):
    """Точка мира → пиксель камеры MuJoCo (C, R — её положение и ориентация) или None."""
    v = R.T @ (np.asarray(p, dtype=float) - C)
    if v[2] > -1e-9:
        return None
    return cam.w / 2.0 + cam.f * v[0] / -v[2], cam.h / 2.0 - cam.f * v[1] / -v[2]


class Scene:
    """Сцена MuJoCo с камерами-кандидатами и одной трубкой. Корпуса камер — плата и кронштейн."""

    def __init__(self, cams, bodies=True):
        geo, model = load_geometry(), load_model()
        g = copy.deepcopy(geo)
        g['cameras'] = [dict(name=c.name, pos=list(c.pos), pitch_deg=-c.tilt, fovy_deg=c.fovy) for c in cams]
        xml = build_mjcf(g, model, 'v6', sonars=False, contacts=True,
                         targets=[{'pos': (0.30, 0.0), 'length': TUBE_L, 'yaw': 0.0}])
        root = ET.fromstring(xml)
        chassis = root.find(".//body[@name='chassis']")
        for geom in list(chassis.findall('geom')):
            if geom.get('name') in DROP:
                chassis.remove(geom)
        if bodies:
            for c in cams:
                t = math.radians(c.tilt)
                d = (math.cos(t), 0.0, -math.sin(t))
                for part, back, size in (('pcb', 0.006, (0.0016, 0.025, 0.024)),
                                         ('bracket', 0.020, (0.026, 0.030, 0.028))):
                    ET.SubElement(chassis, 'geom', name='%s_%s' % (c.name, part), type='box',
                                  pos=' '.join('%.6g' % (c.pos[k] - back * d[k]) for k in range(3)),
                                  size=' '.join('%.6g' % (v / 2.0) for v in size), euler='0 %.6g 0' % t,
                                  rgba='0.25 0.25 0.25 1', contype='0', conaffinity='0')
        self.cams = {c.name: c for c in cams}
        self.geo = geo
        self.m = mujoco.MjModel.from_xml_string(ET.tostring(root, encoding='unicode'))
        self.d = mujoco.MjData(self.m)
        mujoco.mj_resetDataKeyframe(self.m, self.d, 0)
        self.renderer = None
        self.set_arm(TRAVEL)
        self.tube(0.30, 0.0, 0.0)
        self.settle(400)

    def _joint(self, name):
        return mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_JOINT, name)

    def set_arm(self, angles):
        j = angles_to_joints(self.geo, angles)
        g = self.geo['arm']['gripper']
        jaw = j['opening'] / g['open_max'] * g['angle_max']
        for name, val in (('lower_joint', j['q1']), ('middle_joint', j['q2']), ('jaw_l', jaw), ('jaw_r', jaw)):
            self.d.qpos[self.m.jnt_qposadr[self._joint(name)]] = val
        for name, val in (('servo_base', 0.0), ('servo_lower', j['q1']), ('servo_middle', j['q2']),
                          ('servo_gripper', j['opening'])):
            self.d.ctrl[mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_ACTUATOR, name)] = val

    def tube(self, x, y, yaw_deg):
        """Положить трубку центром в (x, y), ось под углом yaw к продольной оси робота."""
        jid = self._joint('target_0')
        half = math.radians(yaw_deg) / 2.0
        self.d.qpos[self.m.jnt_qposadr[jid]:self.m.jnt_qposadr[jid] + 7] = [x, y, TUBE_R + 0.0005, math.cos(half), 0, 0, math.sin(half)]
        self.d.qvel[self.m.jnt_dofadr[jid]:self.m.jnt_dofadr[jid] + 6] = 0

    def settle(self, steps=150):
        for _ in range(steps):
            mujoco.mj_step(self.m, self.d)
        mujoco.mj_forward(self.m, self.d)

    def cam_pose(self, name):
        cid = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_CAMERA, name)
        return self.d.cam_xpos[cid].copy(), self.d.cam_xmat[cid].reshape(3, 3).copy()

    def tube_pose(self):
        """Центр трубки и угол её оси в мире (x, y, z, yaw°)."""
        bid = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_BODY, 'target_0')
        p, q = self.d.xpos[bid], self.d.xquat[bid]
        return float(p[0]), float(p[1]), float(p[2]), math.degrees(2.0 * math.atan2(q[3], q[0]))

    def render(self, name):
        if self.renderer is None:
            self.renderer = mujoco.Renderer(self.m, height=H, width=W)
        self.renderer.update_scene(self.d, camera=name)
        return cv2.cvtColor(self.renderer.render(), cv2.COLOR_RGB2BGR)

    def close(self):
        if self.renderer is not None:
            self.renderer.close()
            self.renderer = None


def coverage(sc, name, xs, ys, margin=6):
    """Карта видимости пола: 0 — вне кадра, 1 — пол виден, 2 — перекрыт деталью. Возвращает (карта, кто закрыл)."""
    cam = sc.cams[name]
    C, R = sc.cam_pose(name)
    gid = np.zeros(1, dtype=np.int32)
    floor = mujoco.mj_name2id(sc.m, mujoco.mjtObj.mjOBJ_GEOM, 'floor')
    out = np.zeros((len(xs), len(ys)), dtype=np.int8)
    who = {}
    for i, x in enumerate(xs):
        for j, y in enumerate(ys):
            px = project(C, R, cam, (x, y, 0.0))
            if px is None or not (margin <= px[0] < W - margin and margin <= px[1] < H - margin):
                continue
            vec = np.array([x - C[0], y - C[1], -C[2]])
            dist = mujoco.mj_ray(sc.m, sc.d, C, vec, None, 1, -1, gid)
            # Луч заканчивается в точке пола: любое попадание не в пол — перекрытие.
            if dist < 0 or int(gid[0]) == floor:
                out[i, j] = 1
            else:
                out[i, j] = 2
                key = mujoco.mj_id2name(sc.m, mujoco.mjtObj.mjOBJ_GEOM, int(gid[0])) or '?'
                who[key] = who.get(key, 0) + 1
    return out, who


def strip_range(mask, xs, ys, front, half=0.01):
    """Непрерывный видимый отрезок вдоль центральной полосы |y| ≤ half, см от переднего края."""
    cols = np.where(np.abs(ys) <= half)[0]
    ok = mask[:, cols].min(axis=1) == 1
    idx = np.where(ok)[0]
    if len(idx) == 0:
        return None, None
    start = idx[0]
    end = start
    for k in idx[1:]:
        if k != end + 1:
            break
        end = k
    return round((xs[start] - front) * 100, 1), round((xs[end] - front) * 100, 1)


def zone_fraction(mask, xs, ys, front, depth=ZONE, half=0.06):
    """Доля целевой зоны (0…depth перед краем, ±half по ширине), где пол виден."""
    ix = (xs >= front - 1e-9) & (xs <= front + depth + 1e-9)
    iy = np.abs(ys) <= half + 1e-9
    return float((mask[np.ix_(ix, iy)] == 1).mean())


def calibrate(sc, cam, dists_cm, tag, front):
    """Калибровка «кадр → пол» для камеры-кандидата: метки в зоне видимости, гомография, файлы детектора."""
    folder = os.path.join(TMP, tag)
    os.makedirs(folder, exist_ok=True)
    geo = sc.geo
    ax, ay = geo['arm']['base']['pos'][0], geo['arm']['base']['pos'][1]
    C, R = sc.cam_pose(cam.name)
    floor, image = [], []
    for d in dists_cm:
        x = front + d / 100.0
        half = cam.half_width(x) * 100.0
        shift = (ay - cam.pos[1]) * 100.0
        for s in (-0.85, -0.3, 0.3, 0.85):
            x_cm = shift + s * half
            px = project(C, R, cam, (ax + (x - ax), ay - x_cm / 100.0, 0.0))
            if px is None or not (8 <= px[0] <= W - 8 and 8 <= px[1] <= H - 8):
                raise RuntimeError('метка (%.1f, %.1f) см вне кадра камеры %s: %s' % (x_cm, d, cam.name, px))
            floor.append([round(x_cm, 2), round((x - ax) * 100.0, 2)])
            # Пиксель с индексом i покрывает [i, i+1), его центр — i + 0,5. Гомография строится для индексов пикселей.
            image.append([round(px[0] - 0.5, 2), round(px[1] - 0.5, 2)])
    src = np.array(image, dtype=np.float64).reshape(-1, 1, 2)
    dst = np.array(floor, dtype=np.float64).reshape(-1, 1, 2)
    hm, _ = cv2.findHomography(src, dst, 0)
    back = cv2.perspectiveTransform(src, hm).reshape(-1, 2)
    err = np.linalg.norm(back - dst.reshape(-1, 2), axis=1)
    with open(os.path.join(folder, 'camera_intrinsics.json'), 'w', encoding='utf-8') as fh:
        json.dump({'image_width': W, 'image_height': H,
                   'camera_matrix': [[cam.f, 0.0, W / 2.0], [0.0, cam.f, H / 2.0], [0.0, 0.0, 1.0]],
                   'dist_coeffs': [0.0] * 5, 'note': 'камера MuJoCo: идеальный объектив'}, fh, ensure_ascii=False, indent=2)
    with open(os.path.join(folder, 'floor_calibration.json'), 'w', encoding='utf-8') as fh:
        json.dump({'image_width': W, 'image_height': H, 'homography_image_to_floor': hm.tolist(), 'undistorted': False,
                   'reprojection_rms_cm': round(float(np.sqrt((err ** 2).mean())), 4),
                   'max_reprojection_error_cm': round(float(err.max()), 4), 'points_count': len(floor),
                   'image_points_px': image, 'floor_points_cm': floor,
                   'note': 'метки в зоне видимости камеры-кандидата; координаты — от оси руки, см'}, fh, ensure_ascii=False, indent=2)
    with open(os.path.join(DET, 'detector_config_raspberry_pi.yaml'), encoding='utf-8') as fh:
        cfg = yaml.safe_load(fh)
    cfg['camera'].update(backend='opencv', rotate_180=False, width=W, height=H)
    cfg['calibration'] = {'intrinsics_file': os.path.join(folder, 'camera_intrinsics.json'),
                          'floor_file': os.path.join(folder, 'floor_calibration.json')}
    cfg['mount'] = {'height_cm': round(cam.pos[2] * 100, 2), 'pitch_deg': cam.tilt}
    cfg['floor_calibration'] = {'points_cm': floor}
    with open(os.path.join(folder, 'detector_config.yaml'), 'w', encoding='utf-8') as fh:
        yaml.safe_dump(cfg, fh, allow_unicode=True, sort_keys=False)
    with open(os.path.join(folder, 'frames.json'), 'w', encoding='utf-8') as fh:
        json.dump({'cam_x_m': round(-cam.pos[1], 5), 'cam_z_m': round(cam.pos[0], 5),
                   'arm_right_of_cam_cm': round((ay - cam.pos[1]) * 100, 3),
                   'arm_ahead_of_cam_cm': round((ax - cam.pos[0]) * 100, 3), 'arm_yaw_deg': 0.0, 'calibrated': True},
                  fh, ensure_ascii=False, indent=2)
    return folder


def set_light(sc, ambient):
    """Фоновая составляющая света. По умолчанию 0,1: теневые стороны трубки тёмные и порог V ≥ 70 их отсекает."""
    sc.m.vis.headlight.ambient[:] = ambient


def save_jpg(path, img):
    """Запись кадра в путь с кириллицей: cv2.imwrite на Windows такой путь не открывает."""
    ok, buf = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 88])
    if ok:
        buf.tofile(path)


def load_jpg(path):
    buf = np.fromfile(path, dtype=np.uint8) if os.path.isfile(path) else None
    return cv2.imdecode(buf, cv2.IMREAD_COLOR) if buf is not None else None


class _Frame:
    """Источник кадров для модуля зрения: последний отрендеренный кадр."""

    def __init__(self):
        self.item = None

    def latest(self):
        return self.item


def make_vision(tag):
    folder = os.path.join(TMP, tag)
    vis = create_vision(folder, config=os.path.join(folder, 'detector_config.yaml'))
    vis.cam = _Frame()
    return vis


def observe(sc, vis, name, n=3):
    """Кадр с камеры → что видит детектор 13_3 и три оценки положения трубки (система «робот», м).

    contact          — штатная «контактная точка»: нижняя кромка пятна через гомографию пола;
    centroid_floor   — центр пятна через гомографию пола;
    centroid_plane   — центр пятна, пересечённый с плоскостью на высоте радиуса трубки.
    """
    vis.stabilizers = {k: cfd.CoordinateStabilizer(vis.cfg['stabilization']) for k in vis.ranges}
    cam = sc.cams[name]
    C, R = sc.cam_pose(name)
    frame, obs = None, None
    for _ in range(n):
        frame = sc.render(name)
        vis.cam.item = (time.monotonic(), frame, frame)
        vf = vis.process()
        obs = vf.near[0] if vf is not None and vf.near else None
    out = dict(found=obs is not None, note='')
    dc = vis.cfg['detection']
    hsv = cfd.prepare_hsv(frame, dc)
    target = None
    for _, ranges in vis.ranges.items():
        target, note = cfd.find_target(cfd.mask_from_hsv(hsv, ranges, dc), dc, vis.hull)
        if target is not None:
            break
        out['note'] = note
    if target is None:
        return out, frame, None
    M = cv2.moments(target['contour'])
    c = (M['m10'] / M['m00'], M['m01'] / M['m00'])
    cx, cz = vis.robot_point(*cfd.image_to_floor(c, vis.H))

    def on_plane(px):
        ray = R @ np.array([(px[0] + 0.5 - W / 2.0) / cam.f, -(px[1] + 0.5 - H / 2.0) / cam.f, -1.0])
        p = C + (TUBE_R - C[2]) / ray[2] * ray
        return -float(p[1]), float(p[0])

    pts = target['contour'].reshape(-1, 2).astype(np.float64)
    mean = pts.mean(axis=0)
    vals, vecs = np.linalg.eigh(np.cov((pts - mean).T))
    v = vecs[:, int(np.argmax(vals))]
    half = 2.0 * math.sqrt(float(vals.max()))
    e0, e1 = on_plane(mean - v * half), on_plane(mean + v * half)
    out.update(contact=(obs.x, obs.z) if obs is not None else None, phi=obs.phi if obs is not None else None,
               length=obs.length if obs is not None else None, centroid_floor=(cx, cz), centroid_plane=on_plane(c),
               phi_plane=(math.degrees(math.atan2(e1[0] - e0[0], e1[1] - e0[1])) + 90.0) % 180.0 - 90.0,
               centroid_px=c, area=float(target['area']), bbox=[int(t) for t in target['bbox']])
    return out, frame, target


def truth(sc):
    """Истинное положение трубки в системе «робот»: (x вправо, z вперёд), угол оси phi, ближний конец."""
    x, y, _, yaw = sc.tube_pose()
    psi = math.radians(yaw)
    near = (-(y - TUBE_L / 2.0 * math.sin(psi)), x - TUBE_L / 2.0 * math.cos(psi))
    return (-y, x), (-yaw + 90.0) % 180.0 - 90.0, near


def wrap_axis(a):
    return (a + 90.0) % 180.0 - 90.0


def run_tests(sc, vis, name, spots, front, frames_dir=None, tag=''):
    """Прогон детектора по точкам: spots — (см от края до центра, боковое смещение см, ось °)."""
    rows = []
    for d_cm, y_cm, yaw in spots:
        sc.tube(front + d_cm / 100.0, y_cm / 100.0, yaw)
        sc.settle()
        (tx, tz), tphi, near = truth(sc)
        res, frame, target = observe(sc, vis, name)
        row = dict(d_cm=d_cm, y_cm=y_cm, yaw=yaw, true=(round(tx, 4), round(tz, 4)), true_phi=round(tphi, 1),
                   near_end=(round(near[0], 4), round(near[1], 4)), found=res['found'], note=res.get('note', ''))
        if res['found']:
            for key in ('contact', 'centroid_floor', 'centroid_plane'):
                ex, ez = res[key]
                row[key] = (round(ex - tx, 4), round(ez - tz, 4))
            row['contact_vs_near_end'] = (round(res['contact'][0] - near[0], 4), round(res['contact'][1] - near[1], 4))
            row['phi_err'] = round(wrap_axis(res['phi'] - tphi), 1)
            row['phi_plane_err'] = round(wrap_axis(res['phi_plane'] - tphi), 1)
            row['length_cm'] = round(100.0 * res['length'], 1)
            row['area_px'] = round(res['area'])
            row['elev_deg'] = round(sc.cams[name].elevation(front + d_cm / 100.0), 1)
        rows.append(row)
        if frames_dir:
            vis_img = frame.copy()
            if target is not None:
                vis_img = vis.images().get('near')
                if vis_img is None:
                    vis_img = frame.copy()
                cv2.circle(vis_img, (int(res['centroid_px'][0]), int(res['centroid_px'][1])), 9, (0, 255, 0), 2)
                C, R = sc.cam_pose(name)
                px = project(C, R, sc.cams[name], (front + d_cm / 100.0, y_cm / 100.0, TUBE_R))
                if px is not None:
                    cv2.drawMarker(vis_img, (int(px[0] - 0.5), int(px[1] - 0.5)), (255, 255, 255), cv2.MARKER_TILTED_CROSS, 22, 2)
            save_jpg(os.path.join(frames_dir, '%s_%03d_%+03d_%03d.jpg' % (tag, round(d_cm * 10), round(y_cm * 10), yaw)),
                     cv2.resize(vis_img, (640, 480), interpolation=cv2.INTER_AREA))
    return rows


# ----------------------------------------------------------------------------- аналитика
def sweep_cam1(front):
    rows = []
    for mount, pos in (('верхнее', UPPER), ('нижнее', LOWER)):
        for tilt in range(40, 91, 5):
            cam = Cam('c1', pos, tilt, 48.8)
            near, far = cam.floor_range()
            rows.append(dict(mount=mount, tilt=tilt, near_cm=round((near - front) * 100, 1),
                             far_cm=round((far - front) * 100, 1), half_far_cm=round(cam.half_width(far) * 100, 1),
                             elev_at_8=round(cam.elevation(front + ZONE), 1)))
    return rows


def sensitivity_cam1(front, tilt=70.0):
    rows = []
    for kind, fovy, size in KINDS:
        for mount, pos in (('верхнее', UPPER), ('нижнее', LOWER)):
            cam = Cam('c1', pos, tilt, fovy, size)
            near, far = cam.floor_range()
            rows.append(dict(kind=kind, mount=mount, fovy=fovy, near_cm=round((near - front) * 100, 1),
                             far_cm=round((far - front) * 100, 1)))
    return rows


def sweep_cam2(front, near_cm=7.5):
    """Варианты второй камеры: наклон подбирается так, чтобы ближний край был на near_cm от края робота."""
    rows = []
    for mount, pos in (('нижний ряд', LOWER), ('верхний ряд', UPPER)):
        for kind, fovy, size in KINDS:
            lo = math.degrees(math.atan2(pos[2], front + near_cm / 100.0 - pos[0]))
            cam = Cam('c2', pos, lo - fovy / 2.0, fovy, size)
            near, far = cam.floor_range()
            row = dict(mount=mount, kind=kind, fovy=fovy, tilt=round(cam.tilt, 1), near_cm=round((near - front) * 100, 1),
                       far_cm=None if math.isinf(far) else round((far - front) * 100, 1))
            for d in (30, 60):
                x = front + d / 100.0
                _, along = cam.scale(x)
                row['mm_px_%d' % d] = round(along, 2)
                row['pitch05_cm_%d' % d] = round((x - pos[0]) ** 2 * math.radians(0.5) / pos[2] * 100, 1)
                row['tube_px_%d' % d] = round(2 * TUBE_R * cam.f / math.hypot(x - pos[0], pos[2]))
                row['elev_%d' % d] = round(cam.elevation(x), 1)
            # дальность, на которой трубка видна высотой не менее 20 пикселей
            s = 2 * TUBE_R * cam.f / 20.0
            row['far20_cm'] = round((math.sqrt(max(s * s - pos[2] ** 2, 0.0)) + pos[0] - front) * 100, 0)
            rows.append(row)
    return rows


# ----------------------------------------------------------------------------- рисунки
def _plt():
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    return plt


def figure_sweeps(res, path):
    plt = _plt()
    fig, ax = plt.subplots(1, 2, figsize=(13.5, 5.4))
    a = ax[0]
    for mount, style in (('верхнее', '-'), ('нижнее', '--')):
        rows = [r for r in res['cam1_sweep'] if r['mount'] == mount]
        a.plot([r['tilt'] for r in rows], [r['far_cm'] for r in rows], style, color='tab:blue', label='дальний край, ' + mount)
        a.plot([r['tilt'] for r in rows], [r['near_cm'] for r in rows], style, color='tab:orange', label='ближний край, ' + mount)
    a.axhspan(0, 8, color='tab:green', alpha=0.15)
    a.axhline(10, color='tab:red', lw=1)
    a.text(41, 8.4, 'целевая зона 0–8 см', color='tab:green', fontsize=9)
    a.text(41, 10.4, 'предел вылета руки, 10 см', color='tab:red', fontsize=9)
    a.set_xlim(40, 90)
    a.set_ylim(-3, 45)
    a.set_xlabel('наклон камеры вниз, °')
    a.set_ylabel('расстояние от переднего края робота, см')
    a.set_title('Ближняя камера, Pi Camera v2 (поле 48,8°)')
    a.grid(alpha=0.3)
    a.legend(fontsize=8, loc='upper right')
    b = ax[1]
    for kind, fovy, _ in KINDS[:5]:
        cam = Cam('c1', UPPER, 70, fovy)
        tilts = list(range(40, 91, 5))
        far = [(cam.pos[0] + cam.pos[2] / math.tan(math.radians(t - fovy / 2.0)) - res['front_edge_x']) * 100 for t in tilts]
        b.plot(tilts, far, label='%s (%.1f°)' % (kind.replace('Pi Camera ', 'Pi ').replace(', 4:3', ''), fovy))
    b.axhline(8, color='tab:green', lw=1)
    b.axhline(10, color='tab:red', lw=1)
    b.set_xlim(40, 90)
    b.set_ylim(0, 45)
    b.set_xlabel('наклон камеры вниз, °')
    b.set_ylabel('дальний край полосы, см от переднего края')
    b.set_title('Дальний край при разном поле зрения (верхнее крепление)')
    b.grid(alpha=0.3)
    b.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


def figure_cam2(res, path):
    plt = _plt()
    rows = [r for r in res['cam2_variants'] if r['mount'] == 'нижний ряд'] + [r for r in res['cam2_variants'] if r['mount'] == 'верхний ряд']
    short = {'Pi Camera v2, 4:3': 'Pi v2', 'Pi по калибровке комплекса, 4:3': 'Pi (калибр.)', 'Pi Camera v1, 4:3': 'Pi v1',
             'Pi Camera v3, 4:3': 'Pi v3', 'Pi Camera v3 wide, 4:3': 'Pi v3 wide',
             'веб-камера 4:3, 56° по горизонтали': 'веб 4:3', 'веб-камера 16:9, 56° по горизонтали': 'веб 16:9'}
    labels = ['%s, %s' % (short[r['kind']], r['mount']) for r in rows]
    far = [min(r['far_cm'] or 300, 300) for r in rows]
    far20 = [r['far20_cm'] for r in rows]
    x = np.arange(len(rows))
    fig, a = plt.subplots(figsize=(13.5, 5.2))
    a.bar(x - 0.2, far, 0.4, label='геометрический предел (луч уходит к горизонту)', color='tab:blue', alpha=0.75)
    a.bar(x + 0.2, far20, 0.4, label='трубка высотой 20 пикс. и больше', color='tab:orange', alpha=0.85)
    for i, r in enumerate(rows):
        a.text(i - 0.2, min(far[i], 300) + 4, '%.0f°' % r['tilt'], ha='center', fontsize=8)
    a.axhline(76, color='tab:red', lw=1)
    a.text(len(rows) - 0.5, 80, '0,9 м от центра робота — с этой дистанции программа 13_3 начинает подъезд', color='tab:red', fontsize=8, ha='right')
    a.set_xticks(x)
    a.set_xticklabels(labels, fontsize=8, rotation=18, ha='right')
    a.set_ylabel('дальний край, см от переднего края')
    a.set_ylim(0, 320)
    a.set_title('Вторая камера: ближний край у всех вариантов 7,5 см от края робота; числа над столбцами — нужный наклон')
    a.grid(alpha=0.3, axis='y')
    a.legend(fontsize=8, loc='upper right')
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


def figure_side(res, path):
    plt = _plt()
    geo = load_geometry()
    front = res['front_edge_x']
    fig, a = plt.subplots(figsize=(13.5, 5.6))
    X = lambda x: (x - front) * 100.0
    a.axhline(0, color='k', lw=1)
    for name, z in (('tier1', 0.072), ('tier2', 0.134)):
        a.add_patch(plt.Rectangle((X(-0.14), (z - 0.001) * 100), 28, 0.2, color='tab:gray'))
    for wx in (-0.105, 0.105):
        a.add_patch(plt.Circle((X(wx), 3.3), 3.3, color='0.75'))
    j = angles_to_joints(geo, TRAVEL)
    fk = arm_fk(geo, 0.0, j['q1'], j['q2'])
    pts = [fk['base'], fk['shoulder'], fk['elbow'], fk['wrist'], fk['tip']]
    a.plot([X(p[0]) for p in pts], [p[2] * 100 for p in pts], '-o', color='tab:orange', lw=3, ms=4, label='рука в дорожной позе')
    colors = {'cam1': 'tab:green', 'cam2': 'tab:blue'}
    for name, cam in res['layout_a'].items():
        near, far = cam.floor_range()
        far = min(far, front + 1.0)
        a.plot([X(cam.pos[0]), X(near)], [cam.pos[2] * 100, 0], color=colors[name], lw=1)
        a.plot([X(cam.pos[0]), X(far)], [cam.pos[2] * 100, 0], color=colors[name], lw=1)
        a.plot([X(cam.pos[0])], [cam.pos[2] * 100], 's', color=colors[name], ms=9)
        a.plot([X(near), X(far)], [-0.9, -0.9], color=colors[name], lw=6, solid_capstyle='butt')
        a.text(X(near) + (0 if name == 'cam1' else 7), -2.5 if name == 'cam1' else -4.3,
               '%s: %.1f…%s см' % (name, (near - front) * 100, ('%.0f' % ((far - front) * 100)) if far < front + 0.99 else '>100'),
               color=colors[name], fontsize=9)
    a.axvline(8, color='tab:green', ls='--', lw=1)
    a.axvline(10, color='tab:red', ls='--', lw=1)
    a.text(7.8, 29.5, '8 см', color='tab:green', fontsize=9, ha='right')
    a.text(10.4, 29.5, '10 см — предел руки', color='tab:red', fontsize=9)
    a.set_xlim(-16, 80)
    a.set_ylim(-5, 32)
    a.set_aspect('equal')
    a.set_xlabel('расстояние от переднего края робота, см')
    a.set_ylabel('высота, см')
    a.set_title('Вид сбоку: камера 1 (верхнее крепление, 70° вниз) и камера 2 (нижний ряд, 28° вниз)')
    a.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


def figure_coverage(res, path):
    plt = _plt()
    from matplotlib.colors import ListedColormap
    cmap = ListedColormap(['0.92', 'tab:green', 'tab:red'])
    items = list(res['coverage'].items())
    cols = 2 if len(items) <= 4 else 3
    fig, axes = plt.subplots(-(-len(items) // cols), cols, figsize=(7 * cols, 4.9 * -(-len(items) // cols)), squeeze=False)
    for a, (title, c) in zip(axes.ravel(), items):
        xs, ys, mask = c['xs'], c['ys'], np.array(c['mask'])
        a.imshow(mask.T, origin='lower', extent=[(xs[0] - res['front_edge_x']) * 100, (xs[-1] - res['front_edge_x']) * 100,
                                                 ys[0] * 100, ys[-1] * 100], cmap=cmap, vmin=0, vmax=2, aspect='equal')
        a.axvline(0, color='k', lw=1)
        a.axvline(8, color='tab:green', ls='--', lw=1)
        a.axvline(10, color='tab:red', ls='--', lw=1)
        a.add_patch(plt.Rectangle((-14, -4.5), 14, 9, fill=False, color='k', lw=1))
        a.set_title(title, fontsize=10)
        a.set_xlabel('см от переднего края')
        a.set_ylabel('см влево')
        a.grid(alpha=0.25)
    for a in axes.ravel()[len(items):]:
        a.axis('off')
    fig.suptitle('Видимость пола в сцене MuJoCo: зелёное — видно, красное — закрыто деталью, серое — вне кадра', fontsize=11)
    fig.tight_layout()
    fig.savefig(path, dpi=100)
    plt.close(fig)


def figure_mosaic(rows, path, title, key='d_cm'):
    plt = _plt()
    yaws = sorted({r['yaw'] for r in rows})
    ds = sorted({r[key] for r in rows})
    fig, axes = plt.subplots(len(yaws), len(ds), figsize=(2.9 * len(ds), 2.35 * len(yaws)), squeeze=False)
    for i, yaw in enumerate(yaws):
        for j, d in enumerate(ds):
            a = axes[i][j]
            a.set_xticks([])
            a.set_yticks([])
            hit = [r for r in rows if r['yaw'] == yaw and r[key] == d]
            if hit and hit[0].get('image') is not None:
                a.imshow(cv2.cvtColor(hit[0]['image'], cv2.COLOR_BGR2RGB))
            if hit:
                r = hit[0]
                if r['found']:
                    txt = 'Δz %+.1f см' % (r['contact'][1] * 100)
                else:
                    txt = 'не найдена'
                a.set_title('%d см, ось %d°: %s' % (d, yaw, txt), fontsize=8)
    fig.suptitle(title + '. Жёлтый крест — контактная точка детектора, зелёный круг — центр пятна, белый крест — истинный центр трубки', fontsize=10)
    fig.tight_layout()
    fig.savefig(path, dpi=100)
    plt.close(fig)


def figure_errors(res, path):
    plt = _plt()
    names = (('contact', 'tab:red', 'нижняя кромка (штатная)'), ('centroid_floor', 'tab:orange', 'центр пятна → пол'),
             ('centroid_plane', 'tab:green', 'центр пятна → плоскость z = r'))
    fig, axes = plt.subplots(2, 2, figsize=(13.5, 9), sharex='col')
    for i, (key, ttl) in enumerate((('cam1_tests', 'Камера 1: верхнее крепление, 70°'), ('cam2_tests', 'Камера 2: нижний ряд, 28°'))):
        for j, light in enumerate(('верхний свет', 'рассеянный свет')):
            a = axes[i][j]
            rows = [r for r in res[key][light] if r['found'] and r['y_cm'] == 0 and r['yaw'] == 90]
            for est, color, label in names:
                a.plot([r['d_cm'] for r in rows], [r[est][1] * 100 for r in rows], '-o', color=color, ms=4, label=label)
            a.axhline(0, color='k', lw=0.8)
            a.set_title('%s, %s' % (ttl, light), fontsize=10)
            a.set_ylabel('ошибка по дальности, см')
            a.grid(alpha=0.3)
            if i == 1:
                a.set_xlabel('расстояние от переднего края до центра трубки, см')
            if i == 0 and j == 0:
                a.legend(fontsize=8)
    fig.suptitle('Трубка поперёк робота: ошибка оценок по дальности («+» — дальше истинного центра)', fontsize=11)
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


# ----------------------------------------------------------------------------- отчёт
def table(head, rows):
    out = ['| ' + ' | '.join(head) + ' |', '|' + '---|' * len(head)]
    out += ['| ' + ' | '.join(str(c) for c in r) + ' |' for r in rows]
    return '\n'.join(out)


def report(res):
    L = ['# Размещение камер: исследование в симуляции', '',
         'Сцена — цифровой двойник (MuJoCo), трубка Ø 2 см × 5 см, рука в дорожной позе комплекса 13_3. '
         'Расстояния отсчитываются от переднего края робота; ось руки на 0,9 см позади края.', '',
         '## Итог', '',
         '* **Камера 1** — верхнее крепление (объектив в 1,1 см перед краем, высота 12 см), наклон **70° вниз**: '
         'пол виден от %s до %s см от переднего края, зона 0–8 см видна на %.0f %%.' % (
             res['cov_cam1']['strip'][0], res['cov_cam1']['strip'][1], 100 * res['cov_cam1']['zone']),
         '* **Камера 2** — такая же камера 4:3 (вертикальное поле 49–53°) в нижнем ряду (высота 8,5 см, объектив '
         'на линии переднего края — не выступать вперёд, иначе он закрывает верхней камере полосу у края), наклон '
         '**28° вниз**: пол виден от %s см до горизонта (геометрически до %.0f см).' % (
             res['cov_cam2']['strip'][0], (res['layout_a']['cam2'].floor_range()[1] - res['front_edge_x']) * 100),
         '* Перекрытие камер: от %s до %s см. Дальняя камера в текущем виде (0°, поле 40°) начинает видеть только с %s см — '
         'между камерами слепая зона.' % (res['cov_cam2']['strip'][0], res['cov_cam1']['strip'][1], res['cov_base']['strip'][0]),
         '* Для крутого обзора камеры 1 штатная «нижняя кромка» занижает дальность трубки, лежащей поперёк, на 0,3–1,0 см; '
         'центр пятна, пересечённый с плоскостью на высоте радиуса трубки, даёт ошибку меньше 0,2 см (раздел 4).', '',
         '## 1. Ближняя камера: наклон и видимая полоса пола', '',
         'Таблица для Pi Camera v2 (вертикальное поле 48,8°, кадр 1280×960). «Ближний» и «дальний» — края полосы '
         'по центральной вертикали кадра.', '',
         table(['Крепление', 'Наклон', 'Ближний, см', 'Дальний, см', 'Полуширина у дальнего края, см', 'Угол места на 8 см, °'],
               [[r['mount'], r['tilt'], r['near_cm'], r['far_cm'], r['half_far_cm'], r['elev_at_8']] for r in res['cam1_sweep']]),
         '', '![Наклон и полоса](fig_sweeps.png)', '',
         'Чувствительность к полю зрения при наклоне 70°:', '',
         table(['Камера', 'Крепление', 'Поле, °', 'Ближний, см', 'Дальний, см'],
               [[r['kind'], r['mount'], r['fovy'], r['near_cm'], r['far_cm']] for r in res['sensitivity_cam1']]),
         '', '## 2. Вторая камера: что это может быть', '',
         'Наклон подобран так, чтобы ближний край полосы был в 7,5 см от края робота — там, где заканчивает первая. '
         '«20 пикс.» — дальность, на которой трубка видна высотой не менее 20 пикселей. '
         '«Наклон 0,5°» — ошибка дальности при такой ошибке установки.', '',
         table(['Крепление', 'Камера', 'Поле, °', 'Наклон, °', 'Дальний, см', '20 пикс., см', 'мм/пикс на 30 см', 'мм/пикс на 60 см', 'Наклон 0,5° → 30 см', 'Наклон 0,5° → 60 см'],
               [[r['mount'], r['kind'], r['fovy'], r['tilt'], r['far_cm'] if r['far_cm'] else 'горизонт', r['far20_cm'], r['mm_px_30'], r['mm_px_60'],
                 r['pitch05_cm_30'], r['pitch05_cm_60']] for r in res['cam2_variants']]),
         '', '![Вторая камера](fig_cam2.png)', '',
         '## 3. Видимость в сцене с учётом перекрытий', '',
         table(['Камера', 'Видимая полоса по центру, см', 'Доля зоны 0–8 см × ±6 см', 'Чем перекрыто (число точек)'],
               [[k, '%s…%s' % (v['strip'][0], v['strip'][1]) if v['strip'][0] is not None else '—', ('%.0f %%' % (100 * v['zone'])) if v['zone'] is not None else '—',
                 ', '.join('%s: %d' % kv for kv in sorted(v['who'].items(), key=lambda kv: -kv[1])) or '—']
                for k, v in res['coverage'].items()]),
         '', '![Видимость](fig_coverage.png)', '', '![Вид сбоку](fig_side.png)', '']
    if 'cam1_tests' in res:
        L += ['## 4. Что видит детектор 13_3', '',
              'Ошибки оценок положения трубки по дальности (см, «+» — дальше истинного центра): «кромка» — штатная '
              'контактная точка (нижняя кромка пятна), «центр» — центр пятна через гомографию пола, «плоскость» — '
              'центр пятна, пересечённый с плоскостью на высоте радиуса трубки. «Нет» — трубка не принята детектором: '
              'обрезана краем кадра или вне области калибровки.', '',
              'Освещение в сцене — один источник сверху. При «верхнем свете» теневые стороны трубки тёмные, и порог '
              'яркости V ≥ 70 отсекает нижнюю часть пятна; при «рассеянном свете» пятно совпадает с силуэтом.', '']
        for light in ('верхний свет', 'рассеянный свет'):
            for name, key in (('Камера 1 (70°)', 'cam1_tests'), ('Камера 2 (28°)', 'cam2_tests'), ('Камера 1 сейчас (45°)', 'base_tests')):
                L += ['### %s, %s' % (name, light), '',
                      table(['Центр, см', 'Бок, см', 'Ось, °', 'Найдена', 'Кромка', 'Центр', 'Плоскость', 'Ошибка оси, °'],
                            [[r['d_cm'], r['y_cm'], r['yaw'], 'да' if r['found'] else 'нет: ' + r['note'],
                              '%+.1f' % (r['contact'][1] * 100) if r['found'] else '—',
                              '%+.1f' % (r['centroid_floor'][1] * 100) if r['found'] else '—',
                              '%+.1f' % (r['centroid_plane'][1] * 100) if r['found'] else '—', r.get('phi_err', '—')]
                             for r in res[key][light]]), '']
        L += ['![Ошибки](fig_errors.png)', '', '![Кадры камеры 1](fig_frames_cam1.png)', '', '![Кадры камеры 2](fig_frames_cam2.png)', '',
              '## 5. Передача между камерами', '',
              'Трубка поперёк робота видна целиком обеими камерами, когда её центр в 9–11,5 см от переднего края. '
              'Трубка вдоль робота (5 см) целиком в кадре камеры 1, если её дальний конец не дальше 12 см (центр не дальше 9,5 см), '
              'а в кадре камеры 2 — если ближний конец не ближе 8 см (центр не ближе 10,5 см). В промежутке каждая камера видит '
              'только часть трубки, и детектор отклоняет такое пятно (reject_border_touch). Чтобы передача была бесшовной, '
              'либо разрешите обрезанные пятна и помечайте их флагом, либо разведите зоны: камера 1 под 65° (дальний край 15 см), '
              'камера 2 под 30° (ближний край 6,5 см).', '',
              'Рука в дорожной позе отбрасывает тень на пол в 7–16 см от края — как раз на зону захвата. В симуляции трубка '
              'в тени распознаётся, но при слабом общем свете её яркость может упасть ниже порога V ≥ 70.', '']
    return '\n'.join(L) + '\n'


def main():
    ap = argparse.ArgumentParser(description='Исследование размещения камер')
    ap.add_argument('--quick', action='store_true', help='только аналитика и карты видимости, без кадров и детектора')
    args = ap.parse_args()
    os.makedirs(OUT, exist_ok=True)
    os.makedirs(TMP, exist_ok=True)
    geo = load_geometry()
    front = geo['params']['front_edge_x']['v']
    res = dict(front_edge_x=front, arm_axis_x=geo['arm']['base']['pos'][0], tube=dict(r=TUBE_R, length=TUBE_L),
               cam1_sweep=sweep_cam1(front), sensitivity_cam1=sensitivity_cam1(front), cam2_variants=sweep_cam2(front))

    cam1 = Cam('cam1', UPPER, 70.0, 48.8)
    cam2 = Cam('cam2', LOWER, 28.0, 48.8)
    cam2_out = Cam('cam2', LOWER_OUT, 28.0, 48.8)     # выступающий объектив нижней камеры закрывает верхней ближнюю полосу
    base_near = Cam('base_near', UPPER, 45.0, 45.0)
    base_far = Cam('base_far', (0.149, 0.0, 0.0855), 0.0, 40.0)
    res['layout_a'] = dict(cam1=cam1, cam2=cam2)

    xs1 = front + np.arange(-0.02, 0.1601, 0.002)
    ys1 = np.arange(-0.10, 0.1001, 0.002)
    xs2 = front + np.arange(0.0, 0.8001, 0.005)
    ys2 = np.arange(-0.30, 0.3001, 0.005)
    res['coverage'] = {}
    mast = Cam('mast', (0.10, 0.0, 0.30), 55.0, 48.8)
    for title, cams, name, xs, ys, zone in (
            ('Камера 1: верхнее крепление, 70°', [cam1, cam2], 'cam1', xs1, ys1, True),
            ('Камера 2: нижний ряд, объектив на линии края, 28°', [cam1, cam2], 'cam2', xs2, ys2, False),
            ('Камера 1, если объектив нижней камеры выступает на 1 см', [cam1, cam2_out], 'cam1', xs1, ys1, True),
            ('Дальняя камера сейчас: нижний ряд, 0°, поле 40°', [base_near, base_far], 'base_far', xs2, ys2, False),
            ('Камера на стойке 30 см, наклон 55°', [mast, cam1, cam2], 'mast', xs2, ys2, False)):
        sc = Scene(cams)
        sc.tube(2.0, 1.0, 0.0)                       # трубка убрана из зоны замера
        sc.settle(50)
        mask, who = coverage(sc, name, xs, ys)
        res['coverage'][title] = dict(xs=[round(float(v), 4) for v in xs], ys=[round(float(v), 4) for v in ys],
                                      mask=mask.tolist(), who=who, strip=strip_range(mask, xs, ys, front),
                                      zone=zone_fraction(mask, xs, ys, front) if zone else None)
        sc.close()
    res['cov_cam1'] = res['coverage']['Камера 1: верхнее крепление, 70°']
    res['cov_cam2'] = res['coverage']['Камера 2: нижний ряд, объектив на линии края, 28°']
    res['cov_base'] = res['coverage']['Дальняя камера сейчас: нижний ряд, 0°, поле 40°']
    figure_sweeps(res, os.path.join(OUT, 'fig_sweeps.png'))
    figure_cam2(res, os.path.join(OUT, 'fig_cam2.png'))
    figure_side(res, os.path.join(OUT, 'fig_side.png'))
    figure_coverage(res, os.path.join(OUT, 'fig_coverage.png'))

    if not args.quick:
        frames = os.path.join(TMP, 'frames')
        os.makedirs(frames, exist_ok=True)
        lights = (('верхний свет', 0.1), ('рассеянный свет', DIFFUSE))
        sc = Scene([cam1, cam2])
        calibrate(sc, cam1, [0.9, 6.5, 12.2], 'cam1', front)
        calibrate(sc, cam2, [8.0, 20.0, 40.0, 70.0, 92.0], 'cam2', front)
        vis1, vis2 = make_vision('cam1'), make_vision('cam2')
        spots1 = [(d, 0, yaw) for yaw in (0, 45, 90) for d in (2, 4, 6, 8, 10, 12)] + [(d, y, yaw) for d in (4, 8) for y in (-3, 3) for yaw in (0, 90)]
        spots2 = [(d, 0, yaw) for yaw in (90, 0) for d in (8, 12, 20, 30, 45, 60, 80, 100)] + [(d, y, 90) for d in (20, 45) for y in (-8, 8)]
        res['cam1_tests'], res['cam2_tests'] = {}, {}
        for light, ambient in lights:
            set_light(sc, ambient)
            res['cam1_tests'][light] = run_tests(sc, vis1, 'cam1', spots1, front, frames if ambient > 0.1 else None, 'cam1')
            res['cam2_tests'][light] = run_tests(sc, vis2, 'cam2', spots2, front, frames if ambient > 0.1 else None, 'cam2')
        sc.close()
        sc = Scene([base_near, base_far])
        calibrate(sc, base_near, [8.0, 17.0, 28.0], 'base_near', front)
        visb = make_vision('base_near')
        res['base_tests'] = {}
        for light, ambient in lights:
            set_light(sc, ambient)
            res['base_tests'][light] = run_tests(sc, visb, 'base_near', [(d, 0, yaw) for yaw in (90, 0) for d in (8, 12, 20, 28)], front, None, 'base')
        sc.close()
        for key, tag, title in (('cam1_tests', 'cam1', 'Камера 1: верхнее крепление, наклон 70°'),
                                ('cam2_tests', 'cam2', 'Камера 2: нижний ряд, наклон 28°')):
            rows = res[key]['рассеянный свет']
            for r in rows:
                if r['y_cm'] != 0:
                    continue
                img = load_jpg(os.path.join(frames, '%s_%03d_%+03d_%03d.jpg' % (tag, round(r['d_cm'] * 10), round(r['y_cm'] * 10), r['yaw'])))
                if img is not None:
                    r['image'] = img
            figure_mosaic(rows, os.path.join(OUT, 'fig_frames_%s.png' % tag), title)
            for r in rows:
                r.pop('image', None)
        figure_errors(res, os.path.join(OUT, 'fig_errors.png'))

    with open(os.path.join(OUT, 'results.json'), 'w', encoding='utf-8') as fh:
        json.dump(res, fh, ensure_ascii=False, indent=1, default=lambda o: o.__dict__ if hasattr(o, '__dict__') else str(o))
    with open(os.path.join(OUT, 'report.md'), 'w', encoding='utf-8') as fh:
        fh.write(report(res))
    for title, c in res['coverage'].items():
        print('%-55s полоса %s…%s см, зона 0–8 см: %s, перекрыто: %s' % (
            title, c['strip'][0], c['strip'][1], ('%.0f %%' % (100 * c['zone'])) if c['zone'] is not None else '—', c['who']))
    for key in ('cam1_tests', 'cam2_tests', 'base_tests'):
        for light, rows in res.get(key, {}).items():
            print('%s, %s: найдено %d из %d' % (key, light, sum(1 for r in rows if r['found']), len(rows)))
    print('отчёт:', os.path.join(OUT, 'report.md'))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
