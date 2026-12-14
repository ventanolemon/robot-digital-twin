# -*- coding: utf-8 -*-
"""Калибровка комплекса 13_3 для цифрового двойника (model/sim13) — две камеры.

Размещение камер — по исследованию tools/camera_study.py:
  * ближняя: верхнее крепление, объектив в 1,1 см перед передним краем, высота 12 см, наклон 70° вниз.
    Видит пол в 0,4–12,6 см от края — зону, где рука берёт трубку;
  * дальняя: нижний ряд, объектив на линии переднего края, высота 8,5 см, наклон 28° вниз.
    Видит пол от 7 см до горизонта.

Строится:
  * метки на полу в зоне видимости каждой камеры и гомография по их проекции (поза камеры берётся из сцены);
  * привязка оси руки и камеры к центру робота (frames.json) для каждой камеры;
  * калибровка обратной связи руки «угол → вольты» по модели потенциометров двойника;
  * обученная точка захвата: углы руки из обратной кинематики в пределах комплекса,
    точка — по наблюдению ближней камеры.

Реальные калибровки комплекса не изменяются. Запуск: .venv\Scripts\python.exe tools\build_sim13.py
"""
import json
import math
import os
import shutil
import sys

import numpy as np
import yaml

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
OUT = os.path.join(ROOT, 'model', 'sim13')
FAR = os.path.join(OUT, 'far')
DET = os.path.join(ROOT, 'sources', 'robot_ver_13_3', 'color_floor_robot_v2')
CALIB = os.path.join(ROOT, 'sources', 'robot_ver_13_3', 'robot', 'main', 'calib', 'data')
W, H = 1280, 960
FAR_SIZE = (640, 480)                # дальняя камера — вдвое меньше кадр: её удел — подъезд
FOVY = 48.8                        # Pi Camera v2, полное поле 4:3 (как в frames_ver_13)
NEAR = dict(name='cam_near', pos=(0.15078, 0.0, 0.12017), pitch_deg=-70.0, fovy_deg=FOVY)
FAR_CAM = dict(name='cam_far', pos=(0.140, 0.0, 0.0855), pitch_deg=-28.0, fovy_deg=FOVY)
# Корпуса камер: плата ближней — по её оптической оси; корпус дальней не выступает за передний край.
PARTS = {'cam_near_body': (0.1487, 0.0, 0.1258), 'cam_far_body': (0.125, 0.0, 0.0855)}
ROWS_NEAR = (0.9, 6.5, 12.2)       # ряды меток, см от переднего края
ROWS_FAR = (8.0, 20.0, 40.0, 70.0, 92.0)
STOP, LENGTH, RADIUS = 0.03, 0.05, 0.01   # ближний конец трубки в 3 см от края, дальний — в 8 см
# Кольцо из двух силиконовых трубочек POP IT (Ø 2 см, длина до 14 см): осевая линия — окружность радиуса RING_R.
RING_R = 0.0375                         # внешний Ø кольца 9,5 см — по фото реального кольца
RING_MASS = 0.020                       # кг; допущение: две трубочки по 10 г
RING_SOFT = (0.03, 0.85, 0.95, 0.002)   # податливость силикона: solref τ, solimp d0, dwidth, width
GRIP_FORCE = 3.0                        # сжатие, при котором обучается команда закрытия, Н
GRIP_KP = 4000.0                        # жёсткость серво захвата в профиле симуляции, Н/м (в двойнике 1500)


def ring_target(x_obj, side=1.0):
    """Кольцо: точка захвата (ось трубки) в (x_obj, 0), касательная вдоль робота, центр сбоку на RING_R."""
    return {'kind': 'ring', 'pos': (x_obj, side * RING_R), 'ring_radius': RING_R, 'tube_radius': RADIUS,
            'segments': 20, 'mass': RING_MASS, 'soft': RING_SOFT}
TRAVEL = [115.0, 90.0, 90.0, 120.0]       # дорожная поза комплекса, захват открыт
VDD = 5.1                          # напряжение питания потенциометров в двойнике, В
AMBIENT = 0.45                     # рассеянный свет: в тени руки трубка не темнеет ниже порога детектора
LIMITS = (13, 167)                 # пределы углов руки в комплексе 13_3 (CH4, CH8)


def pose(br, name):
    """Положение и ориентация камеры в сцене (после того как робот встал)."""
    import mujoco
    cid = mujoco.mj_name2id(br.m, mujoco.mjtObj.mjOBJ_CAMERA, name)
    return br.d.cam_xpos[cid].copy(), br.d.cam_xmat[cid].reshape(3, 3).copy()


def project(C, R, f, p, size):
    """Точка мира → пиксель камеры MuJoCo (непрерывные координаты) или None."""
    v = R.T @ (np.asarray(p, dtype=float) - C)
    if v[2] > -1e-9:
        return None
    return size[0] / 2.0 + f * v[0] / -v[2], size[1] / 2.0 - f * v[1] / -v[2]


def build_camera(br, cam, rows_cm, folder, tag, front, size):
    """Гомография «кадр → пол» по меткам в зоне видимости; файлы калибровки детектора."""
    import cv2
    os.makedirs(folder, exist_ok=True)
    geo = br.geo
    ax, ay = geo['arm']['base']['pos'][0], geo['arm']['base']['pos'][1]
    w, h = size
    f = (h / 2.0) / math.tan(math.radians(cam['fovy_deg'] / 2.0))
    C, R = pose(br, cam['name'])
    t = math.radians(-cam['pitch_deg'])
    floor, image = [], []
    for d in rows_cm:
        x = front + d / 100.0
        depth = math.cos(t) * (x - cam['pos'][0]) + math.sin(t) * cam['pos'][2]
        half = (w / 2.0 - 12) / f * depth * 100.0
        for s in (-0.85, -0.3, 0.3, 0.85):
            y = cam['pos'][1] - s * half / 100.0
            px = project(C, R, f, (x, y, 0.0), size)
            if px is None or not (8 <= px[0] <= w - 8 and 8 <= px[1] <= h - 8):
                raise RuntimeError('метка (%.1f, %.1f) см вне кадра камеры %s: %s' % (s * half, d, cam['name'], px))
            floor.append([round((ay - y) * 100.0, 2), round((x - ax) * 100.0, 2)])
            # Пиксель с индексом i покрывает [i, i+1), его центр — i + 0,5: гомография строится для индексов.
            image.append([round(px[0] - 0.5, 2), round(px[1] - 0.5, 2)])
    src = np.array(image, dtype=np.float64).reshape(-1, 1, 2)
    dst = np.array(floor, dtype=np.float64).reshape(-1, 1, 2)
    hm, _ = cv2.findHomography(src, dst, 0)
    back = cv2.perspectiveTransform(src, hm).reshape(-1, 2)
    err = np.linalg.norm(back - dst.reshape(-1, 2), axis=1)
    rms, emax = float(np.sqrt((err ** 2).mean())), float(err.max())
    with open(os.path.join(folder, 'camera_intrinsics_%s.json' % tag), 'w', encoding='utf-8') as fh:
        json.dump({'image_width': w, 'image_height': h,
                   'camera_matrix': [[f, 0.0, w / 2.0], [0.0, f, h / 2.0], [0.0, 0.0, 1.0]],
                   'dist_coeffs': [0.0] * 5, 'rms_reprojection_error_px': 0.0,
                   'note': 'камера MuJoCo: идеальный объектив, главная точка в центре кадра'}, fh, ensure_ascii=False, indent=2)
    with open(os.path.join(folder, 'floor_calibration_%s.json' % tag), 'w', encoding='utf-8') as fh:
        json.dump({'image_width': w, 'image_height': h, 'homography_image_to_floor': hm.tolist(),
                   'undistorted': False, 'reprojection_rms_cm': round(rms, 4),
                   'max_reprojection_error_cm': round(emax, 4), 'inliers': len(floor),
                   'points_count': len(floor), 'image_points_px': image, 'floor_points_cm': floor,
                   'note': 'метки в зоне видимости камеры; координаты — от оси руки, см'}, fh, ensure_ascii=False, indent=2)
    with open(os.path.join(DET, 'detector_config_raspberry_pi.yaml'), encoding='utf-8') as fh:
        cfg = yaml.safe_load(fh)
    cfg['camera'].update(backend='opencv', rotate_180=False, width=w, height=h)
    cfg['calibration'] = {'intrinsics_file': os.path.join(folder, 'camera_intrinsics_%s.json' % tag),
                          'floor_file': os.path.join(folder, 'floor_calibration_%s.json' % tag)}
    cfg['mount'] = {'height_cm': round(cam['pos'][2] * 100, 3), 'pitch_deg': -cam['pitch_deg']}
    cfg['floor_calibration'] = {'points_cm': floor}
    # Две камеры передают трубку друг другу: пятно, обрезанное краем кадра, не отклоняется.
    cfg['detection']['reject_border_touch'] = False
    # Короткое окно сглаживания: при доводке «шаг — стоп — посмотрел» координаты не должны отставать.
    cfg['stabilization'].update(median_window=3, ema_alpha=0.8)
    with open(os.path.join(folder, 'detector_config_%s.yaml' % tag), 'w', encoding='utf-8') as fh:
        yaml.safe_dump(cfg, fh, allow_unicode=True, sort_keys=False)
    frames = {
        'cam_x_m': round(-float(C[1]), 5), 'cam_z_m': round(float(C[0]), 5),
        'arm_right_of_cam_cm': round((ay - float(C[1])) * 100, 3),
        'arm_ahead_of_cam_cm': round((ax - float(C[0])) * 100, 3), 'arm_yaw_deg': 0.0, 'calibrated': True,
    }
    with open(os.path.join(folder, 'frames.json'), 'w', encoding='utf-8') as fh:
        json.dump(frames, fh, ensure_ascii=False, indent=2)
    return rms, emax, frames, len(floor)


def build_feedback():
    """Калибровка «угол → вольты» по модели потенциометров двойника: volts = VDD · угол / 180."""
    pts = lambda angles: [[a, round(VDD * a / 180.0, 4)] for a in angles]
    data = {'CH4': pts((13, 60, 120, 167)), 'CH8': pts((13, 60, 120, 167)), 'CH6': pts((26, 60, 100, 124))}
    with open(os.path.join(OUT, 'arm_feedback.json'), 'w', encoding='utf-8') as fh:
        json.dump(data, fh, ensure_ascii=False, indent=2)


def build_profile():
    """Копия настроек комплекса: сонары в двойнике не установлены и не требуются."""
    with open(os.path.join(CALIB, 'auto.json'), encoding='utf-8') as fh:
        auto = json.load(fh)
    auto['require_sonars'] = False
    with open(os.path.join(OUT, 'auto.json'), 'w', encoding='utf-8') as fh:
        json.dump(auto, fh, ensure_ascii=False, indent=2)
    shutil.copyfile(os.path.join(CALIB, 'battery.json'), os.path.join(OUT, 'battery.json'))


def choose_pose(br, geo, x_obj, top=8):
    """Поза руки для захвата кольца. Кончик — в 5 мм за центром трубки по оси захвата (невязка не больше 1 см);
    рука должна доходить до позы при любом из шести положений кольца вокруг точки захвата (трубка на 1 см
    ближе или дальше, центр кольца с любой стороны). → (невязка, θ2, θ3, точка кончика)."""
    import mujoco
    from twin.geometry import arm_fk, joints_to_angles
    zero = geo['arm']['link1']['zero_deg']
    cands = []
    for t2 in range(LIMITS[0], LIMITS[1] + 1):
        for t3 in range(LIMITS[0], LIMITS[1] + 1):
            fk = arm_fk(geo, 0.0, math.radians(t2 - zero), math.radians(180.0 - t3))
            w, tip = fk['wrist'], fk['tip']
            n = math.hypot(tip[0] - w[0], tip[2] - w[2])
            target = (x_obj + 0.005 * (tip[0] - w[0]) / n, 0.0, RADIUS + 0.005 * (tip[2] - w[2]) / n)
            axis = math.degrees(math.atan2(tip[0] - w[0], -(tip[2] - w[2])))   # наклон оси захвата от вертикали
            cands.append((math.dist(tip, target), t2, t3, target, round(axis / 10.0)))
    cands.sort()
    # Из каждой группы по наклону оси захвата — лучшая поза: кольцо задевают позы с наклонённым захватом,
    # а позы с вертикальным захватом стоят в списке дальше.
    seen, diverse = set(), []
    for c in cands:
        if c[4] not in seen:
            seen.add(c[4])
            diverse.append(c[:4])
    jid = mujoco.mj_name2id(br.m, mujoco.mjtObj.mjOBJ_JOINT, 'target_0')
    adr, vadr = int(br.m.jnt_qposadr[jid]), int(br.m.jnt_dofadr[jid])
    configs = [(x_obj + dz, side * RING_R) for dz in (-0.010, 0.0, 0.010) for side in (1.0, -1.0)]
    step = 60.0 * br.mj_dt                                   # рука идёт со скоростью ARM_SPEED, как в программе
    best, best_reached = None, -1
    for dist, t2, t3, target in [c for c in diverse[:top] if c[0] <= 0.010]:
        reached = 0
        for x, y in configs:
            br.d.qpos[adr:adr + 7] = [x, y, RADIUS + 0.0005, 1.0, 0.0, 0.0, 0.0]
            br.d.qvel[vadr:vadr + 6] = 0.0
            br.tw.uno.corr[:] = [0.0] * 4                     # подстройка Uno с нуля: как в начале заезда
            br.tw.pi.angles = list(TRAVEL)
            for _ in range(600):
                br.step()
            cur = list(TRAVEL)
            while abs(cur[1] - t2) > 1e-6 or abs(cur[2] - t3) > 1e-6:
                for j, goal in ((1, t2), (2, t3)):
                    cur[j] += max(-step, min(step, goal - cur[j]))
                br.tw.pi.angles = [round(v, 3) for v in cur]
                br.step()
            for _ in range(600):                              # 1,2 с: рука успокоилась, подстройка сработала
                br.step()
            ang = joints_to_angles(br.geo, *(br.d.qpos[br.qpos[n]] for n in ('base_yaw', 'lower_joint', 'middle_joint')),
                                   br.d.ten_length[br.tendon])
            reached += abs(ang[1] - t2) <= 3.0 and abs(ang[2] - t3) <= 3.0
        print('  поза (%d, %d): невязка %.4f м, рука доходит до позы в %d из %d положений кольца — %s' % (
            t2, t3, dist, reached, len(configs), 'подходит' if reached == len(configs) else 'нет'))
        if reached > best_reached:                             # лучшая из поз: рука доходит до позы чаще всего
            best, best_reached = (dist, t2, t3, target), reached
        if reached == len(configs):
            break
    print('  выбрана поза %s: рука доходит до неё в %d из %d положений кольца' % (best[1:3], best_reached, len(configs)))
    if best is None:
        raise RuntimeError('нет позы захвата с невязкой меньше 1 см')
    br.d.qpos[adr:adr + 7] = [x_obj, RING_R, RADIUS + 0.0005, 1.0, 0.0, 0.0, 0.0]
    br.d.qvel[vadr:vadr + 6] = 0.0
    br.tw.uno.corr[:] = [0.0] * 4
    br.tw.pi.angles = list(TRAVEL)
    for _ in range(600):
        br.step()
    return best


def teach_grip(br, t2, t3):
    """Закрытие захвата на трубке: команда идёт вниз, пока сжатие не достигнет GRIP_FORCE.
    → (команда, угол по датчику обратной связи, сила сжатия)."""
    br.tw.pi.angles = [115.0, t2, t3, 124.0]
    for _ in range(1500):                                 # рука встала, губки раскрыты вокруг трубки
        br.step()
    for angle in range(124, 39, -1):
        br.tw.pi.angles = [115.0, t2, t3, float(angle)]
        for _ in range(150):                              # 0,3 с: команда дошла до серво, губки успокоились
            br.step()
        if abs(float(br.d.actuator_force[br.act['servo_gripper']])) >= GRIP_FORCE:
            return angle, br.d.ten_length[br.tendon] / br.geo['arm']['gripper']['open_max'] * 180.0, GRIP_FORCE
    raise RuntimeError('захват не сжал трубку с силой %.1f Н' % GRIP_FORCE)


def teach(br, geo, x_obj):
    """Обучение точки захвата: трубка в точке захвата, рука в дорожной позе, наблюдение ближней камеры."""
    import twin.stack13 as s13
    from twin.geometry import arm_fk
    from vision_color_floor_ver_13 import create_vision
    vis = create_vision(OUT, config=os.path.join(OUT, 'detector_config_sim.yaml'))
    cam = vis.cam = s13.Camera()
    obs = None
    for _ in range(12):                                   # кадры подряд: работает стабилизатор детектора
        perc = cam.capture(br.m, br.d.qpos.copy(), vis)
        if perc.tubes:
            obs = perc.tubes[0]
    cam.close()
    if obs is None:
        raise RuntimeError('детектор не увидел трубку в точке захвата')
    cam.close()
    dist, t2, t3, target = choose_pose(br, geo, x_obj)
    grip_closed, measured, force = teach_grip(br, t2, t3)
    calib = {
        'spot': [round(obs.x, 4), round(obs.z, 4), round(obs.phi, 1)],
        'pose': [t2, t3], 'place_pose': None, 'grip_open': 124, 'grip_closed': grip_closed,
        # 124,5° — предел канала захвата. Команда закрытия — та, при которой сжатие достигает GRIP_FORCE:
        # датчик отстаёт от команды на силу/жёсткость (3 Н / 1,11 Н на градус ≈ 2,7°), это в допуске 4°.
    }
    with open(os.path.join(OUT, 'grasp_calib.json'), 'w', encoding='utf-8') as fh:
        json.dump(calib, fh, ensure_ascii=False, indent=2)
    return calib, dist, (t2, t3), target, (grip_closed, measured, force)


def main():
    import twin.stack13 as s13
    from twin.geometry import load_geometry
    os.makedirs(FAR, exist_ok=True)
    geo = load_geometry()
    front = geo['params']['front_edge_x']['v']
    x_obj = front + STOP + LENGTH / 2.0
    br = s13.build_bridge('ont', [ring_target(x_obj)], cameras=[NEAR, FAR_CAM], parts=PARTS, grip_kp=GRIP_KP)
    br.tw.pi.angles = list(TRAVEL)
    br.m.vis.headlight.ambient[:] = AMBIENT
    for _ in range(1500):                                 # 3 с: рука встала, трубка успокоилась
        br.step()
    for cam, rows, folder, tag, size in ((NEAR, ROWS_NEAR, OUT, 'sim', (W, H)), (FAR_CAM, ROWS_FAR, FAR, 'far_sim', FAR_SIZE)):
        rms, emax, frames, n = build_camera(br, cam, rows, folder, tag, front, size)
        print('%s: позиция %s, наклон %.0f°, поле %.1f°, кадр %d×%d; гомография по %d меткам: RMS %.4f см, максимум %.4f см' % (
            cam['name'], [round(v, 4) for v in cam['pos']], -cam['pitch_deg'], cam['fovy_deg'], size[0], size[1], n, rms, emax))
        print('  frames.json:', frames)
    build_feedback()
    build_profile()
    with open(os.path.join(OUT, 'cameras.json'), 'w', encoding='utf-8') as fh:
        json.dump({'cameras': [NEAR, FAR_CAM], 'parts': PARTS}, fh, ensure_ascii=False, indent=2)
    calib, dist, (t2, t3), target, (gc, measured, force) = teach(br, geo, x_obj)
    print('  команда закрытия %d°: сжатие %.1f Н, датчик %.1f° (отклонение %+.1f°)' % (gc, force, measured, measured - gc))
    print('точка захвата: кольцо с центром в %s, точка захвата в %.1f см от края, невязка IK %.4f м, углы руки %d° и %d° (пределы %s)' % (
        [round(v, 4) for v in br.body_pos('target_0')], (x_obj - front) * 100, dist, t2, t3, LIMITS))
    print('  кончик захвата:', [round(v, 4) for v in target])
    print('grasp_calib.json:', calib)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
