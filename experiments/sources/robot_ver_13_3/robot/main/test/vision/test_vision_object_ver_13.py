#!/usr/bin/env python3
"""
test_vision_object_ver_13.py — зрение «предмет по пропорциям» без робота и без фото (комплекс 13_2).

Кадры СИНТЕТИЧЕСКИЕ: кубик 4 см нужного цвета рисуется по той же модели камеры-обскуры, что в детекторе
(высота и наклон камеры — из примера detector_config_example.yaml), на сером «полу» 640×480 (как даёт Pi Camera
в комплексе). Это проверяет программу (цвет → пятно → расстояние → система «робот»), а не точность на железе:
реальная точность зависит от калибровки (--calibrate) и света.

Что проверяется:
  1. детектор находит кубик на 15…60 см и вбок ±8 см; ground и size3d — в пределах 5 % / 1,5 см от истины;
  2. пустой кадр — целей нет;
  3. ObjectVision (договор vision_api) с поддельной Pi Camera: цель в системе «робот» = Frames(истина);
  4. --calibrate --write на примере создаёт свой detector_config.yaml и сохраняет комментарии;
  5. Frames читает высоту и наклон камеры из detector_config.yaml (единственный источник).

Запуск:  python3 test_vision_object_ver_13.py
"""
# --- комплекс 13_2: найти корень комплекса (папка с «common») и общие модули ---
import os as _os, sys as _sys
ROOT = _os.path.dirname(_os.path.abspath(__file__))
while not _os.path.isdir(_os.path.join(ROOT, 'common')) and _os.path.dirname(ROOT) != ROOT:
    ROOT = _os.path.dirname(ROOT)            # корень комплекса — папка, где лежит «common»
for _d in ('common', 'gamepad', 'manipulator', 'vision', 'auto'):
    _p = _os.path.join(ROOT, _d)
    if _p not in _sys.path:
        _sys.path.insert(0, _p)
# --- конец вставки ---

import io
import os
import shutil
import sys
import tempfile
from contextlib import redirect_stdout, redirect_stderr
from types import SimpleNamespace

import cv2
import numpy as np

import object_detector_ver_13 as od
from frames_ver_13 import Frames
from robot_common_ver_13 import FramePair

EXAMPLE = os.path.join(ROOT, 'calib', 'data', 'detector_config_example.yaml')
W, H = 640, 480
fails = 0


def check(name, ok, extra=''):
    global fails
    print(('  ok   ' if ok else '  ОШИБКА ') + name + (f'  {extra}' if extra else ''))
    fails += 0 if ok else 1


def render(cfg, d_front_cm, x_cm, color_bgr=(30, 30, 200)):
    """Серый пол и кубик: проекция 8 вершин моделью детектора → закрашенная выпуклая оболочка (+ лёгкий шум)."""
    g = od.build_geometry(cfg, W, H)
    img = np.full((H, W, 3), 128, np.uint8)
    rng = np.random.default_rng(int(d_front_cm * 10 + x_cm * 100) % 1000)
    img = np.clip(img.astype(np.int16) + rng.integers(-6, 7, img.shape), 0, 255).astype(np.uint8)
    pts = []
    for lx, ld, ly in zip(g.lx, g.ld, g.ly):
        X, Yup, D = x_cm + lx, -g.H + ly, d_front_cm + ld
        yc = -Yup * g.c - D * g.s
        zc = -Yup * g.s + D * g.c
        pts.append((g.cx + g.fx * X / zc, g.cy + g.fy * yc / zc))
    hull = cv2.convexHull(np.array(pts, np.float32)).astype(np.int32)
    cv2.fillConvexPoly(img, hull, color_bgr, lineType=cv2.LINE_AA)
    return img


def detect_once(cfg, img):
    g = od.get_geometry(cfg, img.shape[1], img.shape[0])
    det = od.detect(img, cfg['detection'])
    if det['bbox'] is None:
        return None
    return od.measure(det, g, cfg, od.Smoother(1, 1))


def main():
    cfg = od.load_config(EXAMPLE)
    obj_d = float(cfg['object']['depth_cm'])
    print('1. Детектор на синтетических кадрах 640×480 (кубик 4 см, пример конфига)')
    g = od.build_geometry(cfg, W, H)
    blind = g.ground_point(g.cx, H - 1)[0]
    worst_g = worst_s = 0.0
    for d in (blind + 4, 20, 30, 45, 60):
        for x in (-8.0, 0.0, 8.0):
            if d < 25 and abs(x) > 0:
                continue                                   # вблизи кадр узкий — кубик сбоку не помещается
            res = detect_once(cfg, render(cfg, d, x))
            if res is None:
                check(f'найден: {d:.0f} см, вбок {x:+.0f}', False)
                continue
            eg = abs(res['estimates_cm'].get('ground', 1e9) - d)
            es = abs(res['estimates_cm'].get('size3d', 1e9) - d)
            el = abs(res['lateral_cm'] - x)
            worst_g, worst_s = max(worst_g, eg / d), max(worst_s, es / d)
            check(f'{d:4.1f} см, вбок {x:+.0f}: ground {res["estimates_cm"].get("ground", 0):5.1f}, '
                  f'size3d {res["estimates_cm"].get("size3d", 0):5.1f}, вбок {res["lateral_cm"]:+5.1f}',
                  eg <= max(1.5, 0.05 * d) and es <= max(1.5, 0.05 * d) and el <= 1.0)
    print(f'     худшая ошибка: ground {worst_g * 100:.1f} %, size3d {worst_s * 100:.1f} %')

    print('2. Пустой кадр')
    empty = np.full((H, W, 3), 128, np.uint8)
    check('целей нет', detect_once(cfg, empty) is None)

    print('3. ObjectVision по договору vision_api (поддельная Pi Camera, без веб-камеры)')
    from vision_object_ver_13 import ObjectVision
    tmp = tempfile.mkdtemp()
    try:
        shutil.copyfile(EXAMPLE, os.path.join(tmp, 'detector_config.yaml'))
        frames = Frames(cam_x_m=0.0, cam_z_m=0.12, arm_right_of_cam_cm=5.0, calibrated=True)
        img = render(cfg, 30.0, 4.0)
        cam = SimpleNamespace(start=lambda: None, stop=lambda: None, fps=10.0,
                              get_pair=lambda max_age=0.5: FramePair(1.0, img))
        v = ObjectVision(tmp, near_cam=cam, use_far=False, frames=frames, clock=lambda: 1.2)
        vf = v.process()
        ok = vf is not None and vf.near_ok and len(vf.near) == 1
        check('process() → одна цель с ближней камеры', ok)
        if ok:
            o = vf.near[0]
            xt, zt = frames.cam_ground_to_robot(30.0 + obj_d / 2, 4.0)
            check(f'цель в системе «робот»: x {o.x:+.3f} z {o.z:.3f} м (истина {xt:+.3f}, {zt:.3f})',
                  abs(o.x - xt) < 0.01 and abs(o.z - zt) < 0.015)
            check(f'имя цели из конфига: «{o.color}»', o.color == cfg['object']['name'])
        check('второй вызов без нового кадра → None', v.process() is None)
        check('статус для экрана', 'виден' in v.status(), v.status())
        check('без своего конфига нет предупреждения о примере', not any('ПРИМЕР' in w for w in v.warnings))
    finally:
        shutil.rmtree(tmp, ignore_errors=True)

    print('4. Калибровка --calibrate --write на примере')
    tmp = tempfile.mkdtemp()
    try:
        ex = os.path.join(tmp, 'detector_config_example.yaml')
        shutil.copyfile(EXAMPLE, ex)
        truth = od.load_config(ex)
        truth['mount']['pitch_deg'] = 21.0                 # «настоящий» наклон отличается от примера
        photo = os.path.join(tmp, 'photo.png')
        od.imwrite_unicode(photo, render(truth, 20.0, 0.0))
        args = SimpleNamespace(calibrate=20.0, image=photo, frames=3, write=True, config=ex)
        with redirect_stdout(io.StringIO()), redirect_stderr(io.StringIO()):
            od.run_calibrate(od.load_config(ex), args)
        own = os.path.join(tmp, 'detector_config.yaml')
        check('создан свой detector_config.yaml, пример не тронут',
              os.path.exists(own) and open(ex, encoding='utf-8').read() == open(EXAMPLE, encoding='utf-8').read())
        c2 = od.load_config(own)
        check(f'наклон подобран: {c2["mount"]["pitch_deg"]:.2f}° (истина 21°)', abs(c2['mount']['pitch_deg'] - 21.0) < 1.0)
        check('комментарии сохранены', 'ДЛЯ НЕЙРОНКИ' in open(own, encoding='utf-8').read())

        print('5. Frames берёт высоту и наклон из detector_config.yaml')
        f = Frames.load(tmp)
        check(f'Frames: {f.cam_height_cm:.1f} см, {f.cam_pitch_deg:.2f}° ({f.mount_from})',
              abs(f.cam_pitch_deg - c2['mount']['pitch_deg']) < 1e-6 and f.mount_from == 'detector_config.yaml')
    finally:
        shutil.rmtree(tmp, ignore_errors=True)

    print('ВСЕ ПРОВЕРКИ ПРОЙДЕНЫ' if not fails else f'ПРОВАЛЕНО: {fails}')
    return 1 if fails else 0


if __name__ == '__main__':
    sys.exit(main())
