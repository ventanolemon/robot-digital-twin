#!/usr/bin/env python3
"""
calibrate_colors_ver_13.py — пороги цвета трубочек под свет аудитории → calib/data/colors.json.

v10 (2026-11-13): камеры — Pi Camera (ключ "pi") и веб-камера (ключ "far").
  python3 calibrate_colors_ver_13.py синий            # Pi Camera: трубочка в 30–50 см перед роботом
  python3 calibrate_colors_ver_13.py синий --far      # веб-камера: трубочка в 1–1.5 м, по центру её кадра

Две камеры видят один и тот же цвет по-разному, поэтому пороги пишутся отдельно
для каждой: {"pi": {"синий": [[[h,s,v],[h,s,v]], ...]}, "far": {...}}. Этот файл читают
grasp_ver_13.py (поиск трубочек вблизи) и vision_default_ver_13.py (поиск вдали).

Как пользоваться (служба robot остановлена: sudo systemctl stop robot):
  1. Положить трубочку на пол в 30–50 см перед роботом, по центру кадра.
  2. python3 calibrate_colors_ver_13.py синий          (имя цвета — любое, например «синий»)
     Программа снимет кадр камеры, возьмёт пиксели в центре и сохранит пороги.
     calib/data/colors_check_<цвет>.jpg — что попало в маску (белым). Трубочка должна быть белой целиком,
     пол — чёрным. Если пол «белеет» — запустите с --margin 5, если трубочка в дырах — --margin 12.
  3. Повторить для каждого цвета трубочек.
"""
# --- комплекс 13_1: программы разложены по папкам, данные калибровок — в calib/data/ ---
import os as _os, sys as _sys
ROOT = _os.path.dirname(_os.path.abspath(__file__))
while not _os.path.isdir(_os.path.join(ROOT, 'common')) and _os.path.dirname(ROOT) != ROOT:
    ROOT = _os.path.dirname(ROOT)            # корень комплекса — папка, где лежит «common»
for _d in ('common', 'gamepad', 'manipulator', 'vision', 'auto'):
    _p = _os.path.join(ROOT, _d)
    if _p not in _sys.path:
        _sys.path.insert(0, _p)
CALIB_DATA_DIR = _os.path.join(ROOT, 'calib', 'data')   # pid.json, motion.json, colors.json …
LOG_DIR = _os.path.join(ROOT, 'logs')                     # отчёты диагностики и записи тестов
_os.makedirs(CALIB_DATA_DIR, exist_ok=True)
_os.makedirs(LOG_DIR, exist_ok=True)
_os.chdir(ROOT)
# --- конец вставки ---

import argparse
import json
import os
import time

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))


def hsv_range(pix, margin_h=8):
    """Пиксели HSV (N×3) → 1–2 диапазона (красный переходит через 0)."""
    h, s, v = pix[:, 0].astype(int), pix[:, 1].astype(int), pix[:, 2].astype(int)
    s_lo, v_lo = max(40, int(np.percentile(s, 5)) - 30), max(40, int(np.percentile(v, 5)) - 40)
    hs = np.sort(h)
    if hs[-1] - hs[0] > 90:                                   # красный: часть у 0, часть у 179
        h2 = np.where(h < 90, h + 180, h)
        lo, hi = int(np.percentile(h2, 3)) - margin_h, int(np.percentile(h2, 97)) + margin_h
        return [[[lo, s_lo, v_lo], [179, 255, 255]], [[0, s_lo, v_lo], [hi - 180, 255, 255]]]
    lo, hi = int(np.percentile(h, 3)) - margin_h, int(np.percentile(h, 97)) + margin_h
    return [[[max(0, lo), s_lo, v_lo], [min(179, hi), 255, 255]]]


def sample(img, roi):
    hgt, w = img.shape[:2]
    patch = img[hgt // 2 - roi:hgt // 2 + roi, w // 2 - roi:w // 2 + roi]
    hsv = cv2.cvtColor(patch, cv2.COLOR_BGR2HSV).reshape(-1, 3)
    return hsv[hsv[:, 1] > 60]                                # только насыщенные (пол серый)


def mask_of(img, ranges):
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    m = np.zeros(img.shape[:2], np.uint8)
    for lo, hi in ranges:
        m |= cv2.inRange(hsv, np.array(lo), np.array(hi))
    return m


def main():
    ap = argparse.ArgumentParser(description='Пороги цвета трубочек → calib/data/colors.json')
    ap.add_argument('color', help='имя цвета, например синий')
    ap.add_argument('--calib', default=CALIB_DATA_DIR)
    ap.add_argument('--roi', type=int, default=30, help='полуразмер квадрата в центре кадра, px')
    ap.add_argument('--margin', type=int, default=8, help='запас по оттенку H')
    ap.add_argument('--far', action='store_true', help='v10: веб-камера (дальняя) вместо Pi Camera')
    ap.add_argument('--webcam', help='v10: устройство веб-камеры (по умолчанию ищется само)')
    args = ap.parse_args()

    shots = []
    t_end = time.monotonic() + 10
    if args.far:
        from vision_default_ver_13 import WebCam
        cam = WebCam(args.webcam).start()
        while time.monotonic() < t_end and not shots:
            f = cam.latest()
            if f is not None:
                time.sleep(0.5)                                 # дать камере выставить экспозицию
                shots = [('far', cam.latest()[1])]
            time.sleep(0.1)
        cam.stop()
        if not shots:
            raise SystemExit(f'Нет кадров с веб-камеры ({cam.error}). Проверьте: ls /dev/v4l/by-id/')
    else:
        from near_camera_ver_13 import NearCamera
        cam = NearCamera(calib_dir=args.calib)
        cam.start()
        while time.monotonic() < t_end and not shots:
            pair = cam.get_pair(0.5)
            if pair is not None:
                shots = [('pi', pair.left)]
            time.sleep(0.1)
        cam.stop()
        if not shots:
            raise SystemExit('Нет кадров с Pi Camera — проверьте шлейф и libcamera-hello.')

    os.makedirs(args.calib, exist_ok=True)
    path = os.path.join(args.calib, 'colors.json')
    data = {}
    if os.path.exists(path):
        with open(path, encoding='utf-8') as f:
            data = json.load(f)
    for name, img in shots:
        pix = sample(img, args.roi)
        if len(pix) < 50:
            print(f'{name}: в центре кадра нет цветного — положите трубочку по центру.')
            continue
        rng = hsv_range(pix, args.margin)
        data.setdefault(name, {})[args.color] = rng
        m = mask_of(img, rng)
        out = os.path.join(args.calib, f'colors_check_{args.color}_{name}.jpg')
        cv2.imwrite(out, np.hstack([img, cv2.cvtColor(m, cv2.COLOR_GRAY2BGR)]))
        print(f'{name}: «{args.color}» = {rng}; в маске {100 * np.count_nonzero(m) / m.size:.1f} % кадра → {out}')
    with open(path, 'w', encoding='utf-8') as f:
        json.dump(data, f, ensure_ascii=False, indent=1)
    print(f'Сохранено: {path}')


if __name__ == '__main__':
    main()
