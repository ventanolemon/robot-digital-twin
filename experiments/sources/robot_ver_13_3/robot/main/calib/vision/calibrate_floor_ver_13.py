#!/usr/bin/env python3
"""
calibrate_floor_ver_13.py — калибровка камеры ближнего обзора (Pi Camera, наклонена вниз-вперёд).
Результат — calib/data/floor.json: как камера стоит относительно пола (R_rc, высота h,
cam_offset) и, если сделан режим lens, параметры объектива (K, D).
По floor.json near_camera_ver_13.py переводит пиксель кадра в точку на полу (x, z) в системе «робот».

Перед запуском остановите главную программу (камера занята).
Нужна шахматная доска: печать A4 БЕЗ масштабирования, 9×6 внутренних углов, клетку измерьте линейкой (мм).

  1. (по желанию, точнее) python3 calibrate_floor_ver_13.py lens --board 9x6 --square 25
       Держите доску перед камерой в 15–20 разных положениях (ближе/дальше, у краёв кадра, с
       наклоном до 30°), в каждом — неподвижно ~1 с. → K, D в floor.json. Хорошо: RMS ≤ 0.6 px.
       Без этого шага берутся паспортные параметры Pi Camera v2 (угол обзора 62.2°).

  2. python3 calibrate_floor_ver_13.py floor --cam-ahead 12
       Робот на полу. Доску положить на пол перед роботом (вся в кадре камеры).
       --aligned: доска ровно параллельно переднему краю робота (учтётся поворот камеры вбок);
       --cam-ahead: на сколько см камера впереди центра поворота (середины колёсной базы);
       --cam-x: на сколько см камера правее оси робота (левее — минус).
       → R_rc, h, cam_offset в floor.json. Повторять, если камеру сдвинули или сменили наклон.

Проверка: test/vision/ (снимок с подписанным расстоянием) или клавиша T в robot_main_ver_13.py —
положите трубочку в 30 см перед роботом и сверьте расстояние с рулеткой.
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
import math
import os
import sys
import time

import cv2
import numpy as np

from near_camera_ver_13 import FloorCalib, NearCamera, frame_from_up
from robot_common_ver_13 import CAM_AHEAD_M

CALIB_DIR = CALIB_DATA_DIR
CRIT = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 50, 1e-4)


# =====================================================================
#  Вычисления (без железа)
# =====================================================================
def board_points(board, square):
    cols, rows = board
    obj = np.zeros((cols * rows, 3), np.float32)
    obj[:, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2) * square
    return obj


def find_board(img, board):
    g = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY) if img.ndim == 3 else img
    ok, c = cv2.findChessboardCorners(g, board, cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE)
    if not ok:
        return None
    return cv2.cornerSubPix(g, c, (5, 5), (-1, -1), CRIT)


def floor_from_board(img, K, D, board, square, aligned=False):
    """Доска на полу → R_rc (камера → робот) и высота камеры h, м."""
    c = find_board(img, board)
    if c is None:
        return None
    ok, rvec, tvec = cv2.solvePnP(board_points(board, square), c, K, D)
    Rb, _ = cv2.Rodrigues(rvec)
    t = tvec.ravel()
    n = Rb[:, 2]                                           # нормаль доски в координатах камеры
    up = n if n @ (-t) > 0 else -n                         # вверх — в сторону камеры
    h = float((-t) @ up) - 0.0                             # толщину доски (2–3 мм) можно не учитывать
    fwd = None
    if aligned:                                            # ряды доски ∥ переднему краю робота
        xb = Rb[:, 0] if Rb[0, 0] > 0 else -Rb[:, 0]
        x_r = xb - (xb @ up) * up
        x_r /= np.linalg.norm(x_r)
        fwd = np.cross(x_r, up)
        if fwd[2] < 0:
            fwd = -fwd
    R_rc = frame_from_up(up, fwd)
    return dict(R_rc=R_rc, h=h, **angles(R_rc))


def angles(R_rc):
    ax = R_rc @ np.array([0, 0, 1.0])                      # ось камеры в координатах робота
    return dict(pitch=math.degrees(math.asin(max(-1, min(1, -ax[1])))),
                yaw=math.degrees(math.atan2(ax[0], ax[2])))


def save_json(name, data):
    os.makedirs(CALIB_DIR, exist_ok=True)
    path = os.path.join(CALIB_DIR, name)
    old = {}
    if os.path.exists(path):
        with open(path, encoding='utf-8') as f:
            old = json.load(f)
    old.update(data)
    with open(path, 'w', encoding='utf-8') as f:
        json.dump(old, f, ensure_ascii=False, indent=2)
    print(f'Сохранено: {path}')


# =====================================================================
#  Режимы
# =====================================================================
def open_camera():
    cam = NearCamera(CALIB_DIR)
    for w in cam.warnings:
        print('  внимание:', w)
    cam.start()
    time.sleep(1.5)
    return cam


def mode_lens(args):
    board = tuple(int(x) for x in args.board.split('x'))
    cam = open_camera()
    objs, imgs, last, size = [], [], None, None
    print(f'Покажите доску в {args.count} разных положениях (в каждом ~1 с неподвижно). Ctrl+C — закончить раньше.')
    try:
        while len(imgs) < args.count:
            item = cam.latest_frame()
            time.sleep(0.4)
            if item is None:
                continue
            c = find_board(item[1], board)
            if c is None:
                continue
            ctr = c.reshape(-1, 2).mean(axis=0)
            if last is not None and np.linalg.norm(ctr - last) < 40:      # то же положение — не берём
                continue
            last, size = ctr, item[1].shape[1::-1]
            objs.append(board_points(board, args.square / 1000))
            imgs.append(c)
            print(f'  снимок {len(imgs)}/{args.count}')
    except KeyboardInterrupt:
        pass
    cam.stop()
    if len(imgs) < 8:
        sys.exit(f'Мало снимков ({len(imgs)}), нужно хотя бы 8.')
    rms, K, D, _, _ = cv2.calibrateCamera(objs, imgs, size, None, None)
    print(f'RMS {rms:.2f} px, фокус {K[0, 0]:.0f} px, центр ({K[0, 2]:.0f}, {K[1, 2]:.0f})')
    save_json('floor.json', {'K': K.tolist(), 'D': D.ravel().tolist(), 'lens_rms': float(rms)})


def mode_floor(args):
    board = tuple(int(x) for x in args.board.split('x'))
    c = FloorCalib(CALIB_DIR)
    off = [args.cam_x / 100, args.cam_ahead / 100]
    cam = open_camera()
    res, item = None, None
    for _ in range(30):
        item = cam.latest_frame()
        if item is not None:
            res = floor_from_board(item[1], c.K, c.D, board, args.square / 1000, args.aligned)
            if res:
                break
        time.sleep(0.3)
    cam.stop()
    if not res:
        if item is not None:
            cv2.imwrite(os.path.join(CALIB_DIR, 'floor_view.jpg'), item[1])
        sys.exit('Доска на полу не найдена: вся ли она в кадре камеры? (снимок: calib/data/floor_view.jpg)')
    R_rc, h = res['R_rc'], res['h']
    print(f'Камера над полом {h * 100:.1f} см, наклон вниз {res["pitch"]:.1f}°, поворот вбок {res["yaw"]:+.1f}°'
          + ('' if args.aligned else ' (без --aligned считается 0)'))
    save_json('floor.json', {'R_rc': np.asarray(R_rc).tolist(), 'h': float(h), 'cam_offset': off})


def main():
    global CALIB_DIR
    ap = argparse.ArgumentParser(description='Калибровка камеры ближнего обзора → calib/data/floor.json')
    ap.add_argument('mode', choices=['floor', 'lens'])
    ap.add_argument('--board', default='9x6', help='внутренние углы шахматки, столбцы x строки')
    ap.add_argument('--square', type=float, default=25.0, help='сторона клетки, мм (измерьте!)')
    ap.add_argument('--count', type=int, default=18, help='lens: сколько положений доски')
    ap.add_argument('--aligned', action='store_true', help='floor: доска параллельна переднему краю робота')
    ap.add_argument('--cam-ahead', type=float, default=CAM_AHEAD_M * 100, help='floor: камера впереди центра поворота, см')
    ap.add_argument('--cam-x', type=float, default=0.0, help='floor: камера правее оси робота, см')
    ap.add_argument('--calib-dir', default=CALIB_DIR)
    args = ap.parse_args()
    CALIB_DIR = args.calib_dir
    os.makedirs(CALIB_DIR, exist_ok=True)
    {'floor': mode_floor, 'lens': mode_lens}[args.mode](args)


if __name__ == '__main__':
    main()
