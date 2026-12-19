#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Автоматическая калибровка объектива без GUI (для headless Pi).

Скрипт сам определяет размер шахматки, авто-делает снимки, когда доска
найдена и положение изменилось, затем считает K и коэффициенты дисторсии.

Прогресс пишется в /tmp/calib_progress.txt — можно смотреть по SSH.
Образцы складываются в /tmp/calib_samples/*.jpg.
Результат: /home/pi/color_floor_robot_v2/camera_intrinsics_raspberry_pi.json
"""
import json
import os
import sys
import time

import cv2
import numpy as np
from pathlib import Path
from color_floor_robot_v2.color_floor_detector import CameraSource, load_config

PROFILE_DIR = Path(__file__).resolve().parent / 'color_floor_robot_v2'
CFG_PATH = PROFILE_DIR / 'detector_config_raspberry_pi.yaml'
OUT_PATH = PROFILE_DIR / 'camera_intrinsics_raspberry_pi.json'
PROGRESS = "/tmp/calib_progress.txt"
SAMPLES_DIR = "/tmp/calib_samples"
NEED_SAMPLES = 20
TIMEOUT_S = 300
MIN_ACCEPT_SHIFT_PX = 25.0      # минимальное смещение углов для нового снимка
MIN_SAMPLES = 10

PATTERN_CANDIDATES = [(9, 6), (10, 7), (7, 5), (8, 6), (11, 8), (6, 9)]


def progress(msg):
    line = "%s %s" % (time.strftime("%H:%M:%S"), msg)
    print(line, flush=True)
    with open(PROGRESS, "a", encoding="utf-8") as f:
        f.write(line + "\n")


def main():
    os.makedirs(SAMPLES_DIR, exist_ok=True)
    cfg = load_config(CFG_PATH)
    server = os.getenv('ROBOT_STREAM_URL', 'http://127.0.0.1:8000').rstrip('/')
    cfg['camera'].update(backend='http', url=server + '/frame.jpg')
    cam = CameraSource(cfg)
    pattern = None
    corners_last = None
    objp_cache = {}
    samples_img = []   # (gray, corners)
    t0 = time.time()
    frames_seen = 0

    progress("Ищу шахматку... покажи её камере и медленно двигай")
    while (len(samples_img) < NEED_SAMPLES and
           time.time() - t0 < TIMEOUT_S):
        bgr = cam.read()
        if bgr is None:
            sys.exit('Нет кадра. Проверьте robot_main --stream.')
        frames_seen += 1
        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        found = None
        if pattern is None:
            for cand in PATTERN_CANDIDATES:
                ok, corners = cv2.findChessboardCornersSB(
                    gray, cand,
                    cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE)
                if ok:
                    pattern = cand
                    found = corners
                    progress("Шахматка определена: %d x %d внутренних углов"
                             % (pattern[0], pattern[1]))
                    break
        else:
            ok, corners = cv2.findChessboardCornersSB(
                gray, pattern,
                cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE)
            if ok:
                found = corners

        if found is None:
            continue

        crit = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)
        corners = cv2.cornerSubPix(gray, found, (5, 5), (-1, -1), crit)

        if corners_last is not None:
            shift = float(np.mean(np.linalg.norm(
                corners.reshape(-1, 2) - corners_last.reshape(-1, 2), axis=1)))
            if shift < MIN_ACCEPT_SHIFT_PX:
                continue

        corners_last = corners
        samples_img.append((gray, corners))
        n = len(samples_img)
        cv2.imwrite(os.path.join(SAMPLES_DIR, "s%02d.jpg" % n),
                    cv2.drawChessboardCorners(bgr, pattern, corners, True))
        progress("снимок %d/%d (время %.0f с)" % (n, NEED_SAMPLES, time.time() - t0))

    cam.close()

    if len(samples_img) < MIN_SAMPLES:
        progress("ОТКАЗ: только %d снимков, нужно минимум %d. Двигай доску активнее."
                 % (len(samples_img), MIN_SAMPLES))
        sys.exit(1)

    progress("Считаю калибровку по %d снимкам..." % len(samples_img))
    cols, rows = pattern
    if pattern not in objp_cache:
        objp = np.zeros((cols * rows, 3), np.float32)
        objp[:, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2)
        objp_cache[pattern] = objp
    objpoints = [objp_cache[pattern]] * len(samples_img)
    imgpoints = [c for _, c in samples_img]

    h, w = samples_img[0][0].shape[:2]
    rms, K, dist, _, _ = cv2.calibrateCamera(
        objpoints, imgpoints, (w, h), None, None)

    data = {
        "image_width": int(w),
        "image_height": int(h),
        "board": {"cols": int(cols), "rows": int(rows)},
        "samples": len(samples_img),
        "rms_reprojection_px": float(rms),
        "camera_matrix": np.asarray(K, dtype=np.float64).tolist(),
        "dist_coeffs": np.asarray(dist, dtype=np.float64).reshape(-1).tolist(),
    }
    with open(OUT_PATH, "w", encoding="utf-8") as f:
        json.dump(data, f, indent=2)
    progress("ГОТОВО: RMS=%.3f px, K fx=%.1f fy=%.1f, dist=%s"
             % (rms, K[0, 0], K[1, 1], np.round(dist.ravel(), 4).tolist()))
    progress("записано: %s" % OUT_PATH)


if __name__ == "__main__":
    main()
