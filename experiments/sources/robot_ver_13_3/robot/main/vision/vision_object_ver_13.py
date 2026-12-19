#!/usr/bin/env python3
"""
vision_object_ver_13.py — зрение «предмет по пропорциям» для авто-режима (договор vision_api_ver_13.py).

Комплекс 13_2: перенесено из версии Егора (perception/vision_cube.py) с доработками:
  • кадры ближней камеры берутся из общей Pi Camera (near_camera_ver_13.NearCamera), а не открываются вторично:
    у Егора vision_cube сам открывал камеру и поэтому не уживался с остальным зрением;
  • добавлена ДАЛЬНЯЯ камера (веб-камера A4Tech): тот же цвет из detector_config.yaml → пеленг на предмет,
    поэтому работает этап ПОДХОД (робот едет к предмету, замеченному издалека);
  • название цели — object.name из конфига (на экране и в журнале).

Подключение:
  python3 robot_main_ver_13.py --vision vision_object_ver_13 --grasp calc
  (или "vision": "vision_object_ver_13", "grasp": "calc" в calib/data/auto.json — тогда без ключей)

Ближняя камера: детектор (object_detector_ver_13) → «D вперёд, X вправо, см от точки пола под объективом» →
common/frames_ver_13.Frames → система «робот» → TubeObs(source='near', phi=0: у кубика оси нет).
Настройки: calib/data/detector_config.yaml (нет — пример detector_config_example.yaml), монтаж — calib/data/frames.json.
"""
import os
import time

from frames_ver_13 import DETECTOR_CFG_EXAMPLE, Frames, detector_cfg_path
from vision_api_ver_13 import VisionBase, VisionFrame, near_obs
import object_detector_ver_13 as od


def ranges_for_far(cfg):
    """color_ranges детектора ([{lower, upper}]) → формат порогов комплекса [[lo, hi], ...]."""
    return [[list(r['lower']), list(r['upper'])] for r in cfg['detection']['color_ranges']]


class ObjectVision(VisionBase):
    name = 'предмет по пропорциям'
    max_hz = 10.0

    def __init__(self, calib_dir, colors=None, near_cam=None, far_cam=None, use_far=True, config_path=None,
                 frames=None, draw=False, clock=time.monotonic):
        self.calib_dir = calib_dir
        self.cfg_path = config_path or detector_cfg_path(calib_dir)
        self.cfg = od.load_config(self.cfg_path)
        self.frames = frames or Frames.load(calib_dir)
        self.label = self.cfg.get('object', {}).get('name') or 'предмет'
        est = self.cfg['estimation']
        self.smoother = od.Smoother(est.get('median_window', 5), est.get('lost_frames_reset', 5))
        self.draw, self.clock = draw, clock
        self.warnings = []
        if os.path.basename(self.cfg_path) == DETECTOR_CFG_EXAMPLE:
            self.warnings.append('нет calib/data/detector_config.yaml — взят ПРИМЕР (цвет и наклон камеры не ваши)')
        if not self.frames.calibrated:
            self.warnings.append('calib/data/frames.json не замерен: положение руки относительно камеры по умолчанию')
        if near_cam is None:
            from near_camera_ver_13 import NearCamera
            near_cam = NearCamera(calib_dir=calib_dir)
        self.near_cam = near_cam
        self.far_cam = far_cam
        self.far_det = None
        if use_far:
            from vision_default_ver_13 import FarDetector, WebCam
            self.far_det = FarDetector(calib_dir, [self.label])
            self.far_det.ranges[self.label] = ranges_for_far(self.cfg)
            self.far_det.colors = [self.label]
            if self.far_cam is None:
                dev = self.far_det.cfg.get('device')
                self.far_cam = WebCam(dev)
        self.detector = None                    # у этого зрения нет детектора трубочек (симуляция G не нужна)
        self._t_near = self._t_far = 0.0
        self._near, self._far = [], []
        self._last = None                       # (кадр, det, res, geom) — для --stream
        self._far_frame = None
        self._prev_small = None
        self._seen = False

    # ---------------- договор ----------------
    def start(self):
        self.near_cam.start()
        if self.far_cam is not None:
            self.far_cam.start()

    def stop(self):
        for c in (self.near_cam, self.far_cam):
            if c is not None:
                try:
                    c.stop()
                except Exception:
                    pass

    def status(self):
        s = f'Pi {getattr(self.near_cam, "fps", 0):4.1f} к/с, ' + (f'{self.label} виден' if self._seen else f'{self.label}: нет')
        if self.far_cam is None:
            return s + ', веб выкл.'
        err = getattr(self.far_cam, 'error', None)
        return s + (f', веб: {err}' if err else f', веб {getattr(self.far_cam, "fps", 0):4.1f} к/с')

    def detect_near(self, frame, t):
        """Один кадр Pi Camera → [TubeObs] в системе «робот» (пусто — не найден)."""
        import cv2
        import numpy as np
        h, w = frame.shape[:2]
        geom = od.get_geometry(self.cfg, w, h)
        det = od.detect(frame, self.cfg['detection'])
        res = od.measure(det, geom, self.cfg, self.smoother) if det['bbox'] is not None else None
        if res is None:
            self.smoother.miss()
        out = []
        if res is not None:
            x, z = self.frames.cam_ground_to_robot(res['center_distance_cm'], res['lateral_cm'])
            bx, by, bw, bh = res['bbox_px']
            out.append(near_obs(self.label, x, z, 0.0, conf=0.6 if res['warning'] else 0.9,
                                px=(bx + bw // 2, by + bh // 2), t=t))
        self._seen = res is not None
        self._last = (frame, det, res, geom)
        small = cv2.resize(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY), (80, 60)).astype(np.int16)
        change = None if self._prev_small is None else float(np.mean(np.abs(small - self._prev_small)))
        self._prev_small = small
        return out, change

    def process(self):
        now = self.clock()
        pair = self.near_cam.get_pair(max_age=0.5)
        far = self.far_cam.latest() if self.far_cam is not None else None
        new_near = pair is not None and pair.t > self._t_near
        new_far = far is not None and far[0] > self._t_far
        if not new_near and not new_far:
            return None
        change = None
        if new_near:
            self._t_near = pair.t
            self._near, change = self.detect_near(pair.left, pair.t)
        if new_far and self.far_det is not None:
            self._t_far = far[0]
            self._far = self.far_det.detect(far[1], far[0])
            self._far_frame = far
        near_ok = self._t_near > 0 and now - self._t_near < 1.0
        far_ok = self._t_far > 0 and now - self._t_far < 1.0
        t = self._t_near if near_ok else self._t_far
        return VisionFrame(t, list(self._near) if near_ok else [], list(self._far) if far_ok else [],
                           near_ok, far_ok, change)

    def images(self):
        """Кадры с разметкой для --stream (зовётся из потока видео)."""
        out = {}
        if self._last is not None:
            frame, det, res, geom = self._last
            out['near'] = od.draw_overlay(frame, det, res, geom)
        if self._far_frame is not None:
            from vision_default_ver_13 import annotate_far
            out['far'] = annotate_far(self._far_frame[1], self._far)
        return out


def create_vision(calib_dir, colors=None, sim=None):
    if sim is not None:
        raise RuntimeError('vision_object_ver_13 не работает с --sim (симуляции в комплексе нет). '
                           'Замкнутый контур «увидел → взял» проверяет test/manipulator/test_calc_grasp_ver_13.py.')
    return ObjectVision(calib_dir, colors)
