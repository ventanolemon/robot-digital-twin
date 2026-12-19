#!/usr/bin/env python3
"""
vision_template_ver_13.py — ЗАГОТОВКА для программы зрения команды (комплекс v10).

Как пользоваться:
  1. Скопируйте файл под своим именем, например vision_team.py (рядом с robot_main_ver_13.py).
  2. Впишите свой код в места с пометкой «ВАШ КОД». Всё остальное можно не трогать.
  3. Проверьте без робота:      python3 vision_check_ver_13.py --vision vision_team
     и в симуляции:             python3 vision_check_ver_13.py --vision vision_team --sim
  4. Запуск робота:             python3 robot_main_ver_13.py --vision vision_team

Договор (что и в каких единицах отдавать) — в начале vision_api_ver_13.py. Коротко:
  near — трубочки с Pi Camera: точка захвата x, z (м, от центра поворота робота: x вправо, z вперёд)
         и ось phi (°, 0 — вдоль робота, 90 — поперёк);
  far  — трубочки с веб-камеры: пеленг (°, + вправо) и, если умеете, расстояние (м).
Пока своего кода нет, файл работает как «пустое» зрение: камеры открываются, целей нет.
"""
import time

import cv2

from vision_api_ver_13 import (FAR_HFOV_DEG, VisionBase, VisionFrame, bearing_from_px, far_obs,
                               near_obs)


class TeamVision(VisionBase):
    name = 'команда зрения'
    max_hz = 10.0                       # больше не надо: Pi 3 B+ греется (отчёт №13)

    def __init__(self, calib_dir, colors=None, sim=None):
        self.calib_dir, self.colors, self.sim = calib_dir, colors, sim
        self.near_cam = self.far_cam = None
        self._t_near = self._t_far = 0.0
        self._near, self._far = [], []
        self._img = {}

    # ---------- камеры ----------
    def start(self):
        # Готовые источники кадров из комплекса (можно заменить своими):
        #   ближняя — NearCamera из near_camera_ver_13 (Pi Camera через Picamera2, кадр 640×480 BGR,
        #             метод pixel_to_floor(u, v, y) — пиксель → точка на полу по calib/floor.json);
        #   дальняя — WebCam из vision_default_ver_13 (OpenCV, /dev/v4l/by-id/...).
        from near_camera_ver_13 import NearCamera
        from vision_default_ver_13 import SimFarCam, WebCam
        if self.sim is not None:
            self.near_cam = NearCamera.from_sim(self.sim, self.calib_dir)
            self.far_cam = SimFarCam(self.sim)
        else:
            self.near_cam = NearCamera(calib_dir=self.calib_dir)
            self.far_cam = WebCam()
        self.near_cam.start()
        self.far_cam.start()

    def stop(self):
        for c in (self.near_cam, self.far_cam):
            if c is not None:
                c.stop()

    # ---------- один шаг ----------
    def process(self):
        now = time.monotonic()
        pair = self.near_cam.get_pair(max_age=0.5)        # pair.left — кадр Pi Camera, pair.t — время съёмки
        far = self.far_cam.latest()                       # (время, кадр) или None
        new_near = pair is not None and pair.t > self._t_near
        new_far = far is not None and far[0] > self._t_far
        if not (new_near or new_far):
            return None
        if new_near:
            self._t_near = pair.t
            self._near = self.find_near(pair.left, pair.t)
        if new_far:
            self._t_far = far[0]
            self._far = self.find_far(far[1], far[0])
        near_ok = now - self._t_near < 1.0
        far_ok = now - self._t_far < 1.0
        return VisionFrame(self._t_near if near_ok else self._t_far,
                           self._near if near_ok else [], self._far if far_ok else [], near_ok, far_ok)

    # ---------- ВАШ КОД: ближняя камера ----------
    def find_near(self, frame, t):
        """frame — BGR 640×480 с Pi Camera. Вернуть список near_obs(...), ближайшая первой.
        Пример: нашли пиксель (u, v) середины трубочки и угол её оси на полу phi:
            p = self.near_cam.pixel_to_floor(u, v, 0.015)   # 0.015 — радиус трубочки (ось над полом)
            if p: return [near_obs('красный', p[0], p[1], phi, conf=0.9, px=(u, v), t=t)]
        """
        self._img['near'] = frame
        return []

    # ---------- ВАШ КОД: дальняя камера ----------
    def find_far(self, frame, t):
        """frame — BGR с веб-камеры. Вернуть список far_obs(...).
        Пример: нашли пятно с центром по горизонтали u:
            b = bearing_from_px(u, frame.shape[1], FAR_HFOV_DEG)
            return [far_obs('синий', b, dist_m=None, conf=0.7, px=(u, v), t=t)]
        """
        self._img['far'] = frame
        return []

    def images(self):
        """Кадры для --stream (необязательно)."""
        return dict(self._img)

    def status(self):
        return f'команда: Pi {getattr(self.near_cam, "fps", 0):.0f} к/с, веб {getattr(self.far_cam, "fps", 0):.0f} к/с'


def create_vision(calib_dir, colors=None, sim=None):
    return TeamVision(calib_dir, colors, sim)


# чтобы линтер не ругался на неиспользуемые помощники из примера
_ = (cv2, bearing_from_px, far_obs, near_obs, FAR_HFOV_DEG)
