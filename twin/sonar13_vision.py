"""Зрение для калибровки Test. Угол в grasp_calib.json задан по оси PCA всего пятна."""
import math

import cv2
import numpy as np

from vision_color_floor_ver_13 import COLOR_NAMES, ColorFloorVision, VisionFrame, cfd, near_obs


def tube_axis(contour, H, to_robot):
    """Ось трубочки: PCA главной оси контура; концы через гомографию -> угол phi и длина.

    phi: 0° — трубка вдоль робота (вперёд), 90° — поперёк; диапазон −90…90°.
    Возвращает (phi_deg, length_m); при ошибке (0.0, 0.0).
    """
    pts = contour.reshape(-1, 2).astype(np.float64)
    if len(pts) < 10:
        return 0.0, 0.0
    mean = pts.mean(axis=0)
    try:
        cov = np.cov((pts - mean).T)
        vals, vecs = np.linalg.eigh(cov)
        v = vecs[:, int(np.argmax(vals))]
    except Exception:
        return 0.0, 0.0
    half = 2.0 * math.sqrt(max(float(vals.max()), 1e-9))
    p1 = mean - v * half
    p2 = mean + v * half
    f1 = cfd.image_to_floor(p1, H)
    f2 = cfd.image_to_floor(p2, H)
    if f1 is None or f2 is None:
        return 0.0, 0.0
    r1 = to_robot(*f1)
    r2 = to_robot(*f2)
    dx, dz = r2[0] - r1[0], r2[1] - r1[1]
    phi = math.degrees(math.atan2(dx, dz))
    phi = (phi + 90.0) % 180.0 - 90.0
    return phi, math.hypot(dx, dz) / 100.0


class SonarVision(ColorFloorVision):
    """Только для жёсткого кольца Ø27. В лаборатории работают детекторы обода и дуг."""

    def process(self):
        last = self.cam.latest()
        if last is None:
            self._snapshot = None
            for stabilizer in self.stabilizers.values():
                stabilizer.miss()
            return VisionFrame(self.cam.clock(), [], [], False, False)
        t, frame, _ = last
        if t <= self._t:
            return None
        self._t = t
        try:
            if frame.shape[1::-1] != self.size:
                raise ValueError(f'Размер кадра {frame.shape[1::-1]}, калибровка {self.size}')
            work = cv2.remap(frame, *self.maps, cv2.INTER_LINEAR) if self.maps is not None else frame
            dc = self.cfg["detection"]
            rcfg = self.cfg["robot_frame"]
            to_robot = lambda a, b: cfd.to_robot_frame(a, b, rcfg)  # noqa: E731
            hsv = cfd.prepare_hsv(work, dc)
            obs, items = [], []
            for name, ranges in self.ranges.items():
                rus = COLOR_NAMES.get(name, name)
                if self.filter_rus is not None and rus not in self.filter_rus:
                    continue
                mask = cfd.mask_from_hsv(hsv, ranges, dc)
                target, note = cfd.find_target(mask, dc, self.hull)
                res = None
                if target is not None:
                    res = cfd.build_result(target, work.shape, self.H, self.hull, dc,
                                           rcfg, self.stabilizers[name], t)
                if res is None:
                    self.stabilizers[name].miss()
                elif res['filter_accepted']:
                    x_m, z_m = self.robot_point(res['x_cm'], res['y_cm'])
                    phi, length = tube_axis(target["contour"], self.H, to_robot)
                    if self.frames.calibrated:
                        phi = (phi + self.frames.arm_yaw_deg + 90) % 180 - 90
                    conf = 0.9 if res.get("stable") else 0.6
                    obs.append(near_obs(rus, x_m, z_m, phi, conf=conf,
                                        px=res["contact_px"], t=t, length=length))
                items.append((name, mask, target, res, note))
            # по договору ближайшая — первая
            obs.sort(key=lambda o: o.dist)
            self._snapshot = (t, work, items, obs)
            self.error = ''
            return VisionFrame(t, obs, [], True, False)
        except Exception as exc:
            self.error = str(exc)
            self._snapshot = None
            return VisionFrame(t, [], [], False, False)
