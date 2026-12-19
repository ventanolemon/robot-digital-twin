"""Visual servo for the simulated rings. Coordinates are forward/left in metres."""

import math
from dataclasses import dataclass

import cv2
import numpy as np

from .corrugation import PATH, rim_offset


@dataclass(frozen=True)
class Observation:
    forward: float
    left: float
    camera: str
    clipped: bool = False


def green(image):
    return cv2.inRange(cv2.cvtColor(image, cv2.COLOR_BGR2HSV), (36, 85, 55), (85, 255, 255))


def red(image):
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    return cv2.inRange(hsv, (0, 125, 60), (5, 255, 255)) | cv2.inRange(hsv, (170, 125, 60), (179, 255, 255))


class RingDetector:
    """Project colour pixels onto the plane through the centreline of the tube."""

    def __init__(self, cameras, size=(480, 360), oval=False, flex=False):
        self.flex = flex
        self.oval = oval
        self.mask = red if oval else green
        self.axes = (14, 31) if oval else (37.5, 37.5)
        self.cameras = {c['name']: c for c in cameras}
        self.size = size
        # Rectified image: one pixel per mm, origin 340 mm forward and 120 mm left.
        w, h = size
        uv = np.float32([[0, 0], [w, 0], [w, h], [0, h]])
        xy = [self.project('cam_near', u, v) for u, v in uv]
        dst = np.float32([[120 - 1000 * y, 340 - 1000 * x] for x, y in xy])
        self.warp = cv2.getPerspectiveTransform(uv, dst)
        # Suppress chassis pixels, including the lower camera and front bracket.
        visible = np.zeros((h, w), np.uint8)
        visible[: round(h * 0.63)] = 1
        self.visible = cv2.warpPerspective(visible, self.warp, (240, 240), flags=cv2.INTER_NEAREST)
        i, j = np.mgrid[-50:51, -50:51]
        self.rim = np.float32(abs(np.hypot(i, j) - 37.5) <= 10)
        if oval:
            # Rasterise the actual capsule centreline at 1 mm/pixel.
            self.rim.fill(0)
            cv2.ellipse(self.rim, (50, 50), self.axes, 0, 0, 360, 1, 20)
        if flex:
            self.rim.fill(0)
            cv2.polylines(self.rim, [np.int32(np.rint(50 - PATH[:, ::-1]))], True, 1, 21)
        self.to_image = np.linalg.inv(self.warp)

    def project(self, name, u, v):
        cam = self.cameras[name]
        w, h = self.size
        focal = h / (2 * math.tan(math.radians(cam['fovy_deg'] / 2)))
        pitch = math.radians(-cam['pitch_deg'])
        c, s = math.cos(pitch), math.sin(pitch)
        down = (v + 0.5 - h / 2) / focal
        x, y, z = cam['pos']
        depth = (z - 0.010) / max(0.01, s + c * down)
        return x + depth * (c - s * down), y + depth * (w / 2 - u - 0.5) / focal

    def near(self, image):
        mask = self.mask(image)
        floor = cv2.warpPerspective(mask, self.warp, (240, 240), flags=cv2.INTER_NEAREST)
        floor = np.float32(floor > 0) * self.visible
        if floor.sum() < 650:
            return None
        # Maximise agreement with the visible part of the annulus. The hole and
        # the negative background evidence disambiguate heavily clipped arcs.
        score = cv2.matchTemplate(2 * floor - self.visible, self.rim, cv2.TM_CCORR)
        _, peak, _, (col, row) = cv2.minMaxLoc(score)
        if peak < 500:
            return None
        return Observation((290 - row) / 1000, (70 - col) / 1000, 'near', col in (0, 139, 140))

    def far(self, image):
        mask = self.mask(image)
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            return None
        blob = max(contours, key=cv2.contourArea)
        if cv2.contourArea(blob) < 35:
            return None
        x, y, w, h = cv2.boundingRect(blob)
        forward, left = self.project('cam_far', x + (w - 1) / 2, y + (h - 1) / 2)
        return Observation(forward, left, 'far', x < 2 or x + w >= self.size[0] - 1)


def yaw_command(angle, gyro):
    return max(-26, min(26, 1.25 * angle - 0.058 * gyro))


def approach_speed(error):
    return max(-6, min(24, 185 * error))


FLEX_TARGET = 0.202
OVAL_TOLERANCE = 0.004


def steer(obs, side, gyro, oval=False, flex=False, refine=False):
    """Drive beside the ring centre, putting a longitudinal arc under the jaws."""
    offset = rim_offset(side) if flex else side * (0.015 if oval else 0.038)
    angle = math.degrees(math.atan2(obs.left - offset, obs.forward))
    error = obs.forward - (FLEX_TARGET if flex else 0.199 if oval else 0.204)
    if obs.camera == 'near' and abs(error) < (OVAL_TOLERANCE if oval else 0.006) and abs(obs.left - offset) < 0.002:
        # У круглого кольца 6 мм запаса на торможение. Доводим оставшиеся
        # миллиметры до нулевой команды, пока обод целиком в ближнем кадре.
        if (refine or not oval) and not obs.clipped and error > 0:
            v = round(approach_speed(error))
            return v, v
        return 0, 0
    # Feed back yaw rate to brake the skid-steer chassis as it lines up.
    yaw = yaw_command(angle, gyro)
    speed = approach_speed(error)
    if obs.clipped or abs(angle) > 6 or (abs(error) < 0.026 and abs(angle) > 0.6):
        speed = 0
    return round(speed - yaw), round(speed + yaw)


class Navigator:
    """A bounded, turn-in-place search. No simulator state or world coordinates."""

    def __init__(self, oval=False, flex=False, refine=False):
        self.refine = refine and flex
        self.fine_approach = False
        self.oval = oval
        self.flex = flex
        self.phase = 'Осмотр'
        self.side = None
        self.sweep = 0.0
        self.misses = 0
        self.still = 0
        self.direction = 1

    def update(self, obs, gyro, distance_step, yaw_step):
        if obs is None:
            self.still = 0
            self.fine_approach = False
            self.misses += 1
            if self.misses == 1:
                self.phase = 'Проверка кадра'
                return 0, 0
            self.side = None
            self.sweep += self.direction * yaw_step
            if self.sweep >= 380:
                self.phase = 'Цель не найдена'
                return 0, 0
            self.phase = 'Поиск по кругу'
            return -22 * self.direction, 22 * self.direction
        self.misses = 0
        self.sweep = 0
        if self.side is None:
            self.side = 1 if obs.left >= 0 else -1
        self.direction = 1 if obs.left >= 0 else -1
        if self.refine and obs.camera == 'near' and not obs.clipped:
            # Compare in pixels (1 mm), so 206 - 202 is on the boundary,
            # not just inside it due to floating point subtraction. Finish
            # that approach at the existing rounded drive command. Inside
            # the band, let the wheels settle before correcting residuals.
            delta = round((obs.forward - FLEX_TARGET)*1000)
            if delta >= round(OVAL_TOLERANCE*1000):
                self.fine_approach = delta == round(OVAL_TOLERANCE*1000)
        else:
            self.fine_approach = False
        refine = self.refine and (self.fine_approach or self.still >= 3)
        vl, vr = steer(obs, self.side, gyro, self.oval, self.flex, refine)
        if not vl and not vr:
            self.still = self.still + 1 if abs(gyro) < 1.5 and abs(distance_step) < 0.0015 else 0
            self.phase = 'Проверка обода' if self.still >= 3 else 'Остановка'
        else:
            self.still = 0
            self.phase = 'Наведение' if vl + vr == 0 else ('Подъезд' if vl + vr > 0 else 'Отъезд')
        return vl, vr
