"""Display the same camera frames used by the visual servo, without drawing on its inputs."""

import cv2
import numpy as np

from .corrugation import PATH
from .ring_navigation import RingDetector, red
from .object_vision import stand_overlay


def annotate(detector, image, label, obs, point=None, on_floor=True, shoulder_mm=131):
    mask = detector.mask(image)
    contours, _ = cv2.findContours(mask, cv2.RETR_LIST, cv2.CHAIN_APPROX_SIMPLE)
    edges = [p for p in contours if cv2.contourArea(p) >= 35]
    result = image.copy()
    cv2.drawContours(result, edges, -1, (32, 35, 30), 4, cv2.LINE_AA)
    cv2.drawContours(result, edges, -1, (255, 218, 20), 2, cv2.LINE_AA)
    if obs is None or not on_floor:
        return result, mask
    if label == 'far':
        if edges:
            x, y, w, h = cv2.boundingRect(max(edges, key=cv2.contourArea))
            cv2.rectangle(result, (x, y), (x + w - 1, y + h - 1), (255, 255, 255), 1)
        return result, mask

    # Back-project the fitted template. Only mark visible parts of the tube.
    def pixels(u, v):
        coords = np.float32(np.column_stack((u, v))).reshape(-1, 1, 2)
        return np.rint(cv2.perspectiveTransform(coords, detector.to_image)).astype(np.int32)

    a, b = detector.axes
    u, v = 120 - 1000 * obs.left, 340 - 1000 * obs.forward
    angle = np.linspace(0, 2 * np.pi, 121)
    line = pixels(u + a * np.cos(angle), v + b * np.sin(angle))
    if detector.flex:
        line = pixels(u - PATH[:, 1], v - PATH[:, 0])
    stroke = np.zeros_like(mask)
    cv2.polylines(stroke, [line], True, 255, 2, cv2.LINE_AA)
    result[(stroke > 0) & (mask > 0)] = 255
    # Yellow denotes an actual candidate. Do not invent a lock during replay.
    if point is not None:
        p = tuple(pixels(120 + point.x, 340 - shoulder_mm - point.y)[0, 0])
        if 0 <= p[1] < mask.shape[0] and 0 <= p[0] < mask.shape[1] and mask[p[1], p[0]]:
            for color, width in [((15, 20, 30), 6), ((0, 230, 255), 3)]:
                cv2.drawMarker(result, p, color, cv2.MARKER_CROSS, 28, width, cv2.LINE_AA)
    return result, mask


class CameraViews:
    def __init__(self, br, legacy_red=False):
        from .stack13 import Camera
        self.camera = Camera()
        self.stand = hasattr(br, 'object_kinds')
        self.grip_px = None
        if br.m.nmocap:
            self.camera.mocap_pos = br.d.mocap_pos
        self.detector = RingDetector(
            br.geo['cameras'], oval=getattr(br, 'oval', False), flex=getattr(br, 'flex', False)
        )
        if legacy_red:
            self.detector.mask = red
        self.frame = 0
        self.images = {}
        self.last_t = None

    def capture(self, br, point=None, on_floor=True, candidate=None, *, target=None):
        observations = {}
        images = {}
        grip_px = None
        for name in ('near', 'far'):
            raw = self.camera._render(br.m, br.d.qpos, 'cam_' + name, self.detector.size)
            # The controller sees only the original JPEG, never its annotation.
            ok, encoded = cv2.imencode('.jpg', raw, [cv2.IMWRITE_JPEG_QUALITY, 88])
            if not ok:
                raise RuntimeError('Не удалось сохранить кадр камеры')
            images[name] = encoded.tobytes()
            if self.stand:
                frame = cv2.imdecode(encoded, cv2.IMREAD_COLOR)
                overlay, mask, px = stand_overlay(frame, name, show_grip=on_floor, target=target)
                if name == 'near':
                    grip_px = px
            else:
                obs = self.detector.near(raw) if name == 'near' else self.detector.far(raw)
                observations[name] = obs
                if name == 'near' and candidate and point is None and on_floor:
                    point = candidate(obs)
                overlay, mask = annotate(
                    self.detector, raw, name, obs, point, on_floor, 1000 * br.geo['arm']['base']['pos'][0]
                )
            for suffix, img in [('-overlay', overlay), ('-mask', mask)]:
                ok, data = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 88])
                if ok:
                    images[name + suffix] = data.tobytes()
        self.grip_px = grip_px
        self.images = images
        self.frame += 1
        self.last_t = br.t
        return observations.get('near') or observations.get('far')

    def close(self):
        self.camera.close()
