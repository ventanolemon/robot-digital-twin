"""Colour-coded payloads on the driving stands. Only the two camera images are inputs."""
from functools import lru_cache
import math

import cv2
import numpy as np

from .corrugation import PATH, grasp_offset


# Camera extrinsics from model/geometry.json, in the chassis frame (+X forward, +Y left).
NEAR_X, NEAR_Z = .15078, .12017
FAR_X, FAR_Z = .150, .0905
# Approximate drop at the forward cameras after the driving suspension settles.
DROP = .0014
HUES = dict(flex=(173, 5), oval=(51, 75), ring=(153, 169), cube=(128, 145))


def _masks(image):
    if isinstance(image, (bytes, bytearray, memoryview)) and len(image):
        image = cv2.imdecode(np.frombuffer(image, np.uint8), cv2.IMREAD_COLOR)
    if not isinstance(image, np.ndarray) or image.ndim != 3 or image.shape[2] != 3 or not image.size:
        return
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    for kind, (a, b) in HUES.items():
        mask = cv2.inRange(hsv, (a, 95, 25), (b if b >= a else 179, 255, 255))
        if b < a:
            mask |= cv2.inRange(hsv, (0, 95, 25), (b, 255, 255))
        if cv2.countNonZero(mask) >= 40:
            yield kind, cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))


@lru_cache(maxsize=4)
def _rectify(h, w):
    # One millimetre per pixel in the tube's centre plane. The near camera
    # looks down at 45 degrees. Outside the frame we have no negative evidence.
    x, y = np.mgrid[100:460, 180:-180:-1].astype(np.float32) / 1000
    dx, dz = x - NEAR_X, NEAR_Z - DROP - .010
    f = h / (2 * math.tan(math.radians(22.5)))
    u = (w-1)/2 - math.sqrt(2)*f*y/(dx+dz)
    v = (h-1)/2 + f*(dz-dx)/(dx+dz)
    visible = np.float32((u >= 0) & (u < w) & (v >= 0) & (v < h))
    return cv2.convertMaps(u, v, cv2.CV_16SC2, nninterpolation=True)[0], visible


@lru_cache(maxsize=3)
def _templates(kind):
    # Sample possible rotations. The corrugation is slightly asymmetric.
    t = np.arange(72)*math.tau/72
    a, b = (31., 14.) if kind == 'oval' else (37.5, 37.5)
    points = PATH if kind == 'flex' else np.column_stack((a*np.cos(t), b*np.sin(t)))
    kernels = []
    for angle in range(0, 360 if kind == 'flex' else 180,
                       {'ring': 180, 'oval': 10, 'flex': 30}[kind]):
        c, s = math.cos(math.radians(angle)), math.sin(math.radians(angle))
        xy = np.rint(50 + points @ [[-s, c], [-c, -s]]).astype(np.int32)
        rim = np.zeros((101, 101), np.float32)
        cv2.polylines(rim, [xy], True, 1, 20)
        kernels.append((rim, xy - 50))
    return kernels


def _ring_fits(kind, mask):
    projection, visible = _rectify(*mask.shape)
    floor = cv2.remap(mask, projection, None, cv2.INTER_NEAREST)
    evidence = 2*np.float32(floor > 0) - visible
    for contour in cv2.findContours(floor, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]:
        x, y, w, h = cv2.boundingRect(contour)
        if min(w, h) < 12 or cv2.contourArea(contour) < 420:
            continue
        # Fit the rim including the central hole, even when half of it is
        # clipped at pickup. Limit the search to the observed component.
        cx, cy = x + w//2, y + h//2
        left, top = max(0, cx-81), max(0, cy-81)
        patch = evidence[top:cy+82, left:cx+82]
        if min(patch.shape) < 101:
            continue
        templates = _templates(kind)
        peak, (u, v), best = max(
            (*cv2.minMaxLoc(cv2.matchTemplate(patch, k, cv2.TM_CCORR))[1::2], i)
            for i, (k, _) in enumerate(templates))
        if peak >= 530:
            # Partial arcs expose the forward lip of the tube. The mask
            # centres about one millimetre ahead of the tube centreline.
            yield (150+top+v-1)/1000, (130-left-u)/1000, templates[best][1]


def _rings(kind, mask):
    for x, y, _ in _ring_fits(kind, mask):
        yield x, y


def _cube(mask):
    # At pickup distance the front cube face extends past the lower edge
    # of the far view. In the near view, locate its 72 mm bottom edge.
    h, w = mask.shape
    f = h / (2*math.tan(math.radians(22.5)))
    for contour in cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]:
        if cv2.contourArea(contour) < 400:
            continue
        pixels = cv2.approxPolyDP(contour, 2., True)[:, 0, :]
        u, v = pixels.T + .5
        down = (v-h/2)/f
        x = (NEAR_Z-DROP) * (1-down)/(1+down)
        y = (NEAR_Z-DROP) * math.sqrt(2)*(w/2-u)/(f*(1+down))
        edges = []
        for j in range(len(x)):
            if min(v[j-1], v[j]) < 3 or max(v[j-1], v[j]) < max(v)-3:
                continue
            dx, dy = x[j]-x[j-1], y[j]-y[j-1]
            length = math.hypot(dx, dy)
            if .056 < length < .087:
                a, b = (x[j]+x[j-1])/2, (y[j]+y[j-1])/2
                k = math.copysign(.036/length, a*dy-b*dx)
                edges.append((abs(length-.072), NEAR_X+a+k*dy, b-k*dx))
        if edges:
            yield min(edges)[1:]


def _distant(kind, mask):
    rows, cols = mask.shape
    f = rows / (2*math.tan(math.radians(20)))
    # Nominal horizon after drive suspension settles, about 0.35° nose down.
    horizon = rows/2 - f*math.tan(math.radians(.35))
    for contour in cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]:
        x, y, w, h = cv2.boundingRect(contour)
        if (x < 2 or x+w >= cols-1 or y <= rows/2 or min(w, h) < 5 or
                cv2.contourArea(contour) < max(40, .32*w*h)):
            continue
        slope = (cols/2 - x - w/2)/f
        clipped = y+h >= rows-1
        if kind == 'cube':
            # Use the ground contact rather than a top edge hidden by the mount.
            if not .5 <= w/h <= (2.6 if clipped else 1.9):
                continue
            depth = .036 + (.072*f/w if clipped else FAR_Z*f/(y+h-horizon))
        elif clipped:
            depth = (FAR_Z-.020)*f/(y-horizon) - {'flex': .027, 'oval': .031, 'ring': .0375}[kind]
        else:
            depth = (FAR_Z-.010)*f/(y+h/2-horizon)
            # At shallow angles a small pitch error changes the ground
            # intersection considerably. A round footprint also gives scale.
            if kind in ('flex', 'ring') and depth > .38:
                diameter = .070 if kind == 'flex' else .095
                size_depth = diameter*f/w * math.hypot(1., slope)
                if .65*depth < size_depth < 1.35*depth:
                    depth = (depth + size_depth)/2
        if .12 < depth < 3.5:
            yield FAR_X+depth, depth*slope


def object_observations(far, near=None):
    """(Left-positive bearing in radians, horizontal range in metres, kind).

    Both coordinates are relative to the chassis origin. Use raw JPEG or BGR
    frames. The floor projection assumes a locally level support surface.
    """
    points = []
    for kind, mask in _masks(near):
        close = _cube(mask) if kind == 'cube' else _rings(kind, mask)
        points.extend((x, y, kind) for x, y in close)
    for kind, mask in _masks(far):
        for x, y in _distant(kind, mask):
            if not any(k == kind and math.hypot(a-x, b-y) < .085 for a, b, k in points):
                points.append((x, y, kind))
    return sorted(((math.atan2(y, x), math.hypot(x, y), k) for x, y, k in points),
                  key=lambda row: row[1])


def _near_pixels(shape, x, y, height=.010):
    """Inverse of _rectify. Local metres to near-camera column and row."""
    h, w = shape
    f = h / (2 * math.tan(math.radians(22.5)))
    dx, dz = x - NEAR_X, NEAR_Z - DROP - height
    u = (w-1)/2 - math.sqrt(2)*f*y/(dx+dz)
    v = (h-1)/2 + f*(dz-dx)/(dx+dz)
    return np.rint(np.stack((u, v), axis=-1)).astype(np.int32)


def stand_overlay(image, camera, *, show_grip=True, target=None):
    """Draw stand detections on a copy of a BGR frame.

    A yellow cross is a visible candidate, never a confirmation of pickup.
    target, if supplied, is a camera track (kind, forward, left) in metres.
    """
    if camera not in ('near', 'far'):
        raise ValueError('Expected near or far')
    overlay = image.copy()
    combined = np.zeros(image.shape[:2], np.uint8)
    candidates = []
    for kind, mask in _masks(image):
        combined |= mask
        contours, _ = cv2.findContours(mask, cv2.RETR_LIST, cv2.CHAIN_APPROX_SIMPLE)
        edges = [c for c in contours if cv2.contourArea(c) >= 35]
        for color, thickness in [((24, 28, 32), 4), ((255, 220, 16), 2)]:
            cv2.drawContours(overlay, edges, -1, color, thickness, cv2.LINE_AA)
        if camera != 'near' or not show_grip or (target and kind != target[0]):
            continue
        fits = ((x, y, None) for x, y in _cube(mask)) if kind == 'cube' else _ring_fits(kind, mask)
        for x, y, axis in fits:
            if axis is not None:
                # Project the rotated centreline, clipped by the observed colour.
                pixels = _near_pixels(mask.shape, x+axis[:, 1]/1000, y-axis[:, 0]/1000)
                stroke = np.zeros_like(mask)
                cv2.polylines(stroke, [pixels], True, 255, 2, cv2.LINE_AA)
                overlay[(stroke > 0) & (mask > 0)] = 255
                side = 1 if target or y >= 0 else -1
                px = _near_pixels(mask.shape, x, y-grasp_offset(kind, side))
            else:
                # The cube tool approaches the centre of the visible front face.
                px = _near_pixels(mask.shape, x-.036, y, .036)
            u, v = map(int, px)
            if not (0 <= u < mask.shape[1] and 0 <= v < mask.shape[0] and mask[v, u]):
                continue
            distance = math.hypot(x-target[1], y-target[2]) if target else math.hypot(x, y)
            if not target or distance < .085:
                candidates.append((distance, (u, v)))
    point = min(candidates)[1] if candidates else None
    if point is not None:
        for color, thickness in [((15, 20, 30), 6), ((0, 230, 255), 3)]:
            cv2.drawMarker(overlay, point, color, cv2.MARKER_CROSS, 30, thickness, cv2.LINE_AA)
    return overlay, combined, point
