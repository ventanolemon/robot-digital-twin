"""Yellow 72 mm cubes seen by the level, forward-facing camera."""
import math

import cv2
import numpy as np


EDGE_M = .072


def cube_observation(image, fovy=40.):
    """Nearest visible cube as (left-positive bearing in rad, horizontal range in m).

    Input is BGR or the unannotated camera JPEG. Only pixels and the nominal
    cube size are used. Both horizontal edges must lie inside the image.
    """
    sightings = cube_observations(image, fovy)
    return sightings[0] if sightings else None


def cube_observations(image, fovy=40.):
    """All complete horizontal silhouettes, nearest first."""
    if isinstance(image, (bytes, bytearray, memoryview)):
        if not len(image):
            return []
        image = cv2.imdecode(np.frombuffer(image, np.uint8), cv2.IMREAD_COLOR)
    if image is None or image.ndim != 3 or image.shape[2] != 3 or not image.size:
        return []
    if not 0 < fovy < 180:
        raise ValueError('Invalid vertical field of view')
    rows, cols = image.shape[:2]
    f = rows / (2 * math.tan(math.radians(fovy) / 2))
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    # Broad mask keeps dark side faces. A tighter hue check inside each
    # silhouette excludes orange links and amber kerbs, even after JPEG.
    mask = cv2.inRange(hsv, (15, 70, 23), (24, 255, 255))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
    candidates = []
    for contour in cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]:
        x, y, w, h = cv2.boundingRect(contour)
        if min(w, h) < 12 or x < 2 or x + w > cols - 2 or y < 2:
            continue
        cut = y + h >= rows - 1
        if not .74 <= w / h <= (2.8 if cut else 1.7) or cv2.contourArea(contour) < .64*w*h:
            continue
        core = hsv[y+h//5:y+h-h//5, x+w//5:x+w-w//5]
        yellow = cv2.inRange(core, (18, 70, 23), (23, 255, 255))
        if cv2.countNonZero(yellow) < .72 * yellow.size:
            continue

        left = math.atan((cols/2 - x) / f)
        right = math.atan((cols/2 - x - w) / f)
        bearing = (left + right) / 2
        if cut:
            # A close cube extends below the view. Use its angular span.
            if w < cols/4:
                continue
            distance = EDGE_M / (2 * math.tan((left-right)/2)) + EDGE_M/2
        else:
            # JPEG colour bleed can enlarge a distant silhouette by several
            # pixels. Count rows with strong colour across enough of the face
            # to exclude this fringe and oblique corners.
            chroma = np.ptp(image[y:y+h, x:x+w], axis=2)
            strong = (chroma >= .4 * np.percentile(chroma, 75)) & (mask[y:y+h, x:x+w] != 0)
            height = np.count_nonzero(strong.sum(axis=1) > .3*w)
            if height < 12:
                continue
            # The top and bottom silhouette lie on the far and near faces.
            # Project them at depths z + edge/2 and z - edge/2 respectively.
            depth = EDGE_M * (f + y + h/2 - rows/2) / height
            distance = depth / math.cos(bearing)
        candidates.append((bearing, distance))
    return sorted(candidates, key=lambda pair: pair[1])
