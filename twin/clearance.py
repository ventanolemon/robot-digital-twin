"""Swept footprint of the lower chassis against remembered objects.

Payload rings are 20 mm high and pass below the sonars, so protection cannot
stop the rover before a wheel catches one. The navigator therefore checks each
pivot and each straight step against its own memory of observed objects,
mapped obstacles and the border of the work area. No scene data is used here.
"""
import math

# Outline of tyres and motors, metres from the chassis origin.
REAR, FRONT, SIDE = -.141, .141, .109
# A skid-steer pivot turns about a point ahead of the origin, see stands.driving_scene.
PIVOT = .065
STEP = .05
# Radii of the known payload types, the same nominal sizes the detector fits.
RADII = dict(flex=.039, oval=.041, ring=.0475, cube=.051)


def outline_gap(x, y):
    """Signed distance from a point in chassis axes to the wheel outline."""
    dx, dy = max(REAR-x, x-FRONT), abs(y)-SIDE
    if dx <= 0 and dy <= 0:
        return max(dx, dy)
    return math.hypot(max(dx, 0.), max(dy, 0.))


def local(pose, point):
    x, y, yaw = pose
    dx, dy = point[0]-x, point[1]-y
    c, s = math.cos(yaw), math.sin(yaw)
    return dx*c + dy*s, dy*c - dx*s


def moved(pose, forward=0., turn=0.):
    """Pose after a straight step, then a pivot about the skid-steer centre."""
    x, y, yaw = pose
    x, y = x + forward*math.cos(yaw), y + forward*math.sin(yaw)
    px, py = x + PIVOT*math.cos(yaw), y + PIVOT*math.sin(yaw)
    yaw += turn
    return px - PIVOT*math.cos(yaw), py - PIVOT*math.sin(yaw), yaw


def _caught(near, before):
    """Contact margin crossed while getting closer. Moving away is always allowed."""
    return near < 0. and near < before - 1e-6


def pivot_room(pose, turn, hazards, area=None):
    """Angle that can be turned towards `turn` before something is caught.

    `hazards` are (point, radius) with the position uncertainty included.
    Returns |turn| if the whole pivot is free.
    """
    total = abs(turn)
    sign = math.copysign(1., turn)
    near = []
    for point, r in hazards:
        x, y = local(pose, point)
        # Only things within the circle swept by the rear corners matter.
        if math.hypot(x-PIVOT, y) < math.hypot(REAR-PIVOT, SIDE) + r:
            near.append([x-PIVOT, y, r, outline_gap(x, y)-r])
    wall = area and area.gap(pose[0] + PIVOT*math.cos(pose[2]),
                             pose[1] + PIVOT*math.sin(pose[2])) < .26
    border = corner_gap(pose, area) if wall else 0.
    if not near and not wall:
        return total
    n = max(1, math.ceil(total/STEP))
    for k in range(1, n+1):
        a = total*k/n
        c, s = math.cos(sign*a), math.sin(sign*a)
        for item in near:
            u, v, r, before = item
            # Rotating the rover by a rotates the object by -a in its axes.
            gap = outline_gap(u*c + v*s + PIVOT, v*c - u*s) - r
            if _caught(gap, before):
                return total*(k-1)/n
            item[3] = gap
        if wall:
            gap = corner_gap(moved(pose, turn=sign*a), area)
            if _caught(gap, border):
                return total*(k-1)/n
            border = gap
    return total


def corner_gap(pose, area):
    """Distance from the outermost wheel corner to the border, less 15 mm."""
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return min(area.gap(x + a*c - b*s, y + a*s + b*c)
               for a in (REAR, FRONT) for b in (-SIDE, SIDE)) - .015


def straight_room(pose, distance, hazards):
    """Distance that the wheels can travel ahead (or back if negative)."""
    total, sign = abs(distance), math.copysign(1., distance)
    near = []
    for point, r in hazards:
        x, y = local(pose, point)
        if abs(y) < SIDE + r:
            near.append([x, y, r, outline_gap(x, y)-r])
    n = max(1, math.ceil(total/.01))
    for k in range(1, n+1 if near else 1):
        for item in near:
            x, y, r, before = item
            gap = outline_gap(x - sign*total*k/n, y) - r
            if _caught(gap, before):
                return total*(k-1)/n
            item[3] = gap
    return total
