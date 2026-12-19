"""One purple target pickup on a driving stand, after the navigator has stopped.

The 72 mm purple target cannot be grasped by the 50 mm jaws. A virtual
attachment on the moving tool lifts it vertically to a virtual handoff.
This models reach and timing, not load, friction or storage on the rover.
Only the mechanics here see the cube poses. No target is returned to navigation.
"""
import math

import numpy as np

from .sonars import MASK
from .stands import DRIVE_HOME


REACH = (115., 129., 140., 70.)
CLAMP = (*REACH[:3], 30.)
RAISE = (115., 90., 126., 30.)
RELEASE = (*RAISE[:3], 76.)
TOOL_RANGE = .045
LIFT = .075


def _ramp(start, stop, fraction):
    x = max(0., min(1., fraction))
    f = x*x*(3-2*x)
    return [a + (b-a)*f for a, b in zip(start, stop)]


def _target(br):
    """Require both alignment and an unobstructed corridor to a floor cube."""
    if 'cube' not in br.object_kinds:
        return None
    if math.hypot(*br.d.qvel[:2]) > .05 or abs(br.d.qvel[5]) > .2:
        return None
    body = br.d.body('chassis')
    yaw = math.atan2(body.xmat[3], body.xmat[0])
    forward = np.array([math.cos(yaw), math.sin(yaw)])
    left = np.array([-forward[1], forward[0]])
    centers = np.array([br.d.joint(f'target_{i}').qpos[:3] for i in range(br.n_targets)])
    rel = centers[:, :2] - body.xpos[:2]
    x, y = rel @ forward, rel @ left
    valid = (np.array(br.object_kinds, dtype=object) == 'cube') & (x >= .345) & (x <= .398) & (abs(y) <= .035)
    indices = np.flatnonzero(valid)
    if len(indices) != 1:
        return None
    i = int(indices[0])
    gid = br.m.geom(f'target_{i}_geom').id
    hit = np.empty(1, dtype=np.int32)
    # Cast at cube height so that a tall arm cannot take a cube through a
    # partition. The echo group includes walls and all the other cubes.
    for offset in (-.022, 0., .022):
        origin = np.array([*(body.xpos[:2] + offset*left), body.xpos[2]])
        ray = centers[i] - origin
        br.mujoco.mj_ray(br.m, br.d, origin, ray / np.linalg.norm(ray), MASK, 1, -1, hit)
        if hit[0] != gid:
            return None
    return i


class CubePickup:
    def __init__(self):
        self.index = self.start = self.attached = self.result = None

    def cancel(self, br):
        """Restore the cube to the floor unless the editor moved it."""
        if self.result is not None:
            return
        if self.attached is not None:
            joint = br.d.joint(f'target_{self.index}')
            if math.dist(joint.qpos[:3], self.position) < .006:
                joint.qpos[:] = self.original
                joint.qvel[:] = 0.
                br.mujoco.mj_forward(br.m, br.d)
        self.result = 'failed'

    def tick(self, br):
        """Return (servo commands, None | 'ok' | 'failed') on each simulation step."""
        if self.result is not None:
            return None, self.result
        if self.start is None:
            self.index = _target(br)
            if self.index is None:
                self.cancel(br)
                return None, self.result
            self.start = br.t
            self.original = br.d.joint(f'target_{self.index}').qpos.copy()
            self.position = self.original[:3].copy()
        t = br.t - self.start
        joint = br.d.joint(f'target_{self.index}')
        cube = joint.qpos[:3]
        if t > 2.80 or math.dist(cube, self.position) > .006:
            self.cancel(br)
            return DRIVE_HOME.copy(), self.result
        if t < 1.0:
            return _ramp(DRIVE_HOME, REACH, t/.8), None
        tip = br.d.site('grip_tip').xpos
        h = .036
        if self.attached is None:
            # Distance to the nearest point on the square top face, in world axes.
            xy = np.maximum(abs(tip[:2] - cube[:2]) - h, 0.)
            dz = tip[2] - cube[2] - h
            if (t < 1.35 or br.jaw_gap() > .014 or dz < 0 or
                    math.hypot(*xy, dz) > TOOL_RANGE or _target(br) != self.index):
                if t > 1.65:
                    self.cancel(br)
                    return DRIVE_HOME.copy(), self.result
                return _ramp(REACH, CLAMP, (t-1.)/.25), None
            self.attached, self.anchor = br.t, tip.copy()

        # A vertical guide keeps the footprint clear of neighbouring blocks.
        # The lift comes from measured arm travel, never elapsed time alone.
        elapsed = br.t - self.attached
        if math.dist(tip[:2], self.anchor[:2]) > .022:
            self.cancel(br)
            return DRIVE_HOME.copy(), self.result
        travel = max(0., tip[2] - self.anchor[2])
        self.position[2] = self.original[2] + travel
        joint.qpos[:] = self.original
        cube[:] = self.position
        joint.qvel[:] = 0.
        if elapsed < .66:
            return _ramp(CLAMP, RAISE, elapsed/.56), None
        if travel < LIFT:
            self.cancel(br)
            return DRIVE_HOME.copy(), self.result
        if elapsed < .88 or br.jaw_gap() < .016:
            return _ramp(RAISE, RELEASE, (elapsed-.66)/.15), None
        self.result = 'ok'
        return DRIVE_HOME.copy(), self.result
