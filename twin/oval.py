"""Preformed oval for the simulator. Dimensions and contact coefficients are trial values."""

import numpy as np

from lab_near.pick_control import valid_pose

OVAL = {
    'kind': 'ring',
    'ring_radius': 0.031,
    'ring_minor': 0.014,
    'tube_radius': 0.010,
    'mass': 0.020,
    'segments': 24,
    'soft': (0.010, 0.85, 0.95, 0.002),
    'rgba': '0.90 0.015 0.035 1',
    'friction': '1.3 0.005 0.001',
}


def materials(br):
    # Distinguish rubber on grip pads from rubber sliding on smooth plastic.
    # Retain the actual collision walls and bottom of the stock reservoir.
    m = br.m
    m.geom_condim[m.geom_bodyid == m.body('target_0').id] = 6
    bin_materials(br)


def bin_materials(br):
    # Same plastic contact surfaces in the lab and on the driving stands.
    m = br.m
    for name in ('bottom', 'wall_f', 'wall_b', 'wall_l', 'wall_r'):
        g = m.geom('reservoir_' + name).id
        m.geom_priority[g] = 1
        m.geom_solref[g] = [0.005, 1]
        m.geom_solimp[g, :3] = [0.95, 0.99, 0.001]
        m.geom_friction[g] = [0.35, 0.0003, 0.0001]
        m.geom_condim[g] = 3


def in_bin(br):
    """Independent scoring after release, in the moving chassis frame."""
    m, d = br.m, br.d
    target = m.body('target_0').id
    ids = br.sections if br.flex else np.flatnonzero(m.geom_bodyid == target)
    contacts = {int(i) for pair in d.contact.geom if any(g in ids for g in pair) for i in pair}
    if m.geom('reservoir_bottom').id not in contacts:
        return False
    if any(m.geom('jaw_' + side + '_geom').id in contacts for side in 'lr'):
        return False
    base = d.body('chassis')
    half = d.geom_xmat[ids, 2::3] * m.geom_size[ids, 1:2]
    ends = np.vstack((d.geom_xpos[ids] + half, d.geom_xpos[ids] - half))
    ends = (ends - base.xpos) @ base.xmat.reshape(3, 3)
    radius = m.geom_size[ids[0], 0]
    bottom = m.geom('reservoir_bottom')
    lo, hi = [], []
    for axis, names in enumerate((('b', 'f'), ('r', 'l'))):
        a, b = [m.geom('reservoir_wall_' + side) for side in names]
        lo.append(a.pos[axis] + a.size[axis])
        hi.append(b.pos[axis] - b.size[axis])
    lo.append(bottom.pos[2] + bottom.size[2])
    hi.append(a.pos[2] + a.size[2])
    # Up to 0.5 mm of numerical compression at a contact surface.
    if br.flex:
        velocities = np.empty((len(ids), 6))
        for idx, g in enumerate(ids):
            br.mujoco.mj_objectVelocity(m, d, br.mujoco.mjtObj.mjOBJ_GEOM, int(g), velocities[idx], 0)
        if np.max(np.linalg.norm(velocities[:, 3:], axis=1)) > 0.025:
            return False
    return bool(
        np.all(ends.min(0) - radius >= np.array(lo) - 0.0005)
        and np.all(ends.max(0) + radius <= np.array(hi) + 0.0005)
        and np.linalg.norm(br.body_vel('target_0')) < 0.025
    )


def turn(br, goal):
    # The simulator exposes the shaft angle of the continuous-rotation servo.
    # This is not a hardware encoder on the physical robot.
    measured = br.tw.servos[0].angle - 90
    return round(max(40, min(180, 115 + 5 * (goal - measured))))


class Transfer:
    """20 Hz simulated pickup-to-bin motion. No object position feedback."""

    def __init__(self, pose, side, feedback=None, *, before_withdraw=()):
        closed = 72  # Increase grip gradually as the arm rises above the chassis.
        self.feedback = feedback
        self.open_delay = 0
        self.start = pose
        self.plan = [
            ('Подъём над бортом', 32, (45, 80, closed), 0),
            ('Поворот к контейнеру', 65, (45, 80, closed), 173 * side),
            ('Центрирование', 13, (36, 55, 88), 171 * side),
            ('Разжим над контейнером', 12, (36, 55, 108), 171 * side),
            *before_withdraw,
            ('Отвод руки', 25, (45, 80, 124), 172 * side),
            ('Возврат руки', 66, (45, 80, 124), 0),
            ('Обзор', 26, (90, 90, 124), 0),
        ]
        self.i = self.k = self.samples = 0
        self.settled = True

    def advance(self, br):
        phase, count, goal, yaw = self.plan[self.i]
        self.k += 1
        fraction = min(1.0, self.k / max(1, count - 5))
        pose = tuple(round(a + fraction * (b - a)) for a, b in zip(self.start, goal))
        if phase == 'Центрирование':
            # Keep the calibrated 6 + 7 tick schedule. With arm feedback,
            # let the shoulder and elbow finish their ramp independently of
            # the jaws. Use the same feedback tolerance as Pick.tick.
            opening = self.k - self.open_delay - 6
            if opening == 1 and self.feedback is not None:
                measured = self.feedback()
                if measured is None or not valid_pose(measured, 3):
                    self.k -= 1
                    raise ValueError('Нет обратной связи перед разжимом')
                if max(abs(a-b) for a, b in zip(measured[:2], goal[:2])) > 4:
                    self.open_delay += 1
                    opening = 0
            aperture = round(self.start[2] + (goal[2] - self.start[2]) * max(0.0, opening / 7))
            pose = (*pose[:2], aperture)
            if opening > 0:
                phase = 'Разжим над контейнером'
            count += self.open_delay
        if self.k >= count:
            self.i += 1
            self.start, self.k = goal, 0
        return phase, pose, turn(br, yaw)
