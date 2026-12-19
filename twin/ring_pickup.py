"""Stationary physical ring pickup on the driving stands.

Use the lab's calibrated poses for a measured rim point. MuJoCo contact
forces and height are used only to score a sustained lift of one payload.
No constraints or forces are added and no object state is written here.
"""
import math
from pathlib import Path

import numpy as np

from lab_near.near_pick import load_table
from lab_near.pick_control import Point

from .corrugation import rim_offset
from .oval import turn
from .stands import DRIVE_HOME


TABLE = Path(__file__).resolve().parents[1] / 'model' / 'sim13' / 'near_pick.json'
# Nominal forward range, side offset and CH6 calibration from Collection.
PROFILES = {'flex': (.202, .0214, 110, 79), 'oval': (.199, .014, 96, 75),
            'ring': (.204, .0375, 124, 70)}
# Start time and duration of the ramps, in simulation seconds. The intervals
# between ramps allow the servos to settle at the calibrated waypoint.
RAMPS = ((0., .80), (1.04, .55), (1.83, .40), (2.45, .40), (2.99, .70))


class RingPickup:
    def __init__(self, kind, forward=None, left=None):
        distance, offset, opened, closed = PROFILES[kind]
        self.kind = kind
        self.forward = distance if forward is None else forward
        self.left = offset if left is None else left
        self.table = load_table(TABLE, 'simulation_only')
        self.table.opened, self.table.closed = opened, closed
        self.start = self.index = self.result = None
        self.held = self.since = None

    def _plan(self, br):
        dx = self.forward - br.geo['arm']['base']['pos'][0]
        side = 1 if self.left >= 0 else -1
        offset = rim_offset(side) if self.kind == 'flex' else side * PROFILES[self.kind][1]
        dy = self.left - offset
        if not (.060 <= dx <= .092 and abs(dy) <= .010):
            return False
        # Small lateral errors are corrected about the shoulder, not the axle.
        self.yaw = math.degrees(math.atan2(dy, dx))
        distance = min(self.table.rows[-1][0], max(self.table.rows[0][0], 1000*math.hypot(dx, dy)))
        self.poses = [DRIVE_HOME[1:]] + [pose for _, pose in self.table.plan(Point(0., distance))]
        # Move the gripped rim clear of the underside of the sonar bracket
        # before lifting. The wider round loop passes the side transducer.
        reach = (153., 114.) if self.kind == 'ring' else (154., 108.)
        self.poses.insert(-1, (*reach, self.table.closed))
        self.pads = {br.m.geom('jaw_l_geom').id, br.m.geom('jaw_r_geom').id}
        self.roots = br.m.body_rootid[br.m.geom_bodyid]
        self.sections = {
            i: np.array([g for g in np.flatnonzero(self.roots == br.targets[i])
                         if br.m.geom(g).name.startswith(f'target_{i}_geom_')])
            for i, kind in enumerate(br.object_kinds) if kind == self.kind
        }
        return bool(self.sections)

    def _lifted(self, br):
        """Both loaded pads, one object, clear of its support, above the lab threshold."""
        pads = set()
        force = np.empty(6)
        root = None
        for j, contact in enumerate(br.d.contact):
            if contact.efc_address < 0:
                continue
            a, b = contact.geom
            if b in self.pads:
                a, b = b, a
            if a not in self.pads:
                continue
            br.mujoco.mj_contactForce(br.m, br.d, j, force)
            if force[0] <= 0:
                continue
            if root is not None and root != self.roots[b]:
                return None
            root = self.roots[b]
            pads.add(a)
        if pads != self.pads:
            return None
        for i, ids in self.sections.items():
            if br.targets[i] != root or br.object_kinds[i] != self.kind:
                continue
            # A road or step can be above world z=0. Compare with the vehicle
            # and reject any contact supporting the ring from outside the jaws.
            if br.d.geom_xpos[ids, 2].mean() - br.d.body('chassis').xpos[2] < .040:
                return None
            for contact in br.d.contact:
                a, b = contact.geom
                if self.roots[b] == root:
                    a, b = b, a
                if self.roots[a] == root and self.roots[b] != root and b not in self.pads:
                    return None
            return i
        return None

    def cancel(self, br):
        if self.result is None:
            self.result = 'failed'

    def tick(self, br):
        if self.result is not None:
            return None, self.result
        if self.start is None:
            if (math.hypot(*br.d.qvel[:2]) > .05 or abs(br.d.qvel[5]) > .20 or not self._plan(br)):
                self.cancel(br)
                return None, self.result
            self.start = br.t
        t = br.t - self.start
        if t < sum(RAMPS[-1]):
            for n in reversed(range(len(RAMPS))):
                start, duration = RAMPS[n]
                if t >= start:
                    break
            u = min(1., (t-start)/duration)
            f = u*u*(3-2*u)
            pose = [a + (b-a)*f for a, b in zip(self.poses[n], self.poses[n+1])]
            # During compression let the jaws centre on the tube.
            return [turn(br, self.yaw) if n == 0 else 115., *pose], None
        obj = self._lifted(br)
        if obj != self.held:
            self.held, self.since = obj, br.t
        if obj is not None and br.t - self.since >= .60 and abs(br.tw.servos[0].angle - 90) <= 1.5:
            self.index, self.result = obj, 'ok'
            return DRIVE_HOME.copy(), self.result
        if t >= 4.75:
            self.cancel(br)
            return DRIVE_HOME.copy(), self.result
        return [turn(br, 0.), *self.poses[-1]], None
