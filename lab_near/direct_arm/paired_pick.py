"""Measured near-camera plan -> paired frames. No serial discovery or autostart.

The angle table belongs to one measured camera/arm mount. A second calibration
maps these same joint coordinates to pulses and expected feedback. Neither
simulation angles nor bare pixel coordinates are accepted as a target.
"""

from dataclasses import dataclass
from math import isfinite
from pathlib import Path
import json
import time

from lab_near.pick_control import Lock, Table, axis, from_vision, paired_route, valid_pose
from . import grip


def interpolate(rows, value):
    for a, b in zip(rows, rows[1:]):
        if a[0] <= value <= b[0]:
            t = (value - a[0]) / (b[0] - a[0])
            return tuple(x + t*(y-x) for x, y in zip(a[1:], b[1:]))
    raise ValueError("Outside measured calibration")


def knots(rows, size):
    if (len(rows) < 2 or any(len(row) != size or not all(isfinite(v) for v in row)
                             for row in rows)
            or any(a[0] >= b[0] for a, b in zip(rows, rows[1:]))):
        raise ValueError("Invalid calibration points")
    return rows


@dataclass(frozen=True)
class Frame:
    phase: str
    pulses: tuple
    expected: tuple


class BenchPlan:
    """The bracket boundary is a measured minimum A1 for a given A0."""

    @classmethod
    def load(cls, path):
        return cls(json.loads(Path(path).read_text(encoding="utf-8")))

    def __init__(self, profile):
        if profile.get("source") != "measured":
            raise ValueError("Only measured bench profiles are accepted")
        self.table = Table(**profile["table"])
        elbows = [ch for ch in (8, 9) if f"CH{ch}" in profile]
        if len(elbows) != 1:
            raise ValueError("Provide exactly one measured elbow table, CH8 or CH9")
        self.elbow_channel = elbows[0]
        self.axes = [knots(profile[k], 3) for k in ("CH4", f"CH{self.elbow_channel}")]
        self.home = tuple(profile["home"])
        self.via = tuple(tuple(v) for v in profile["via"])
        self.boundary = knots(profile["min_A1_by_A0_mV"], 2)
        self.tol = tuple(profile["tolerance_mV"])
        self.opened = tuple(profile["open_A2_mV"])
        self.contact = tuple(profile["contact_A2_mV"])
        if (len(self.tol) != 2 or not all(isfinite(t) and t > 0 for t in self.tol)
                or len(self.opened) != 2 or len(self.contact) != 2
                or not 1400 <= self.opened[0] < self.opened[1] < self.contact[0]
                < self.contact[1] <= 3050):
            raise ValueError("Check the feedback calibration")
        elbow_min = 760 if self.elbow_channel == 9 else 976
        for rows, (lo, hi) in zip(self.axes, ((449, 1750), (elbow_min, 1980))):
            if (any(not lo <= us <= hi for _, us, _ in rows) or
                    any(a[1] >= b[1] or a[2] >= b[2] for a, b in zip(rows, rows[1:]))):
                raise ValueError("Expected increasing degrees, pulse and feedback")

    def clear(self, shoulder, elbow):
        minimum, = interpolate(self.boundary, shoulder)
        return elbow >= minimum

    def encode(self, phase, pose):
        if not valid_pose(pose):
            raise ValueError("Invalid bench pose")
        us, mv = zip(*(interpolate(rows, q) for rows, q in zip(self.axes, pose[:2])))
        return Frame(phase, tuple(map(round, us)), tuple(mv))

    def compile(self, point):
        """Use the existing camera table and an empirically cleared approach."""
        start = (*self.home, self.table.opened)
        waypoints = [('extend', (*v, self.table.opened)) for v in self.via]
        waypoints += self.table.plan(point)
        waypoints += [('lift', (*v, self.table.closed)) for v in reversed(self.via)]
        waypoints += [('home', (*self.home, self.table.closed))]
        result = [self.encode('start', start)]
        for (name, _), segment in zip(waypoints, paired_route(start, waypoints, step=1.0)):
            # The physical gripper closes by measured progress, not by angle.
            if name == 'close':
                result.append(self.encode(name, segment[-1]))
                continue
            for pose in segment:
                curr = self.encode(name, pose)
                self.check_segment(result[-1].expected, curr.expected)
                result.append(curr)
        return result

    def check_segment(self, previous, current):
        # Allow either joint to lead during a frame, including the entire
        # tracking tolerance. Test every kink of the measured boundary.
        lo = min(previous[0], current[0]) - self.tol[0]
        hi = max(previous[0], current[0]) + self.tol[0]
        elbow = min(previous[1], current[1]) - self.tol[1]
        xs = [lo, hi] + [x for x, _ in self.boundary if lo < x < hi]
        if not all(self.clear(x, elbow) for x in xs):
            raise ValueError("Path intersects the camera support envelope")


class PairedCycle:
    """One cycle on an injected PairSession. The operator supplies the port.

    observations() must be a nonblocking read of the latest detection from
    the running vision loop, in the calibrated shoulder frame. An OFF is
    not a brake. Tests under load require independent mechanical support.
    """

    def __init__(self, session, plan, observations):
        self.link, self.plan, self.observations = session, plan, observations

    @classmethod
    def from_camera(cls, session, plan, latest, frames, color):
        """Use the same v13 detections as near_pick. latest() reads an already
        processed frame from the producer, without running detection on USB time.
        """
        if not frames.calibrated:
            raise ValueError("Camera is not registered to the shoulder")

        def observations():
            frame = latest()
            if frame is None or not frames.calibrated:
                return -float("inf"), []
            return frame.t, from_vision(frame, frames, color)

        return cls(session, plan, observations)

    def confirm(self, point, after):
        stamp, candidates = self.observations()
        if not (stamp > after and 0 <= time.monotonic() - stamp <= .5 and
                any(self.plan.table.accepts(p) and p.distance(point) <= 4 and
                    abs(axis(p.phi-point.phi)) <= 8 for p in candidates)):
            raise RuntimeError("Target moved or lost")

    def cycle_frame(self, frame, jaw=None, until=None):
        start = time.monotonic()
        self.link.issue(*frame.pulses, jaw)
        deadline = start + .05
        if until is not None:
            deadline = min(deadline, until)
        self.link.collect(max(0, deadline - time.monotonic()))

    def tracking(self, frame):
        mv = self.link.feedback()
        if mv is None:
            raise RuntimeError("Missing feedback")
        if not self.plan.clear(*mv[:2]):
            raise RuntimeError("Mount clearance")
        return all(abs(x-y) <= t for x, y, t in zip(mv, frame.expected, self.plan.tol))

    def hold(self, frame, duration, jaw=None):
        until = time.monotonic() + duration
        while time.monotonic() < until:
            if not self.tracking(frame):
                raise RuntimeError("Arm moved during grip")
            self.cycle_frame(frame, jaw, until)

    def close(self, frame):
        initial = self.link.feedback(5)
        if initial is None or not self.plan.opened[0] <= initial[2] <= self.plan.opened[1]:
            raise RuntimeError("Check opening before grip")
        before = initial[2]
        previous = None
        for i in range(1, grip.MAX_STEPS+1):
            us, stop = grip.next_closure(before, previous)
            if stop:
                raise RuntimeError(stop)
            ms = grip.FIRST_MS if i == 1 else grip.BURST_MS
            self.hold(frame, ms/1000, us)
            # Leave both arm channels active while taking fresh jaw samples.
            self.hold(frame, .45)
            after = grip.settled([(t, v[2]) for _, t, v in self.link.scans])
            if after is None:
                raise RuntimeError("Unstable A2")
            reason = grip.closure_result(i, us, before, after)
            if reason:
                lo, hi = self.plan.contact
                if reason == "NO_PROGRESS" and lo <= after <= hi:
                    return
                raise RuntimeError("Grip not confirmed: " + reason)
            before, previous = after, us
        raise RuntimeError("Grip step limit")

    def acquire(self):
        gate = Lock(self.plan.table)
        end = time.monotonic() + 3.
        while time.monotonic() < end:
            stamp, candidates = self.observations()
            point = gate.observe(stamp, time.monotonic(), candidates)
            if point is not None:
                return point
            self.link.collect(.04)
        raise RuntimeError("No confirmed target: " + gate.reason)

    def run(self):
        try:
            self.link.begin()
            if self.link.elbow_channel != self.plan.elbow_channel:
                raise RuntimeError(f"CH{self.plan.elbow_channel} calibration does not match "
                                   f"CH{self.link.elbow_channel} firmware")
            self.link.collect(.45)
            point = self.acquire()
            route = self.plan.compile(point)
            if not self.tracking(route[0]):
                raise RuntimeError("Not in the measured observation pose")
            lo, hi = self.plan.opened
            if not lo <= self.link.feedback()[2] <= hi:
                raise RuntimeError("Gripper not open")
            prior = route[0]
            for frame in route[1:]:
                if frame.phase == 'close':
                    self.close(frame)
                else:
                    if frame.phase == 'descend' and prior.phase == 'hover':
                        reached = time.monotonic()
                        self.hold(prior, .28)
                        self.confirm(point, reached)
                    # Never advance the shoulder while the elbow lags. Check
                    # actual clearance at the next commanded shoulder position.
                    mv = self.link.feedback()
                    if mv is None or not self.plan.clear(frame.expected[0], mv[1]):
                        raise RuntimeError("Elbow not clear")
                    deadline = time.monotonic()+.45
                    while True:
                        self.cycle_frame(frame)
                        if self.tracking(frame):
                            break
                        if time.monotonic() >= deadline:
                            raise RuntimeError("Tracking stalled")
                prior = frame
            self.hold(prior, .25)
            final = self.link.feedback(5)
            lo, hi = self.plan.contact
            if final is None or not lo <= final[2] <= hi:
                raise RuntimeError("Gripper position changed on return")
        finally:
            self.link.off()
