"""One stationary near-camera pick. All positions are in the shoulder frame, mm.

No camera, serial or simulator dependencies. An output is a CH4/8/6 reference.
No output means stop the actuator session, never replay the preceding setpoint.
"""
from dataclasses import dataclass
import math
from statistics import median

LIMITS = ((13, 167), (13, 167), (26, 124))


@dataclass(frozen=True)
class Point:
    x: float  # right
    y: float  # forward
    phi: float = 0.0  # tangent relative to the arm, modulo 180 degrees

    def distance(self, other):
        return math.hypot(self.x - other.x, self.y - other.y)


def axis(deg):
    return (deg + 90) % 180 - 90


def from_vision(frame, frames, color):
    """Keep only visible rim candidates. Never use the centre of a fitted circle."""
    if not frame.near_ok:
        return []
    matches = [q for q in frame.near if q.color == color and q.conf >= .7 and
               getattr(q, 'curved', False) and getattr(q, 'ring', None) is not None]
    if len(matches) != 1:
        return []
    q = matches[0]
    if q.t != frame.t:
        return []
    cx, cz, radius = q.ring
    points = []
    for x, z, phi, *_ in getattr(q, 'cands', ()):
        if not .65 * radius <= math.hypot(x - cx, z - cz) <= 1.35 * radius or radius <= 0:
            continue
        if frames.calibrated:
            forward, right = frames.robot_to_arm(x, z)
            p = Point(right * 10, forward * 10, axis(phi - frames.arm_yaw_deg))
        else:
            # The detector's fallback is the sheet frame. Preview only.
            p = Point(x * 1000, z * 1000, axis(phi))
        if all(math.isfinite(v) for v in (p.x, p.y, p.phi)):
            points.append(p)
    return points


def valid_pose(pose, margin=0):
    return len(pose) == 3 and all(isinstance(v, (int, float)) and lo-margin <= v <= hi+margin
                                  for v, (lo, hi) in zip(pose, LIMITS))


def preferred(points):
    """Prefer a longitudinal tangent even when the ring needs lateral alignment."""
    return min(points, key=lambda p: (abs(p.phi) > 12, abs(p.x) + .18*abs(p.phi)),
               default=None)


class Table:
    """Rows are [Y, hover4, hover8, pick4, pick8]. X is a reachability constraint."""
    def __init__(self, rows, opened, closed, lift):
        if (len(rows) < 2 or not 26 <= closed < opened <= 124 or len(lift) != 2
                or not valid_pose([*lift, closed])):
            raise ValueError('invalid jaw or lift calibration')
        prev = 0
        for row in rows:
            if (len(row) != 5 or not prev < row[0] <= 300 or
                    not all(valid_pose([*pair, opened]) for pair in (row[1:3], row[3:]))):
                raise ValueError('invalid or unordered Y calibration')
            prev = row[0]
        self.rows, self.opened, self.closed, self.lift = rows, opened, closed, lift

    def accepts(self, p):
        return abs(p.x) <= 4 and abs(p.phi) <= 12 and self.rows[0][0] <= p.y <= self.rows[-1][0]

    def plan(self, p):
        if not self.accepts(p):
            raise ValueError('outside calibrated reach or tangent tolerance')
        for a, b in zip(self.rows, self.rows[1:]):
            if p.y <= b[0]:
                u = (p.y - a[0]) / (b[0] - a[0])
                h4, h8, q4, q8 = [round(x + u * (y - x)) for x, y in zip(a[1:], b[1:])]
                return [('hover', (h4, h8, self.opened)), ('descend', (q4, q8, self.opened)),
                        ('close', (q4, q8, self.closed)), ('lift', (*self.lift, self.closed))]


class Lock:
    """Require three different, recent and mutually consistent observations."""
    def __init__(self, table):
        self.table = table
        self.history = []
        self.last = -math.inf
        self.reason = 'waiting'

    def observe(self, stamp, now, points):
        if not (math.isfinite(stamp) and 0 <= now - stamp <= .5):
            self.history.clear()
            self.reason = 'stale_frame'
            return None
        if stamp <= self.last:
            return None
        if stamp - self.last > .5:
            self.history.clear()
        self.last = stamp
        allowed = [p for p in points if self.table.accepts(p)]
        if not allowed:
            self.history.clear()
            self.reason = 'out_of_reach' if points else 'no_rim'
            return None
        p = preferred(allowed)
        if any(p.distance(q) > 3 or abs(axis(p.phi - q.phi)) > 6 for q in self.history):
            self.history.clear()
        self.history = self.history[-2:] + [p]
        self.reason = 'confirming'
        if len(self.history) < 3:
            return None
        self.reason = 'locked'
        return Point(*(median(getattr(p, k) for p in self.history) for k in ('x', 'y', 'phi')))


class Pick:
    """One-shot 20 Hz reference generator. Timer and pose checks use measured feedback."""
    def __init__(self, table, point, start, now, *, feedback_gap=.065):
        if not valid_pose(start) or start[2] != table.opened or not math.isfinite(now):
            raise ValueError('start in a verified observation pose with open jaws')
        self.table, self.point = table, point
        self.plan = table.plan(point)
        self.ref = tuple(start)
        self.i = self.settled = 0
        self.start = self.last = now
        self.feedback_gap = feedback_gap
        self.behind = None
        self.progress = None
        self.error = ''

    @property
    def stage(self):
        if self.error:
            return 'abort'
        return self.plan[self.i][0] if self.i < len(self.plan) else 'done'

    def abort(self, reason):
        self.error = reason
        return None

    def tick(self, now, feedback, check=None):
        if self.stage in ('done', 'abort'):
            return None
        if not 0 < now - self.last <= self.feedback_gap or feedback is None or not valid_pose(feedback, 3):
            return self.abort('missing_or_invalid_feedback')
        dt, self.last = now - self.last, now
        name, goal = self.plan[self.i]
        if now - self.start > 5:
            return self.abort('timeout_' + name)
        lag = max(abs(x - y) for x, y in zip(feedback, self.ref))
        if lag > 9:
            return self.abort('tracking_error')
        if lag > 4 and self.behind is None:
            self.behind = now
        if lag <= 3:
            self.behind = None
        if self.behind is not None and now - self.behind >= .18:
            return self.abort('stall_' + name)
        # An immobile joint can halt the ramp while still within the tracking
        # tolerance. Check movement toward the goal even with small errors.
        if self.progress is None:
            self.progress = now, tuple(feedback)
        t0, prev = self.progress
        if now - t0 >= .4:
            for old, actual, desired, sent in zip(prev, feedback, goal, self.ref):
                if (abs(desired - actual) > 5 and abs(sent - actual) >= 2
                        and abs(desired - old) - abs(desired - actual) < .5):
                    return self.abort('no_progress_' + name)
            self.progress = now, tuple(feedback)
        if self.ref == goal:
            self.settled = self.settled + 1 if lag <= 4 else 0
            if self.settled >= 5:
                if name == 'hover':
                    # Require a new detection before committing to descent.
                    if check is None or not any(self.table.accepts(p) and
                            p.distance(self.point) <= 4 and abs(axis(p.phi-self.point.phi)) <= 8
                            for p in check()):
                        return self.abort('target_moved_or_lost')
                self.i += 1
                self.settled = 0
                self.progress = None
                self.start = now
            return self.ref
        # Keep the two arm axes synchronised on the way down. A repeated
        # target cannot move the timeout or make a frozen sensor look fresh.
        if lag <= 4:
            delta = [b - a for a, b in zip(self.ref, goal)]
            step = min(1., dt * 30 / max(map(abs, delta)))
            nxt = goal if step == 1 else tuple(a + step*d for a, d in zip(self.ref, delta))
            if max(abs(a - b) for a, b in zip(nxt, feedback)) <= 4:
                self.ref = nxt
            elif name == 'close' and goal[2] < self.ref[2]:
                # A compressed rim can leave less than a full 1.5° step
                # inside the 4° feedback window. Use the remaining travel
                # without relaxing the stall, timeout or settling checks.
                cmd = max(nxt[2], feedback[2] - 4.)
                if cmd < self.ref[2]:
                    self.ref = (*self.ref[:2], cmd)
        return self.ref
