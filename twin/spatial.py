"""Object tracks in the odometry frame. IDs belong to observations, not the scene."""
from dataclasses import dataclass
import math


@dataclass
class Track:
    id: int
    point: tuple
    last: float
    hits: int = 1
    state: str = 'seen'
    attempts: int = 0
    retry_after: float = 0.
    kind: str = 'cube'
    local: tuple = (0.,0.)
    best: float = math.inf  # nearest observation, bounds the position error
    misses: int = 0         # consecutive frames without an object that should be in view

    def public(self):
        return dict(id=self.id, x=round(self.point[0], 4), y=round(self.point[1], 4),
                    hits=self.hits, state=self.state, last_seen=round(self.last, 3),
                    attempts=self.attempts, kind=self.kind)


class SpatialMemory:
    def __init__(self):
        self.items = []
        self.pending = []
        self.collected = []
        self.frame = -math.inf
        self.count = 0

    def update(self, frame, pose, detections, visible=None):
        """One-to-one associations per frame, requiring two distinct frames.

        `visible(point)` tells whether an object there must be in the picture.
        A record that stays empty in plain view is dropped. The object was
        moved, and a phantom would block routes and waste approaches.
        """
        if frame <= self.frame:
            return
        self.frame = frame
        x, y, yaw = pose
        # The two cameras are fused in chassis coordinates before tracking.
        local = [(r*math.cos(a),r*math.sin(a)) for a,r,_ in detections]
        self.pending = [p for p in self.pending if frame - p.last < .65]
        previous = self.items + self.pending
        points = [(x + r*math.cos(yaw+a), y + r*math.sin(yaw+a)) for a,r,_ in detections]
        pairs = []
        for i,point in enumerate(points):
            for j,track in enumerate(previous):
                if track.kind != detections[i][2]:
                    continue
                # Allow for odometry drift when revisiting a long-hidden object.
                drift = min(.09, .004*(frame-track.last)) if track.state != 'collected' else 0.
                gate = min(.26, .115 + detections[i][1]*.055 + drift)
                separation = math.dist(track.point,point)
                if separation <= gate:
                    pairs.append((separation,i,j))
        # Assign the closest matches first, irrespective of camera range order.
        used, matched = set(), set()
        for _,i,j in sorted(pairs):
            if i in used or j in matched:
                continue
            used.add(i)
            matched.add(j)
            match = previous[j]
            if match.state == 'collected':
                continue
            point, distance = points[i], detections[i][1]
            match.local = local[i]
            match.best, match.misses = min(match.best, distance), 0
            if not match.id:
                self.pending.remove(match)
                self.count = max(self.count, len(self.items))+1
                match.id = self.count
                self.items.append(match)
            # Recent close observations beat a distant, oblique first sighting.
            gain = .74 if distance < .55 else .45 if distance < 1. else .27
            match.point = tuple(a + gain*(b-a) for a,b in zip(match.point,point))
            match.hits += 1
            match.last = frame
            if match.state == 'deferred' and match.attempts < 3 and frame >= match.retry_after:
                match.state = 'seen'
        self.pending.extend(Track(0,p,frame,kind=detections[i][2],local=local[i],best=detections[i][1])
                            for i,p in enumerate(points) if i not in used)
        if visible:
            for item in self.items:
                if item.last != frame and item.state in ('seen','deferred'):
                    item.misses = item.misses+1 if visible(item.point) else 0
            self.items = [item for item in self.items if item.misses < 8]

    def defer(self, track, t):
        track.attempts += 1
        track.retry_after = t + 5 * track.attempts
        track.state = 'deferred'

    def confirm(self, track):
        if track.state != 'pickup':
            raise ValueError('Нет активного подбора')
        track.state = 'collected'
        self.collected.append(track.id)
        self.pending.clear()
