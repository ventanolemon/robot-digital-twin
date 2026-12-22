"""Work area of a stand, pose correction from its walls and a rear fence.

The operator knows the size of the rectangular site and the start pose. These
are the only prior facts used here. Partitions, cubes, payloads and the true
pose of the rover stay hidden. All lengths are metres in the map frame, where
the rover starts at (0, 0) looking down +X.
"""
from collections import deque
from dataclasses import dataclass
import math

import numpy as np

from .sonars import NO_ECHO_MM, WINDOWS

# Acoustic faces and the axes of the three beams used by sonars.measure.
FAN = math.radians(8)
BEAMS = tuple((x*.001 + .009*math.cos(math.radians(a)),
               y*.001 + .009*math.sin(math.radians(a)), math.radians(a))
              for x, y, a in WINDOWS.values())
# Rear corners of the tyres, from wheel centres, radius and width in geometry.json.
REAR, HALF_WIDTH = .140, .1075


@dataclass(frozen=True)
class WorkArea:
    left: float
    right: float
    bottom: float
    top: float

    @classmethod
    def around(cls, room, start=(0., 0.)):
        """Move room bounds (x_min, x_max, y_min, y_max) to the start pose."""
        x, y = start
        return cls(room[0]-x, room[1]-x, room[2]-y, room[3]-y)

    @property
    def bounds(self):
        return self.left, self.right, self.bottom, self.top

    def gap(self, x, y):
        """Distance to the nearest side. Negative outside."""
        return min(x-self.left, self.right-x, y-self.bottom, self.top-y)

    def clamp(self, x, y):
        return min(self.right, max(self.left, x)), min(self.top, max(self.bottom, y))

    def reach(self, x, y, angle):
        """Distance along a ray from an inside point to the border."""
        c, s = math.cos(angle), math.sin(angle)
        tx = ((self.right if c > 0 else self.left)-x)/c if abs(c) > 1e-9 else math.inf
        ty = ((self.top if s > 0 else self.bottom)-y)/s if abs(s) > 1e-9 else math.inf
        return max(0., min(tx, ty))


class Localizer:
    """Odometry plus a gated Kalman correction by echoes of the site walls.

    A reading that disagrees with the walls is an obstacle and is ignored.
    The covariance therefore decides how much drift can be recovered at once.
    """
    SIGMA = .025        # m, echo quantisation and wall roughness
    SHORT = .060        # m, a shorter echo may come from an object at the wall
    GATE = 2.5          # standard deviations of the innovation
    LIMIT = .22         # m, never pull the pose further than this per echo

    def __init__(self, area=None, pose=(0., 0., 0.)):
        self.area = area
        self.pose = tuple(map(float, pose))
        self.odom = None
        self.P = np.diag([.01**2, .01**2, .004**2])
        self.used = 0
        self.recent = deque(maxlen=110)   # (raw odometry, echoes) of the last 5.5 s
        self.jump = None                  # offset applied by the last global check
        self.wait = 0
        self.vote = None                  # candidate waiting for a second look

    def predict(self, odom, tilt=0.):
        if self.odom is None:
            self.odom = odom
            if self.area is None:
                self.pose = odom
            return
        x, y, yaw = self.pose
        dx, dy = odom[0]-self.odom[0], odom[1]-self.odom[1]
        turn = math.remainder(odom[2]-self.odom[2], math.tau)
        # The increment is measured in the drifting frame. Rotate it into the map.
        rotate = yaw - self.odom[2]
        c, s = math.cos(rotate), math.sin(rotate)
        dx, dy = c*dx - s*dy, s*dx + c*dy
        self.odom = odom
        self.pose = x+dx, y+dy, math.remainder(yaw+turn, math.tau)
        F = np.eye(3)
        F[0, 2], F[1, 2] = -dy, dx
        # Drift is systematic, so its variance grows with the distance covered,
        # not with its square per tick. A skid-steer rover also slides
        # sideways in a turn, and much more on a slope.
        travel, turned = math.hypot(dx, dy), abs(turn)
        slope = tilt > .05
        slide = travel*(.02 if slope else 6e-4) + turned*(6e-3 if slope else 2e-4)
        self.P = F @ self.P @ F.T + np.diag([slide, slide, 2e-5*turned + 2e-6*travel])

    def expected(self, pose, beam):
        """Shortest of the axis and both edges, like the simulated HC-SR04."""
        x, y, yaw = pose
        fx, fy, a = beam
        c, s = math.cos(yaw), math.sin(yaw)
        sx, sy = self.area.clamp(x + fx*c - fy*s, y + fx*s + fy*c)
        return min(self.area.reach(sx, sy, yaw+a+d) for d in (-FAN, 0., FAN))

    def correct(self, echoes):
        """Use only the echoes that a wall can explain."""
        self.used = 0
        if self.area is None:
            return
        for beam, mm in zip(BEAMS, echoes):
            if not 20 < mm < NO_ECHO_MM:
                continue
            distance = mm*.001
            pose = np.array(self.pose)
            expect = self.expected(pose, beam)
            error = distance-expect
            H = np.empty(3)
            for i, step in enumerate((1e-3, 1e-3, 1e-3)):
                ahead = pose.copy()
                ahead[i] += step
                behind = pose.copy()
                behind[i] -= step
                H[i] = (self.expected(ahead, beam)-self.expected(behind, beam))/(2*step)
            # The nearest wall changes abruptly at a corner. No local model there.
            if abs(H[2]) > 6.:
                continue
            sigma = self.SIGMA if error >= 0 else self.SHORT
            S = float(H @ self.P @ H) + sigma**2
            if abs(error) > min(self.LIMIT, self.GATE*math.sqrt(S)):
                continue
            K = self.P @ H / S
            pose = pose + K*error
            self.P = (np.eye(3)-np.outer(K, H)) @ self.P
            self.P = (self.P+self.P.T)/2
            self.pose = float(pose[0]), float(pose[1]), math.remainder(float(pose[2]), math.tau)
            self.used += 1

    def recover(self):
        """Search the whole site after a turn if the walls do not fit the pose.

        Wheels spinning on the edge of a ramp can carry the estimate further
        away than the gate allows. The gyro heading stays good, so only the
        position is searched, over echoes from most of a full turn.
        """
        self.jump = None
        self.wait = max(0, self.wait-1)
        if self.area is None or self.wait or len(self.recent) < 60:
            return
        yaws = [pose[2] for pose, _ in self.recent]
        swept = sum(abs(math.remainder(b-a, math.tau)) for a, b in zip(yaws, yaws[1:]))
        if swept < 4.:
            return
        self.wait = 40
        x0, y0, yaw0 = self.pose
        # Offsets come from raw odometry. The corrected poses would smear them.
        turn = yaw0-self.odom[2]
        ct, st = math.cos(turn), math.sin(turn)
        rows = []
        for p, echoes in self.recent:
            u, v, yaw = p[0]-self.odom[0], p[1]-self.odom[1], p[2]+turn
            u, v, c, s = ct*u - st*v, st*u + ct*v, math.cos(yaw), math.sin(yaw)
            rows += [(u + fx*c - fy*s, v + fx*s + fy*c, yaw+a, mm*.001)
                     for (fx, fy, a), mm in zip(BEAMS, echoes) if 20 < mm < NO_ECHO_MM]
        if len(rows) < 90:
            return
        dx, dy, angle, distance = np.array(rows).T
        l, r, b, t = self.area.bounds

        def score(x, y):
            sx, sy = np.add.outer(x, dx), np.add.outer(y, dy)
            reach = np.full(sx.shape, np.inf)
            for d in (-FAN, 0., FAN):
                c, s = np.cos(angle+d), np.sin(angle+d)
                with np.errstate(divide='ignore', invalid='ignore'):
                    tx = np.where(c > 0, r-sx, l-sx)/c
                    ty = np.where(s > 0, t-sy, b-sy)/s
                reach = np.minimum(reach, np.minimum(np.where(abs(c) > 1e-9, tx, np.inf),
                                                     np.where(abs(s) > 1e-9, ty, np.inf)))
            error = distance-reach
            # An obstacle shortens an echo. Nothing can make it longer than the wall.
            return np.exp(-.5*(error/.04)**2).mean(1) - .5*(error > .12).mean(1)

        gx, gy = np.meshgrid(np.arange(l+.12, r-.11, .05), np.arange(b+.12, t-.11, .05))
        gx, gy = gx.ravel(), gy.ravel()
        values = score(gx, gy)
        k = int(np.argmax(values))
        far = np.hypot(gx-gx[k], gy-gy[k]) > .30
        here = float(score(np.array([x0]), np.array([y0]))[0])
        best = float(values[k])
        clear = (math.dist((x0, y0), (gx[k], gy[k])) >= .15 and best >= .40 and best >= here+.20
                 and best >= 1.3*float(values[far].max()))   # two places may look alike
        previous, self.vote = self.vote, None
        if not clear:
            return
        # Compare candidates by offset, the rover may have moved in between.
        offset = float(gx[k])-x0, float(gy[k])-y0
        if previous is None or math.dist(previous, offset) > .15:
            self.vote, self.wait = offset, 15
            return
        self.jump = float(gx[k])-x0, float(gy[k])-y0
        self.pose = float(gx[k]), float(gy[k]), self.pose[2]
        self.P = np.diag([.05**2, .05**2, .02**2])
        self.recent.clear()

    def step(self, odom, echoes=None, tilt=0.):
        self.predict(tuple(map(float, odom)), tilt)
        self.jump = None
        if echoes is not None:
            self.correct(echoes)
            self.recent.append((self.odom, tuple(echoes)))
            self.recover()
        return self.pose


class Fence:
    """Speed limit near the border and a stop when the rover starts to climb.

    There is no rear sonar. Backing into a wall used to lift the rear wheels
    and drive the rover up the wall, out of its area.
    """
    MARGIN = .04          # m, distance kept behind the rear tyres
    # The steepest ramp is 9 degrees. A wheel on the edge of a step gives up to 27.
    TILT = math.sin(math.radians(35))
    LEVEL = math.sin(math.radians(20))

    def __init__(self, area, v_max):
        self.area, self.v_max = area, v_max
        self.reason = None
        self.climb = 0

    def rear_gap(self, pose):
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        return min(self.area.reach(*self.area.clamp(x - REAR*c - side*s, y - REAR*s + side*c),
                                   yaw+math.pi)
                   if self.area.gap(x - REAR*c - side*s, y - REAR*s + side*c) > 0 else 0.
                   for side in (-HALF_WIDTH, HALF_WIDTH))

    def limit(self, pose, up_x, mu, vl, vr):
        """Limit only the reverse component. A pivot away from a wall stays available."""
        self.reason = None
        # Nose up is positive. The rover can always drive down from where it climbed.
        if self.climb and abs(up_x) < self.LEVEL:
            self.climb = 0
        elif abs(up_x) > self.TILT:
            self.climb = -1 if up_x < 0 else 1
        forward, turn = (vl+vr)/2, (vr-vl)/2
        if self.climb and (forward or turn):
            # Allow only the direction that lowers the raised end.
            if forward*self.climb >= 0:
                self.reason = 'tilt'
                return 0., 0.
            turn = 0.
        if forward < 0:
            room = max(0., self.rear_gap(pose)-self.MARGIN)
            # Same friction-limited deceleration as the forward limiter.
            speed = math.sqrt(2*min(.95, .32*mu*9.81)*room)
            cap = 100*speed/self.v_max
            if -forward > cap:
                self.reason = 'rear'
                scale = cap / -forward
                # Keep the curvature of an arc until it becomes a pivot at the wall.
                turn = turn if room < .01 else turn*scale
                forward = -cap if cap > 4. else 0.
        return forward-turn, forward+turn
