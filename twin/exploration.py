"""Local sonar mapping and visual search. No world poses or obstacle IDs.

An optional work area bounds the map, the plan and the pose correction. It is
given by the operator together with the start pose, see workspace.WorkArea.
"""
import math
from collections import deque

import numpy as np

from .clearance import SIDE
from .sonars import NO_ECHO_MM, WINDOWS
from .workspace import Localizer

CELL, N = .08, 70
HALF = CELL * N / 2
SENSORS = tuple((x*.001 + .009*math.cos(math.radians(a)),
                 y*.001 + .009*math.sin(math.radians(a)), math.radians(a))
                for x, y, a in WINDOWS.values())


class Explorer:
    """In the odometry frame, start at (0, 0) looking down +X."""
    def __init__(self, area=None, localizer=None):
        self.area = area
        # Editing obstacles clears the map but not the known position.
        self.localizer = localizer or Localizer(area)
        self.pose = self.localizer.pose
        axis = (np.arange(N)+.5)*CELL - HALF
        self.inside = np.ones((N, N), dtype=bool)
        self.cell_area = np.full((N, N), CELL**2)
        self.border = np.full((N, N), np.inf)
        if area:
            def overlap(low, high):
                return np.clip(np.minimum(axis+CELL/2, high) - np.maximum(axis-CELL/2, low), 0., CELL)
            # The cells that contain the walls belong to the map as well.
            half = CELL/2 + 1e-9
            self.inside = np.logical_and.outer((axis >= area.bottom-half) & (axis <= area.top+half),
                                               (axis >= area.left-half) & (axis <= area.right+half))
            self.cell_area = np.outer(overlap(area.bottom, area.top), overlap(area.left, area.right))
            self.border = np.minimum.outer(np.minimum(axis-area.bottom, area.top-axis),
                                           np.minimum(axis-area.left, area.right-axis))
        self.grid = np.zeros((N, N), dtype=np.int16)
        self.seen = np.zeros_like(self.grid, dtype=bool)
        self.visits = np.zeros_like(self.grid)
        self.path, self.target = [], None
        self.active = False
        self.phase = 'Ручное управление'
        self.next_update = 0.
        self.last_camera = None

    def start(self, t):
        self.active = True
        self.phase = 'Осмотр'
        self.start_t = self.last_seen = t
        self.path, self.target = [], None
        self.candidate = self.last_camera = None
        self.turn = 0.
        self.direction = 1
        self.next_update = t

    def stop(self, reason='Поиск остановлен'):
        self.active, self.phase, self.path = False, reason, []
        return 0., 0.

    @staticmethod
    def cell(x, y):
        return math.floor((y + HALF)/CELL), math.floor((x + HALF)/CELL)

    def locate(self, motion, echoes=None):
        """Pose in the map frame. Without a work area this is plain odometry."""
        up = getattr(motion, 'up', (0., 0., 1.))
        self.pose = self.localizer.step((motion.x, motion.y, motion.yaw), echoes,
                                        math.hypot(up[0], up[1]))
        if self.localizer.jump:
            self.relocated(self.localizer.jump)
        return self.pose

    def relocated(self, jump):
        """The map drawn from a wrong position is of no use. Start it again."""
        self.grid[:] = 0
        self.seen[:] = False
        self.visits[:] = 0
        self.path = []

    def observe(self, pose, echoes):
        self.pose = tuple(map(float, pose))
        x, y, yaw = self.pose
        i, j = self.cell(x, y)
        if not (2 <= i < N-2 and 2 <= j < N-2):
            return False
        self.visits[i,j] = min(30000, self.visits[i,j]+1)
        # The footprint is known free. Beyond it, only measured echoes
        # contribute evidence. Missing echo does not certify free space.
        near = np.zeros_like(self.inside)
        near[i-1:i+2,j-1:j+2] = True
        near &= self.inside
        self.grid[near] = -6
        self.seen[near] = True
        c, s = math.cos(yaw), math.sin(yaw)
        for (fx, fy, a), mm in zip(SENSORS, echoes):
            if not 0 < mm < NO_ECHO_MM:
                continue
            sx, sy = x + fx*c - fy*s, y + fx*s + fy*c
            r = mm*.001
            # The range is uncertain within the acoustic fan. Mark the
            # closest surface on the axis, not a fabricated full laser scan.
            dx, dy = math.cos(yaw+a), math.sin(yaw+a)
            hit = True
            if self.area:
                # Nothing can be observed behind the border. A slightly longer
                # echo is its wall seen with a pose error, not a new surface.
                edge = self.area.reach(*self.area.clamp(sx, sy), yaw+a)
                hit = r < edge + .25
                r = min(r, edge)
            end = self.cell(sx+dx*r, sy+dy*r)
            free = set()
            for step in range(int(max(0., r-.04)/(.5*CELL))):
                cell = self.cell(sx+dx*step*.5*CELL, sy+dy*step*.5*CELL)
                if not (0 <= cell[0] < N and 0 <= cell[1] < N):
                    break
                if cell != end:
                    free.add(cell)
            for cell in free:
                if not self.inside[cell]:
                    continue
                self.grid[cell] = max(-6, int(self.grid[cell])-1)
                self.seen[cell] = True
            if hit and 0 <= end[0] < N and 0 <= end[1] < N and self.inside[end]:
                self.grid[end] = min(6, int(self.grid[end])+4)
                self.seen[end] = True
        return True

    def hazards(self):
        """Remembered low objects as (point, radius). The base search has none."""
        return []

    def pivot_limits(self):
        """Angles to the left and to the right that the wheels can turn freely."""
        return math.pi, math.pi

    def passable(self, clearance):
        """Known free cells where the chassis centre fits, `clearance` in cells."""
        import cv2
        occupied = (self.grid > 0).astype(np.uint8)
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2*clearance+1,)*2)
        blocked = (cv2.dilate(occupied, kernel) > 0) | (self.border < .20)
        axis = (np.arange(N)+.5)*CELL - HALF
        for (x, y), r in self.hazards():
            blocked |= np.add.outer((axis-y)**2, (axis-x)**2) < (r+SIDE)**2
        free = (self.grid < 0) & ~blocked
        # After a pickup at a wall the rover itself stands inside this margin.
        # Let it leave through known free cells that hold no obstacle.
        i, j = self.cell(*self.pose[:2])
        near = np.zeros_like(free)
        near[max(0,i-2):i+3, max(0,j-2):j+3] = True
        free |= near & (self.grid < 0) & (self.border > .12) & (cv2.dilate(occupied, np.ones((3,3), np.uint8)) == 0)
        return free, blocked

    @staticmethod
    def centre(cell):
        return (cell[1]+.5)*CELL-HALF, (cell[0]+.5)*CELL-HALF

    def segment(self, a, b):
        """Cells under a straight leg, both ends included."""
        n = max(1, math.ceil(math.dist(a, b)/(.5*CELL)))
        return [self.cell(*(u+(v-u)*k/n for u, v in zip(a, b))) for k in range(n+1)]

    def shorten(self, route, free):
        """Replace the staircase of cells by the longest straight free legs."""
        result, here = [], self.pose[:2]
        k = 0
        while k < len(route):
            best = k
            for m in range(k+1, len(route)):
                if not all(free[c] for c in self.segment(here, route[m])[1:]):
                    break
                best = m
            here = route[best]
            result.append(here)
            k = best+1
        return result

    def length(self):
        points = [self.pose[:2], *self.path]
        return sum(math.dist(a, b) for a, b in zip(points, points[1:]))

    def path_blocked(self):
        """A new echo on any leg, not only at its end."""
        points = [self.pose[:2], *self.path]
        return any(self.grid[c] > 0 for a, b in zip(points, points[1:]) for c in self.segment(a, b)[1:])

    def reachable(self, start):
        """Cells not separated from the rover by mapped obstacles or the border."""
        import cv2
        region = ((self.grid <= 0) & self.inside).astype(np.uint8)
        region[start] = 1
        labels = cv2.connectedComponents(region, connectivity=4)[1]
        return labels == labels[start]

    def plan(self):
        """Breadth-first paths over known free cells, scored by new visibility."""
        import cv2
        x, y, yaw = self.pose
        start = self.cell(x, y)
        # 3 cells of clearance around measured obstacle cells.
        free, _ = self.passable(3)
        # Ground behind the border can never be seen and attracts nobody.
        dark = ~self.seen & self.inside & self.reachable(start)
        unknown = cv2.boxFilter(dark.astype(np.float32), -1, (9,9), normalize=False,
                                borderType=cv2.BORDER_CONSTANT)
        visits = cv2.boxFilter((self.visits > 0).astype(np.float32), -1, (7,7), normalize=False)
        limits = self.pivot_limits()
        q = deque([(start,0)])
        parent = {start:None}
        score, best = -math.inf, None
        while q:
            (i,j), steps = q.popleft()
            if steps >= 4 and unknown[i,j] >= 3 and not self.visits[i,j]:
                direction = math.atan2(i-start[0], j-start[1])
                error = math.remainder(direction-yaw, math.tau)
                merit = unknown[i,j] - 3*visits[i,j] - .55*steps + 4*math.cos(error)
                if not -limits[1] <= error <= limits[0]:
                    merit -= 40
                if merit > score:
                    score, best = merit, (i,j)
            for di, dj in ((0,1),(0,-1),(1,0),(-1,0)):
                n = (i+di, j+dj)
                if 2 <= n[0] < N-2 and 2 <= n[1] < N-2 and free[n] and n not in parent:
                    parent[n] = (i,j)
                    q.append((n, steps+1))
        route = []
        while best and best != start:
            route.append(self.centre(best))
            best = parent[best]
        self.path = self.shorten(route[::-1], free)

    def camera(self, t, jpeg, near=None):
        from .object_vision import object_observations
        observations = object_observations(jpeg, near)
        if not observations:
            self.candidate = None
            return
        bearing, distance, kind = observations[0]
        x, y, yaw = self.pose
        point = (x + distance*math.cos(yaw+bearing), y + distance*math.sin(yaw+bearing))
        if self.candidate and self.candidate[1] == kind and math.dist(point,self.candidate[0]) < .18:
            self.target = point
            self.last_seen = t
        self.candidate = (point,kind)

    def tick(self, t, motion, echoes, allowed, frame=None, jpeg=None, near=None):
        if t + 1e-8 < self.next_update:
            return None
        self.next_update = t+.05
        inside = self.observe(self.locate(motion, echoes), echoes)
        if not self.active:
            return None
        if not inside or t-self.start_t > 45:
            return self.stop('Исследование завершено')
        if not motion.valid:
            return (0., 0.) if t-self.start_t < .1 else self.stop('Нет одометрии')
        if jpeg is not None and frame != self.last_camera:
            self.camera(t, jpeg, near)
            self.last_camera = frame
        if self.last_camera is None or t-self.last_camera > .5:
            if t-self.start_t > .6:
                return self.stop('Нет свежего кадра')
            return 0., 0.
        x, y, yaw = self.pose
        if self.candidate and not self.target:
            self.phase = 'Проверка по камере'
            return 0., 0.
        if self.target:
            if t-self.last_seen > .65:
                self.target = None
                self.path = []
                self.turn = 0.
            else:
                if math.dist((x,y), self.target) < .60:
                    return self.stop('ЦО найден')
                self.path = [self.target]
        if not allowed['forward']:
            if self.target:
                return self.stop('Цель видна, путь перекрыт')
            self.path = []
            if not allowed['left'] and not allowed['right']:
                return self.stop('Нужен отход назад')
            if not allowed['left']:
                self.direction = -1
            if not allowed['right']:
                self.direction = 1
        if t - self.start_t < .32:
            return 0., 0.
        if self.path and not self.target:
            while self.path and math.dist((x,y), self.path[0]) < .10:
                self.path.pop(0)
            if self.path and self.path_blocked():
                self.path = []
                self.turn = 0.
        if not self.path:
            self.phase = 'Осмотр'
            self.turn += abs(motion.yaw_rate)*.05
            if self.turn >= math.tau and allowed['forward']:
                self.plan()
                self.turn = 0.
                if not self.path:
                    return self.stop('Доступные участки осмотрены')
            else:
                return -35*self.direction, 35*self.direction
        gx, gy = self.path[0]
        error = math.remainder(math.atan2(gy-y, gx-x)-yaw, math.tau)
        steer = max(-30., min(30., 68*error))
        if abs(error) > .32:
            self.phase = 'Поворот к цели'
            return -steer, steer
        self.phase = 'Подъезд к ЦО' if self.target else 'К границе карты'
        return 24-steer, 24+steer

    def status(self):
        grid = np.where(self.seen, 50 + self.grid*8, -1)
        return dict(active=self.active, phase=self.phase, pose=self.pose, origin=(-HALF,-HALF),
                    resolution=CELL, width=N, height=N, grid=grid.ravel().tolist(),
                    path=list(self.path), target=self.target,
                    area=self.area.bounds if self.area else None,
                    coverage=round(float((self.seen*self.cell_area).sum()), 2))
