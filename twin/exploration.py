"""Local sonar mapping and visual search. No world poses or obstacle IDs."""
import math
from collections import deque

import numpy as np

from .sonars import NO_ECHO_MM, WINDOWS

CELL, N = .08, 70
HALF = CELL * N / 2
SENSORS = tuple((x*.001 + .009*math.cos(math.radians(a)),
                 y*.001 + .009*math.sin(math.radians(a)), math.radians(a))
                for x, y, a in WINDOWS.values())


class Explorer:
    """In the odometry frame, start at (0, 0) looking down +X."""
    def __init__(self):
        self.pose = (0., 0., 0.)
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

    def observe(self, pose, echoes):
        self.pose = tuple(map(float, pose))
        x, y, yaw = self.pose
        i, j = self.cell(x, y)
        if not (2 <= i < N-2 and 2 <= j < N-2):
            return False
        self.visits[i,j] = min(30000, self.visits[i,j]+1)
        # The footprint is known free. Beyond it, only measured echoes
        # contribute evidence. Missing echo does not certify free space.
        self.grid[i-1:i+2,j-1:j+2] = -6
        self.seen[i-1:i+2,j-1:j+2] = True
        c, s = math.cos(yaw), math.sin(yaw)
        for (fx, fy, a), mm in zip(SENSORS, echoes):
            if not 0 < mm < NO_ECHO_MM:
                continue
            sx, sy = x + fx*c - fy*s, y + fx*s + fy*c
            r = mm*.001
            # The range is uncertain within the acoustic fan. Mark the
            # closest surface on the axis, not a fabricated full laser scan.
            dx, dy = math.cos(yaw+a), math.sin(yaw+a)
            end = self.cell(sx+dx*r, sy+dy*r)
            free = set()
            for step in range(int(max(0., r-.04)/(.5*CELL))):
                cell = self.cell(sx+dx*step*.5*CELL, sy+dy*step*.5*CELL)
                if not (0 <= cell[0] < N and 0 <= cell[1] < N):
                    break
                if cell != end:
                    free.add(cell)
            for cell in free:
                self.grid[cell] = max(-6, int(self.grid[cell])-1)
                self.seen[cell] = True
            if 0 <= end[0] < N and 0 <= end[1] < N:
                self.grid[end] = min(6, int(self.grid[end])+4)
                self.seen[end] = True
        return True

    def plan(self):
        """Breadth-first paths over known free cells, scored by new visibility."""
        import cv2
        x, y, yaw = self.pose
        start = self.cell(x, y)
        # 3 cells of clearance around measured obstacle cells.
        occupied = (self.grid > 0).astype(np.uint8)
        padding = cv2.dilate(occupied, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (7, 7)))
        free = (self.grid < 0) & (padding == 0)
        unknown = cv2.boxFilter((~self.seen).astype(np.float32), -1, (9,9), normalize=False)
        visits = cv2.boxFilter((self.visits > 0).astype(np.float32), -1, (7,7), normalize=False)
        q = deque([(start,0)])
        parent = {start:None}
        score, best = -math.inf, None
        while q:
            (i,j), steps = q.popleft()
            if steps >= 4 and unknown[i,j] and not self.visits[i,j]:
                direction = math.atan2(i-start[0], j-start[1])
                merit = unknown[i,j] - 3*visits[i,j] - .55*steps + 4*math.cos(direction-yaw)
                if merit > score:
                    score, best = merit, (i,j)
            if steps >= 14:
                continue
            for di, dj in ((0,1),(0,-1),(1,0),(-1,0)):
                n = (i+di, j+dj)
                if 2 <= n[0] < N-2 and 2 <= n[1] < N-2 and free[n] and n not in parent:
                    parent[n] = (i,j)
                    q.append((n, steps+1))
        route = []
        while best and best != start:
            route.append(((best[1]+.5)*CELL-HALF, (best[0]+.5)*CELL-HALF))
            best = parent[best]
        self.path = route[::-1]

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
        inside = self.observe((motion.x, motion.y, motion.yaw), echoes)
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
            if self.path and any(self.grid[self.cell(*p)] > 0 for p in self.path):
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
                    path=list(self.path), target=self.target, coverage=round(self.seen.sum()*CELL**2, 2))
