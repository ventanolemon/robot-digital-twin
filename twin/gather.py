"""Multi-object search and collection from image, sonar and odometry."""
import math
from collections import deque

import cv2
import numpy as np

from .corrugation import rim_offset
from .exploration import CELL, HALF, N, Explorer
from .sonars import NO_ECHO_MM
from .spatial import SpatialMemory


def direction(pose, point):
    return math.remainder(math.atan2(point[1]-pose[1], point[0]-pose[0])-pose[2], math.tau)


class Gather(Explorer):
    def __init__(self):
        super().__init__()
        self.memory = SpatialMemory()
        self.mission = False
        self.selected = None
        self.queue = []
        self.picking = False
        self.stage = 'idle'
        self.bin_full = False
        self.transfer_phase = None

    def start(self, t, gather=False):
        super().start(t)
        self.queue = []
        self.mission = gather
        if gather:
            self.sweep()
        self.rounds = 0
        self.last_yaw = None

    def stop(self, reason='Поиск остановлен'):
        if self.selected:
            self.selected.state = 'seen'
            self.selected = self.target = None
        self.picking = False
        self.transfer_phase = None
        self.queue = []
        self.mission = False
        return super().stop(reason)

    def sweep(self):
        self.turn = 0.
        self.stage = 'scan'
        self.phase = 'Осмотр и запоминание'
        self.path = []

    def finish_pickup(self, t, success):
        if not self.picking:
            return
        if success:
            self.memory.confirm(self.selected)
            # Remove the old sonar return of the lifted object locally.
            i,j = self.cell(*self.selected.point)
            self.grid[max(i-1,0):i+2, max(j-1,0):j+2] = 0
            self.seen[max(i-1,0):i+2, max(j-1,0):j+2] = False
            self.rounds = 0
        else:
            self.memory.defer(self.selected,t)
        self.picking = False
        self.transfer_phase = None
        self.memory.frame = t
        self.resume(t, 'Продолжение поиска' if success else 'Съём не подтверждён')

    def resume(self, t, phase):
        self.stage, self.phase = 'resume', phase
        self.ready = t+.30
        self.selected = self.target = None
        self.path = []
        self.queue = self.queue[1:]

    def defer(self, t, phase):
        self.memory.defer(self.selected, t)
        self.resume(t,phase)
        return 0.,0.

    def routes(self, t):
        """Compare routes to viewing positions with room for the chassis."""
        start = self.cell(*self.pose[:2])
        blocked = cv2.dilate((self.grid>0).astype(np.uint8),
                             cv2.getStructuringElement(cv2.MORPH_ELLIPSE,(5,5)))
        free = (blocked == 0) & (self.grid < 0)
        parents = {start: None}
        steps = {start: 0}
        q = deque([start])
        while q:
            i,j = q.popleft()
            for di,dj in ((1,0),(-1,0),(0,1),(0,-1)):
                b = (i+di,j+dj)
                if 1 <= b[0] < N-1 and 1 <= b[1] < N-1 and free[b] and b not in parents:
                    parents[b] = (i,j)
                    steps[b] = steps[i,j]+1
                    q.append(b)

        def pos(cell):
            return (cell[1]+.5)*CELL-HALF, (cell[0]+.5)*CELL-HALF

        def clear(a,b):
            # Leave the target's own return and the immediate footprint out.
            dist = math.dist(a,b)
            for n in range(3, int((dist-.17)/.04)):
                p = tuple(x+(y-x)*(.04*n/dist) for x,y in zip(a,b))
                i,j = self.cell(*p)
                if not (0 <= i < N and 0 <= j < N):
                    return False
                if self.grid[i,j] > 0 or (dist-.04*n > .36 and blocked[i,j]):
                    return False
            return True

        here = self.pose[:2]
        result = []
        for obj in self.memory.items:
            if obj.state != 'seen':
                continue
            d = math.dist(here, obj.point)
            angle = abs(direction(self.pose,obj.point))
            route = []
            if d < (.33 if obj.kind == 'cube' else .18):
                continue
            if d > .65 and not clear(here, obj.point):
                cells = [c for c in parents if .44 <= math.dist(pos(c),obj.point) <= .73
                         and clear(pos(c),obj.point)]
                if not cells:
                    continue
                cell = min(cells, key=lambda c: steps[c]*CELL + math.dist(pos(c),obj.point))
                while cell != start:
                    route.append(pos(cell))
                    cell = parents[cell]
                route.reverse()
            # Travel, turn, uncertainty and previous unsuccessful attempts.
            cost = (len(route)*CELL + math.dist(route[-1] if route else here, obj.point)
                    + .14*angle + .10/min(obj.hits,10) + .5*obj.attempts
                    + min(.20,.005*(t-obj.last)))
            result.append((cost, obj, route))
        return sorted(result,key=lambda row:(row[0],row[1].id))

    def choose(self, t):
        routes = self.routes(t)
        if self.bin_full and routes:
            routes = [route for route in routes if route[1].kind != 'flex']
            if not routes:
                return self.stop('Резервуар заполнен')
        self.queue = [obj.id for _,obj,_ in routes]
        if routes:
            _, self.selected, self.path = routes[0]
            self.selected.state = 'selected'
            self.target = self.selected.point
            self.deadline = t + 16.
            self.stage = 'to_target'
            self.settle = None
            self.lost = None
            self.phase = 'Выбор цели'
            # A sparse sonar map can suggest a long detour back through already
            # explored rooms. Advance in short measured sections while the
            # target is in sight, then compare all candidates from the new pose.
            d = math.dist(self.pose[:2], self.target)
            if (self.path and len(self.path)*CELL + math.dist(self.path[-1],self.target) > 2*d
                    and t-self.selected.last < .2 and abs(direction(self.pose,self.target)) < .35):
                self.stage = 'probe'
                self.path = []
                self.probe_start = self.pose[:2]
                self.deadline = t + 3.
                self.phase = 'Разведка прохода'
        else:
            self.plan()
            if self.path:
                self.stage = 'frontier'
                self.deadline = t+10.
                self.phase = 'К границе карты'
            elif self.rounds < 2:
                self.sweep()
            else:
                return self.stop('Доступные участки осмотрены')
        return 0.,0.

    def tick(self, t, motion, echoes, allowed, frame=None, jpeg=None, near=None):
        if t+1e-8 < self.next_update:
            return None
        pose = motion.x,motion.y,motion.yaw
        if (not self.picking and frame is not None and jpeg is not None and
                frame > self.memory.frame and t-frame <= .10):
            from .object_vision import object_observations
            self.memory.update(frame,pose,object_observations(jpeg,near))
        if not self.mission:
            return super().tick(t,motion,echoes,allowed,frame,jpeg,near)
        self.next_update = t+.05
        if self.picking:
            self.phase = self.transfer_phase or (
                'Подъём кубика' if self.selected.kind == 'cube' else 'Захват кольца за обод')
            return 0.,0.
        if not self.observe(pose,echoes) or t-self.start_t > 120.:
            return self.stop('Предел исследования')
        if not motion.valid or t-self.memory.frame > .5:
            if t-self.start_t < .6:
                return 0.,0.
            return self.stop('Нет свежих данных датчиков')
        delta = 0. if self.last_yaw is None else math.remainder(motion.yaw-self.last_yaw,math.tau)
        self.last_yaw = motion.yaw
        if self.stage == 'resume':
            if t >= self.ready:
                if any(p.state == 'seen' for p in self.memory.items):
                    return self.choose(t)
                if self.memory.items and all(p.state == 'collected' for p in self.memory.items):
                    # Before turning the rear wheels past a corner, use the space
                    # we just cleared. Only advance with measured clearance.
                    self.stage = 'clearance'
                    self.phase = 'Выезд для осмотра'
                    self.probe_start = self.pose[:2]
                    self.deadline = t + 3.
                else:
                    self.sweep()
            return 0.,0.
        if self.stage == 'clearance':
            if (math.dist(self.pose[:2], self.probe_start) >= .30 or t >= self.deadline
                    or not allowed['forward'] or not 320 < echoes[0] < NO_ECHO_MM):
                self.sweep()
                return 0.,0.
            return 20.,20.
        if self.stage == 'scan':
            # Do not sweep the wheels across a payload already at the gripper.
            if self.turn == 0. and any(o.state == 'seen' and t-o.last < .18
                    and .18 < o.local[0] < .40 and abs(o.local[1]) < .07 for o in self.memory.items):
                return self.choose(t)
            self.turn += delta*self.direction
            if self.turn >= math.tau-.10:
                self.rounds += 1
                return self.choose(t)
            if t-self.start_t < .30:
                return 0.,0.
            if not allowed['left'] and not allowed['right']:
                return self.stop('Нужен отход назад')
            if not allowed['left']:
                self.direction = -1
            if not allowed['right']:
                self.direction = 1
            return -32*self.direction,32*self.direction
        if self.stage == 'probe':
            if (not allowed['forward'] or not 275 < echoes[0] < NO_ECHO_MM or
                    t-self.selected.last > .35 or t > self.deadline):
                return self.defer(t, 'Проход не подтверждён')
            if math.dist(self.pose[:2], self.probe_start) >= .36:
                self.selected.state = 'seen'
                self.resume(t, 'Повторный выбор цели')
                return 0.,0.
            return 22.,22.
        if self.stage == 'frontier' or self.path:
            while self.path and math.dist(self.pose[:2],self.path[0]) < .105:
                self.path.pop(0)
            error = direction(self.pose,self.path[0]) if self.path else 0.
            if self.selected and self.path:
                self.phase = 'Обход к цели'
            turning = abs(error) > .20
            can_move = allowed['left' if error>0 else 'right'] if turning else allowed['forward']
            if t>self.deadline or (self.path and not can_move) or any(
                    self.grid[self.cell(*p)]>0 for p in self.path):
                if self.selected:
                    return self.defer(t,'Обход перекрыт')
                self.sweep()
                return 0.,0.
            if self.path:
                return self.steer(error,23.,motion.yaw_rate)
            if self.stage == 'frontier':
                self.sweep()
                return 0.,0.
        return self.approach(t,motion,echoes,allowed)

    @staticmethod
    def steer(error, forward, yaw):
        if abs(error) > .20 or not forward:
            u = math.copysign(min(32.,max(11.,55*abs(error))),error)
            return -u,u
        u = max(-12.,min(12., 56*error - 3*yaw))
        return forward-u,forward+u

    def approach(self,t,motion,echoes,allowed):
        obj = self.selected
        self.target = obj.point
        error = direction(self.pose,obj.point)
        distance = math.dist(self.pose[:2],obj.point)
        fresh = t-obj.last < .32
        if t>self.deadline:
            return self.defer(t,'Отложено до нового осмотра')
        if abs(error) > .12 and (obj.kind == 'cube' or not fresh or distance > .45):
            self.phase = 'Поворот к цели'
            if not allowed['left' if error>0 else 'right']:
                return self.defer(t,'Поворот перекрыт')
            return self.steer(error,0.,motion.yaw_rate)
        if not fresh:
            self.phase = 'Повторная проверка цели'
            if self.lost is None:
                self.lost = t
            if t-self.lost > .65:
                return self.defer(t,'Цель не подтверждена')
            return 0.,0.
        self.lost = None
        if obj.kind != 'cube':
            return self.align_ring(t, motion, allowed)
        if distance < .46 and 105 <= echoes[0] <= 169:
            if abs(error) > .066:
                if not allowed['left' if error>0 else 'right']:
                    return self.defer(t,'Поворот перекрыт')
                self.phase = 'Выравнивание'
                return self.steer(error,0.,motion.yaw_rate)
            self.phase = 'Остановка перед съёмом'
            if abs(motion.velocity) < .025 and abs(motion.yaw_rate) < .09:
                if self.settle is None:
                    self.settle = t
                if t-self.settle >= .15 and t-obj.last < .16:
                    self.picking = True
                    obj.state = 'pickup'
            else:
                self.settle = None
            return 0.,0.
        self.settle = None
        if not allowed['forward']:
            if abs(motion.velocity) > .02:
                return 0.,0.
            return self.defer(t,'Подход перекрыт')
        self.phase = 'Подъезд к кубику'
        power = min(31.,max(8.,(echoes[0]-158)*.13))
        if distance < .5:
            power = min(power,12.)
        return self.steer(error,power,motion.yaw_rate)

    def align_ring(self, t, motion, allowed):
        # Low rings pass under a horizontal sonar. Align one side of the rim
        # using the latest image in the chassis frame, not a stale map coordinate.
        obj = self.selected
        x, y = obj.local
        if t-obj.last > .16:
            return 0.,0.
        offset = dict(flex=rim_offset(1), oval=.014, ring=.0375)[obj.kind]
        goal = .212
        error = math.atan2(y-offset, max(.08,x-.065))
        if x < .19:
            return self.defer(t,'Кольцо слишком близко')
        if abs(error) > (.035 if x < .26 else .080):
            self.phase = 'Наведение на обод'
            self.settle = None
            if not allowed['left' if error>0 else 'right']:
                return self.defer(t,'Поворот перекрыт')
            u = math.copysign(min(24.,max(6.,45*abs(error))),error)
            return -u,u
        if x <= goal+.007:
            self.phase = 'Остановка у кольца'
            if abs(motion.velocity) < .012 and abs(motion.yaw_rate) < .08:
                if self.settle is None:
                    self.settle = t
                if t-self.settle >= .20:
                    self.picking = True
                    obj.state = 'pickup'
            else:
                self.settle = None
            return 0.,0.
        self.settle = None
        if not allowed['forward']:
            return self.defer(t,'Подход к кольцу перекрыт')
        self.phase = 'Подъезд к кольцу'
        # Brake early at camera rate. Small final corrections use low power.
        if x-goal < .011 and motion.velocity > .03:
            return 0.,0.
        power = min(25.,max(6.,(x-goal)*100))
        return self.steer(error,power,motion.yaw_rate)

    def status(self):
        state = super().status()
        if self.selected:
            state['path'].append(self.selected.point)
        state.update(mission=self.mission, memory=[p.public() for p in self.memory.items],
                     queue=list(self.queue),collected=list(self.memory.collected))
        return state
