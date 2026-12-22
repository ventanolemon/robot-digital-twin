"""Multi-object search and collection from image, sonar and odometry."""
import math
from collections import deque

import numpy as np

from .clearance import FRONT, RADII, REAR, SIDE, local, moved, pivot_room, straight_room
from .corrugation import grasp_offset
from .exploration import CELL, N, Explorer
from .sonars import NO_ECHO_MM
from .spatial import SpatialMemory


def direction(pose, point):
    return math.remainder(math.atan2(point[1]-pose[1], point[0]-pose[0])-pose[2], math.tau)


REACH = .212  # m, target ahead of the chassis centre when the approach ends


class Gather(Explorer):
    def __init__(self, area=None, localizer=None):
        super().__init__(area, localizer)
        self.memory = SpatialMemory()
        self.mission = False
        self.selected = None
        self.queue = []
        self.picking = False
        self.stage = 'idle'
        self.bin_full = False
        self.transfer_phase = None
        self.shift = self.spin = self.aim = None
        self.blocks = 0
        self.since, self.escapes, self.echo_ahead = None, 0, 0
        self.trail = deque(maxlen=40)
        self.steep = 0
        self.flipped = False
        self.rough = []  # places where the wheels got stuck, as (point, radius)

    def start(self, t, gather=False):
        super().start(t)
        self.queue = []
        self.shift = self.spin = self.aim = None
        self.blocks = 0
        self.since, self.escapes = None, 0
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
        self.shift = self.spin = None
        self.queue = []
        self.mission = False
        return super().stop(reason)

    def sweep(self):
        self.turn = 0.
        self.flipped = False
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
            self.rounds = self.blocks = 0
        else:
            self.memory.defer(self.selected,t)
        self.picking = False
        self.transfer_phase = None
        self.memory.frame = t
        self.resume(t, 'Продолжение поиска' if success else 'Съём не подтверждён')

    def resume(self, t, phase):
        self.stage, self.phase = 'resume', phase
        self.shift = self.spin = None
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
        free, blocked = self.passable(2)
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

        pos = self.centre
        others = {obj.id: [(p, r) for o, p, r in self.known() if o is not obj]
                  for obj in self.memory.items}

        def clear(a, b, obj):
            # Leave the target's own return and the immediate footprint out.
            dist = math.dist(a,b)
            # The wheels stop short of the target, neighbours beside it may stay.
            heading = math.atan2(b[1]-a[1], b[0]-a[0])
            travel = max(0., dist-REACH)
            if straight_room((*a, heading), travel, others[obj.id]) < travel-.01:
                return False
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
            if (d > .65 or others[obj.id]) and not clear(here, obj.point, obj):
                cells = [c for c in parents if .44 <= math.dist(pos(c),obj.point) <= .73
                         and clear(pos(c), obj.point, obj)]
                if not cells:
                    continue
                cell = min(cells, key=lambda c: steps[c]*CELL + math.dist(pos(c),obj.point))
                while cell != start:
                    route.append(pos(cell))
                    cell = parents[cell]
                route.reverse()
                route = self.shorten(route, free)
            # Travel, turn, uncertainty and previous unsuccessful attempts.
            legs = [here, *route, obj.point]
            cost = (sum(math.dist(a, b) for a, b in zip(legs, legs[1:]))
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
            self.deadline = t + 16. + self.length()/.08
            self.stage = 'to_target'
            self.settle = None
            self.lost = None
            self.phase = 'Выбор цели'
            # A sparse sonar map can suggest a long detour back through already
            # explored rooms. Advance in short measured sections while the
            # target is in sight, then compare all candidates from the new pose.
            d = math.dist(self.pose[:2], self.target)
            if (self.path and self.length() + math.dist(self.path[-1],self.target) > 1.6*d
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
                self.deadline = t + 6. + self.length()/.08
                self.phase = 'К границе карты'
            elif self.rounds < 2:
                self.sweep()
            else:
                return self.stop('Доступные участки осмотрены')
        return 0.,0.

    def known(self):
        """Remembered objects that a wheel could catch, with a position margin."""
        return [(o, o.point, RADII.get(o.kind, .05) + .015 + .03*min(1.2, o.best if o.best < 9 else .5))
                for o in self.memory.items if o.state != 'collected']

    def hazards(self):
        return [(p, r) for o, p, r in self.known() if o is not self.selected]

    def relocated(self, jump):
        super().relocated(jump)
        # Objects seen in the last turn share the error of the position.
        for item in self.memory.items + self.memory.pending:
            if self.memory.frame - item.last < 5.:
                item.point = item.point[0]+jump[0], item.point[1]+jump[1]
        self.trail.clear()
        self.rough = []

    def passable(self, clearance):
        free, blocked = super().passable(clearance)
        i, j = np.indices(free.shape)
        x, y = self.centre((i, j))
        for (a, b), r in self.rough:
            stuck = (x-a)**2 + (y-b)**2 < r*r
            blocked |= stuck
            free &= ~stuck
        return free, blocked

    def pivot_limits(self):
        near = self.nearby()
        return tuple(pivot_room(self.pose, turn, near, self.area) for turn in (math.pi, -math.pi))

    def nearby(self):
        """Everything the wheels must not sweep over from the present pose."""
        result = self.hazards()
        if self.selected:
            # The jaws need the target ahead. Elsewhere it is one more obstacle.
            x, y = local(self.pose, self.selected.point)
            if not (x > FRONT+.02 and abs(y) < SIDE+.03):
                result += [(p, r) for o, p, r in self.known() if o is self.selected]
        i, j = self.cell(*self.pose[:2])
        span = 5
        for di in range(-span, span+1):
            for dj in range(-span, span+1):
                cell = i+di, j+dj
                if not (0 <= cell[0] < N and 0 <= cell[1] < N) or self.grid[cell] < 3:
                    continue
                point = self.centre(cell)
                if not any(math.dist(point, o.point) < .12 for o in self.memory.items):
                    result.append((point, .035))
        return result

    def in_view(self, point):
        """The far camera must see an object at this place if it is still there."""
        x, y = local(self.pose, point)
        if not .45 < x < .85 or abs(y) > .25*x:
            return False
        return not any(self.grid[c] > 0 for c in self.segment(self.pose[:2], point)[:-2])

    def tick(self, t, motion, echoes, allowed, frame=None, jpeg=None, near=None):
        if t+1e-8 < self.next_update:
            return None
        self.aim = None
        command = self.decide(t, motion, echoes, allowed, frame, jpeg, near)
        if command is None or not self.active or self.picking:
            return command
        if not self.trail or math.dist(self.trail[-1][:2], self.pose[:2]) > .03:
            self.trail.append(self.pose)
        self.echo_ahead = echoes[0] if echoes[0] < NO_ECHO_MM else 0
        if self.stage == 'frontier' and not self.shift and self.leave_ramp(t, motion):
            return 0., 0.
        command = self.protect_wheels(t, command, echoes, allowed)
        return self.push(t, command, motion) if self.active else command

    @staticmethod
    def tilt(motion):
        up = getattr(motion, 'up', (0., 0., 1.))
        return math.hypot(up[0], up[1])

    def leave_ramp(self, t, motion):
        """Search around a ramp, not over it.

        The sonars do not see the edges of a ramp. A diagonal pass drops one
        side of the wheels and leaves the chassis hanging on the edge.
        """
        self.steep = self.steep+1 if self.tilt(motion) > .06 else 0
        if self.steep < 3 or not self.open_behind(.15):
            return False
        self.steep = 0
        self.rough.append((moved(self.pose, .14)[:2], .24))
        self.shift = -.15, self.pose[:2], t+4.
        self.phase = 'Подъём, ищу обход'
        return True

    def push(self, t, command, motion):
        """Add torque to stalled wheels. Retreat if the rover makes no progress.

        Spinning wheels look like travel to the encoders. The pose corrected
        by the walls shows that the rover hangs on the edge of a ramp.
        """
        x, y, yaw = self.pose
        if max(map(abs, command)) < 6.:
            # A planned stop is no evidence either way.
            self.since = None
            return command
        if (self.since is None or math.dist((x, y), self.since[1]) > .03
                or abs(math.remainder(yaw-self.since[2], math.tau)) > .08):
            self.since = t, (x, y), yaw
            if not self.shift:
                self.escapes = 0
            return command
        idle = t-self.since[0]
        if idle > 2.5:
            self.since = None
            self.escapes += 1
            ways = [step for step, clear in ((-.12, self.open_behind(.12)), (.10, self.echo_ahead > 330)) if clear]
            if self.escapes > 4 or not ways:
                return self.stop('Колёса застряли. Нужен ручной отъезд')
            if self.escapes == 1:
                self.rough.append((moved(self.pose, .05)[:2], .16))
            self.spin = None
            self.shift = ways[(self.escapes-1) % len(ways)], (x, y), t+2.4
            self.phase = 'Отъезд, колёса застряли'
            return 0., 0.
        wheels = abs(getattr(motion, 'wheel_speed', motion.velocity))
        if idle < .6 or wheels > .05:
            scale = 1.
        else:
            scale = 1 + 1.2*(idle-.6)
        if self.escapes:
            scale = max(scale, 2.5)
        scale = min(scale, max(1., 70./max(map(abs, command))))
        return command[0]*scale, command[1]*scale

    def protect_wheels(self, t, command, echoes, allowed):
        """Veto a pivot or a step that would run a wheel into a known object."""
        if self.shift:
            return self.make_room(t, echoes, allowed)
        left, right = command
        forward, turn = (left+right)/2, (right-left)/2
        if abs(turn) < 1e-6 and forward <= 0:
            return command
        hazards = self.nearby()
        if forward > abs(turn):
            if straight_room(self.pose, .08, hazards) > .02:
                return command
            return self.unblock(t, None, hazards, echoes, allowed)
        need = self.aim if self.aim is not None else math.copysign(.35, turn)
        if abs(need) < .02:
            return command
        if self.spin:
            # The short way round was closed. Keep turning the long way.
            if abs(need) < .20:
                self.spin = None
            else:
                need = math.remainder(need, math.tau)
                if need*self.spin < 0:
                    need += math.tau*self.spin
                speed = max(24., abs(turn))*self.spin
                command = -speed, speed
        ahead = math.copysign(min(abs(need), .30), need)
        if pivot_room(self.pose, ahead, hazards, self.area) >= min(abs(ahead), .12):
            if allowed['left' if ahead > 0 else 'right']:
                return command
        return self.unblock(t, need, hazards, echoes, allowed)

    def open_ahead(self, distance, echoes, allowed):
        """Forward travel needs a measured echo, as in the clearance stage."""
        return allowed['forward'] and 230 + 1000*distance < echoes[0] < NO_ECHO_MM

    def open_behind(self, distance):
        """There is no rear sensor. Back up only over ground known to be free."""
        x, y, yaw = moved(self.pose, -distance)
        if any(math.dist((x, y), p[:2]) < .05 and abs(math.remainder(yaw-p[2], math.tau)) < .30
               for p in self.trail):
            return True  # the rover has just come from there
        for back in (0., .5*distance, distance):
            for side in (-SIDE, 0., SIDE):
                x, y, yaw = moved(self.pose, -back)
                c, s = math.cos(yaw), math.sin(yaw)
                cell = self.cell(x + REAR*c - side*s, y + REAR*s + side*c)
                if not (0 <= cell[0] < N and 0 <= cell[1] < N) or self.grid[cell] >= 0 or not self.inside[cell]:
                    return False
        return True

    def unblock(self, t, need, hazards, echoes, allowed):
        """Turn the other way or shift until the wheels clear the object."""
        self.blocks += 1
        scanning = self.stage == 'scan' or need is None
        if self.blocks <= 8:
            if need is not None and self.stage != 'scan' and not self.spin:
                other = need - math.copysign(math.tau, need)
                if (allowed['left' if other > 0 else 'right'] and
                        pivot_room(self.pose, other, hazards, self.area) >= abs(other)-.05):
                    self.spin = math.copysign(1., other)
                    return 0., 0.
            options = []
            for distance in (.05, .08, .12, .16, .20, .25, .30):
                for sign in (1, -1):
                    step = sign*distance
                    if straight_room(self.pose, step, hazards) < distance:
                        continue
                    if not (self.open_ahead(distance, echoes, allowed) if sign > 0 else self.open_behind(distance)):
                        continue
                    there = moved(self.pose, step)
                    if self.area and self.area.gap(*there[:2]) < .16:
                        continue
                    if need is None:
                        # The way ahead is closed by a ring. Any shift gives a new view.
                        room, want = distance, .10
                    else:
                        want = abs(need) if not scanning else min(math.tau, abs(need))
                        room = pivot_room(there, math.copysign(want, need), hazards, self.area)
                    if room >= want - .05:
                        options.append((distance + (.04 if sign < 0 else 0.), step))
            if options:
                step = min(options)[1]
                self.shift = step, self.pose[:2], t + 1.5 + abs(step)/.06
                self.spin = None
                self.phase = 'Отъезд от ЦО у колёс' if step < 0 else 'Выезд от ЦО у колёс'
                return 0., 0.
        self.spin = None
        if not self.mission:
            return self.stop('Разворот заденет объект')
        if self.selected:
            return self.defer(t, 'Разворот заденет объект')
        if self.blocks <= 12 and self.stage in ('scan', 'frontier'):
            if self.stage == 'frontier' or not self.flipped:
                # Look the other way round, up to the same object.
                self.sweep()
                self.direction *= -1
                self.flipped = True
                return 0., 0.
            # Use what has been seen so far instead of dragging an object along.
            self.rounds += 1
            return self.choose(t)
        return self.stop('Объект у колёс. Нужен ручной отъезд')

    def make_room(self, t, echoes, allowed):
        step, start, deadline = self.shift
        done = math.dist(self.pose[:2], start) >= abs(step)
        blocked = not self.open_ahead(0., echoes, allowed) if step > 0 else not self.open_behind(.03)
        if done or blocked or t > deadline:
            self.shift = None
            if self.stage == 'frontier':
                # Plan again from the new place.
                self.path = []
                self.deadline = t+6.
            elif self.stage == 'to_target':
                self.deadline = max(self.deadline, t+6.)
                if self.selected and self.path:
                    # The old legs start from another place.
                    self.selected.state = 'seen'
                    self.resume(t, 'Повторный выбор цели')
            return 0., 0.
        power = math.copysign(18., step)
        return power, power

    def payload_range(self, t):
        """Sonar ranges covered by the ring that the cameras are aligned with, mm.

        On the terrain stand the lower edge of the beam touches a ring on the
        floor. Only an echo that agrees with the picture belongs to the target.
        """
        obj = self.selected
        if not self.active or obj is None or obj.kind == 'cube' or t-obj.last > .32:
            return None
        x, y = obj.local
        if not .17 < x < .75 or abs(y) > .10:
            return None
        r = RADII[obj.kind] + .025
        return 1000*(x-r-.171), 1000*(x+r-.171)

    def decide(self, t, motion, echoes, allowed, frame=None, jpeg=None, near=None):
        pose = self.locate(motion, None if self.picking else echoes)
        if (not self.picking and frame is not None and jpeg is not None and
                frame > self.memory.frame and t-frame <= .10):
            from .object_vision import object_observations
            steady = abs(motion.yaw_rate) < .6
            self.memory.update(frame,pose,object_observations(jpeg,near),self.in_view if steady else None)
        if not self.mission:
            return super().tick(t,motion,echoes,allowed,frame,jpeg,near)
        self.next_update = t+.05
        if self.picking:
            # The search limit counts driving and looking, not the slow arm.
            self.start_t += .05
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
                    or not allowed['forward'] or not 320 < echoes[0] < NO_ECHO_MM
                    or self.tilt(motion) > .06):  # a turn on a ramp slides down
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
            self.aim = self.direction*(math.tau-.10-self.turn)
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
            if t>self.deadline or (self.path and not can_move) or self.path_blocked():
                if self.selected:
                    return self.defer(t,'Обход перекрыт')
                self.sweep()
                return 0.,0.
            if self.path:
                self.aim = error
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
            self.aim = error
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
                self.aim = error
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
        offset = grasp_offset(obj.kind, 1)
        goal = REACH
        error = math.atan2(y-offset, max(.08,x-.065))
        if x < .19:
            return self.defer(t,'Кольцо слишком близко')
        if abs(error) > (.035 if x < .26 else .080):
            self.phase = 'Наведение на обод'
            self.settle = None
            if not allowed['left' if error>0 else 'right']:
                return self.defer(t,'Поворот перекрыт')
            self.aim = error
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
