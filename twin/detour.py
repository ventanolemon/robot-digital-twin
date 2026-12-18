"""Local bypass for the ring experiment. Only sonar packets, gyro and encoders."""
import math
from typing import NamedTuple

from .ring_navigation import yaw_command, approach_speed
from .sonars import blocked, WINDOWS, STOP_MM, NO_ECHO_MM

IDLE = (0, 0)


def echo(window, mm):
    x, y, angle = window
    a = math.radians(angle)
    return ((x + (9 + mm)*math.cos(a))/1000,
            (y + (9 + mm)*math.sin(a))/1000)


class RearOption(NamedTuple):
    base: float
    side: int
    edge: float
    distance: float


class Detour:
    def __init__(self, geo, cfg):
        # Reuse the source thresholds, not the 13_3 mission or map geometry.
        self.cfg = cfg
        self.block = geo['shared']['wheel_d']  # same cube as sonars.Course
        half_tyre = geo['params']['wheel_w']['v']/2
        wheels = geo['wheels']
        self.rear = max(math.hypot(-x+self.block/2, abs(y)+half_tyre)
                        for x, y, _ in (w['pos'] for w in wheels) if x < 0)
        # Overall width across sonar_fit, model/4wd/revision/Сборка.md.
        self.half_width = max(.22393/2, max(abs(w['pos'][1]) for w in wheels) + half_tyre)
        # Outer corner of the existing 53 mm sonar guard in sonars.install.
        x, y = echo(WINDOWS['sonar_l'], 0)
        a = math.radians(WINDOWS['sonar_l'][2])
        self.sweep = max(self.rear, math.hypot(x-.0265*math.sin(a), y+.0265*math.cos(a)))
        self.reserve = None
        self.exit_distance = 0.
        self.keep = 0.
        self.revised = False
        self.options = None
        self.wall = False
        self.rear_checked = self.rear_exit = False
        self.side = 1
        self.stage = None
        self.reason = ''
        self.attempts = 0
        self.count = 0
        self.last = None
        self.phase = ''

    def plan(self):
        # Tangent to the near corner expanded by half the rover and the
        # source corridor margin. A ray can hit anywhere across a cube.
        self.occupied = False
        self.keep = 0.
        if self.wall:
            self.angle = self.in_angle = 90.
            self.adjusted = False
            self.obstructed = False
            self.edge = self.face
            self.outward = self.along = self.inward = self.face + self.block + self.sweep + self.cfg.margin
            return
        corner = self.side*self.hit_y + self.block
        radius = self.half_width + self.cfg.margin
        a = math.atan2(corner, self.face) + math.asin(radius/math.hypot(self.face, corner))
        self.offset = corner + radius
        # Rejoin the initial line beyond the far face with the full swept
        # rear tyre radius clear. Approach that point on a second tangent.
        run = self.rear + self.cfg.margin
        b = math.atan2(corner, run) + math.asin(radius/math.hypot(run, corner))
        self.turn_x = self.face + self.block + run - self.offset/math.tan(b)
        # Limit the return tangent against every measured far corner.
        for x, y in self.hits:
            if (self.face + self.block < x <= self.face + self.block + run + self.sweep
                    and self.side*y < 0 and abs(y) < radius + self.block):
                dx, dy = x - self.turn_x, self.offset + abs(y)
                exclusion = radius + self.block
                if dy <= exclusion:
                    # No positive return tangent from this lane.
                    self.occupied = True
                    break
                b = min(b, math.atan2(dy, dx) - math.asin(exclusion/math.hypot(dx, dy)))
                self.keep = max(self.keep, exclusion - abs(y))
        self.in_angle = math.degrees(b)
        self.inward = (self.offset - self.keep)/math.sin(b)
        self.set_angle(a)

    def scan_wall(self, packet, yaw):
        # A broad front may continue around the corner. Track the farthest
        # nearby echo along the side being inspected, including skid offset.
        a = math.radians(yaw - self.base)
        for window, d in zip(WINDOWS.values(), packet):
            if d == NO_ECHO_MM:
                continue
            x, y = echo(window, d)
            ahead = x*math.cos(a) - y*math.sin(a)
            lateral = self.side * (x*math.sin(a) + y*math.cos(a))
            # The three rays can straddle a post at the final bearing.
            # Retain hits inside the swept lane for the duration of this turn.
            if self.stage in ('rear_scan', 'confirm_rear'):
                lateral, ahead = -ahead, lateral
            if 0 < lateral <= self.cfg.corridor_avoid_m:
                if abs(ahead) < self.half_width:
                    self.obstructed = True
                if self.stage in ('rear_scan', 'confirm_rear'):
                    self.rear_edge = max(self.rear_edge, lateral)
                else:
                    self.edge = max(self.edge, lateral)

    def wall_exit(self, packet, yaw):
        # Leave the entire rear axle outside the opening before pivoting.
        self.inward = self.edge + self.block + self.sweep + self.cfg.margin
        a = math.radians(self.angle)
        self.outward = self.inward/math.sin(a)
        self.along = self.face + self.block + self.sweep + self.cfg.margin
        hits = [d < self.outward*1000 + limit for d, limit in zip(packet, STOP_MM)]
        if not any(hits):
            return 'open'
        if not self.adjusted and not hits[0] and hits[1] != hits[2]:
            # One edge visible. Aim off it by the deficit in clearance
            # and recheck all rays. Never weave between two visible edges.
            i = hits.index(True)
            x, y = echo(tuple(WINDOWS.values())[i], packet[i])
            radius = self.half_width + self.cfg.margin
            delta = math.asin(radius/math.hypot(x, y)) - math.atan2(abs(y), x)
            if delta > 0:
                self.angle = self.side * (yaw - self.base - math.copysign(math.degrees(delta), y))
                self.adjusted = True
                return 'probe'
        return 'closed'

    def set_angle(self, a):
        self.angle = math.degrees(a)
        self.outward = self.offset/math.sin(a)
        self.along = self.turn_x - self.outward*math.cos(a)

    def scan(self, packet, heading_error):
        # Remember echoes swept through the proposed path while turning.
        # Transform relative to the planned direction, never scene axes.
        a = math.radians(-heading_error)
        c, s = math.cos(a), math.sin(a)
        proposed = self.angle
        for window, mm, limit in zip(WINDOWS.values(), packet, STOP_MM):
            if mm == NO_ECHO_MM:
                continue
            x, y = echo(window, mm)
            ahead = c*x-s*y
            offset = s*x+c*y
            margin_edge = self.half_width + self.cfg.margin
            if not (0 < ahead < self.outward + echo(window, limit)[0] and abs(offset) < margin_edge):
                continue
            # An echo on the inside of the bend can graze just the safety
            # margin. Restore the tangent to that measured point. A return
            # in the actual swept width, or on the outside, blocks this lane.
            if self.side*offset <= -self.half_width:
                delta = math.asin(margin_edge/math.hypot(ahead, offset)) - math.atan2(abs(offset), ahead)
                angle = proposed + math.degrees(delta)
                if angle >= 90:
                    self.occupied = True
                elif angle > self.angle:
                    self.set_angle(math.radians(angle))
            else:
                self.occupied = True

    def enter(self, stage, now, distance=0):
        self.stage, self.since, self.start = stage, now, distance
        self.braked = None

    def other_side(self, now):
        self.attempts += 1
        if self.wall and not self.rear_checked:
            self.rear_edge = 0.
            self.obstructed = False
            self.enter('rear_scan', now)
            return IDLE
        if self.reserve is not None:
            self.base, self.side, self.edge, self.exit_distance = self.reserve
            self.reserve = None
            self.obstructed = False
            self.enter('confirm_rear', now)
            return IDLE
        if self.attempts >= 2:
            return self.fail('Проверены обе стороны и выход сзади. Безопасный проход не найден.'
                             if self.wall else 'Проверены обе стороны. Безопасный проход не найден.')
        self.side *= -1
        self.plan()
        self.enter('retry', now)
        return IDLE

    def fail(self, reason):
        self.reason = reason
        self.stage = 'help'
        self.phase = 'Нет прохода'
        return IDLE

    def step(self, now, packet, yaw, rate, distance):
        """Yaw in degrees, CCW positive. Distance is signed wheel travel in m."""
        if self.stage == 'help':
            return IDLE
        if len(packet) != 3 or not all(packet):
            return self.fail('Нет данных от трёх сонаров. Проверьте связь.')
        c, l, r = packet
        cfg = self.cfg
        if self.stage is None:
            if c >= cfg.sonar_avoid_cm*10 and min(l, r) >= cfg.side_avoid_cm*10:
                return None
            self.last = packet
            self.reserve = self.options = None
            self.revised = False
            self.hits = [echo(w, d) for w, d in zip(WINDOWS.values(), packet) if d != NO_ECHO_MM]
            self.base = yaw
            self.side = 1 if l >= r else -1
            self.attempts = 0
            self.rear_checked = self.rear_exit = False
            self.count += 1
            if self.count > cfg.deadend_avoids:
                return self.fail('Повторные объезды не вывели на свободный путь.')
            hit = tuple(WINDOWS.values())[packet.index(min(packet))]
            self.face, self.hit_y = echo(hit, min(packet))
            faces = [echo(w, d)[0] for w, d in zip(WINDOWS.values(), packet)]
            self.wall = max(faces) - min(faces) <= self.block
            if self.wall:
                self.face = max(faces)
            self.plan()
            self.enter('back' if any(blocked(packet)) else 'look', now, distance)
        direction = 'слева' if self.side > 0 else 'справа'
        stage = self.stage
        if now - self.since > 8:
            return self.fail('Манёвр не завершён за отведённое время.')
        if stage == 'back':
            self.phase = 'Объезд · отъезд от преграды'
            back = self.start - distance
            if back < cfg.back_m and any(blocked(packet)):
                v = approach_speed(back - cfg.back_m)
                return v, v
            if any(blocked(packet)):
                return self.fail('После отъезда бампер всё ещё заблокирован.')
            self.face += back
            self.hits = [(x + back, y) for x, y in self.hits]
            self.plan()
            self.enter('look', now)
            return IDLE

        if stage in ('look', 'parallel', 'inward', 'restore', 'retry', 'rear_scan', 'confirm_rear', 'flank'):
            angle, after, label = {
                'confirm_rear': (180*self.side, 'exit', 'Перепроверяю задний выход'),
                'rear_scan': (180*self.side, 'exit', 'Проверяю выход сзади'),
                'flank': (90*self.side, 'out', 'Обхожу ограждение снаружи'),
                'look': (self.angle*self.side, 'out', 'Проверяю проход '+direction),
                'parallel': (0, 'pass', 'Объезд · выравнивание'),
                'inward': (-self.in_angle*self.side, 'return', 'Поворот к исходному пути'),
                'restore': (0, None, 'Возврат к поиску кольца'),
                'retry': (0, 'look', 'Проверяю другую сторону'),
            }[stage]
            self.phase = label
            error = self.base + angle - yaw
            if any(blocked(packet)):
                # Uno forbids forward torque on either side. Let the wheels
                # settle and recheck instead of trying a blind pivot/reverse.
                if self.braked is None:
                    self.braked = now
                self.phase = 'Торможение · повторный замер'
                if now - self.braked < cfg.scan_max_age:
                    return IDLE
                i = blocked(packet).index(True)
                name = ('центр', 'левый', 'правый')[i]
                return self.fail(f'Поворот заблокирован, {name} {packet[i]} мм. Сзади нет датчиков.')
            if self.braked is not None:
                self.braked = None
                if stage == 'look':
                    return self.other_side(now)
            if stage in ('look', 'rear_scan', 'confirm_rear') and self.wall:
                self.scan_wall(packet, yaw)
                if stage == 'look' and self.adjusted:
                    self.phase = 'Уточняю край проёма'
            if stage == 'look' and self.wall and self.obstructed and (not self.rear_checked or self.reserve):
                return self.other_side(now)
            if stage == 'look' and not self.wall:
                # A newly visible block on the leading side can enter
                # the Uno stop zone before the turn is finished.
                i = 1 if self.side > 0 else 2
                if packet[i] < cfg.side_avoid_cm*10 <= self.last[i]:
                    return self.other_side(now)
                self.scan(packet, error)
                error = self.base + self.angle*self.side - yaw
            if stage == 'rear_scan':
                # Scan across the rear on the way to the other side. Only a
                # stationary second check can authorise the actual exit.
                if error*self.side > 0:
                    turn = round(yaw_command(error + 90*self.side, rate))
                    return -turn, turn
                self.rear_checked = True
                clearance = self.block + self.sweep + cfg.margin
                self.exit_distance = self.rear_edge + clearance
                if (not self.obstructed and self.rear_edge and
                        all(d >= self.exit_distance*1000 + limit for d, limit in zip(packet, STOP_MM))):
                    self.reserve = RearOption(self.base, self.side, self.edge, self.exit_distance)
                self.base += 360*self.side
                self.side *= -1
                self.plan()
                self.enter('look', now)
                return IDLE
            turn = round(yaw_command(error, rate))
            if abs(error) > .6 or abs(rate) >= 1.5:
                return -turn, turn
            if stage == 'confirm_rear':
                if self.obstructed or any(d < self.exit_distance*1000 + limit for d, limit in zip(packet, STOP_MM)):
                    return self.fail('Задний выход больше не свободен.')
                clearance = self.block + self.sweep + cfg.margin
                self.rear_exit = True
                self.angle = self.in_angle = 90.
                self.adjusted = False
                self.outward = self.inward = self.edge + clearance
                self.along = self.exit_distance + self.face + clearance
            if self.wall and stage == 'look':
                result = 'closed' if self.obstructed else self.wall_exit(packet, yaw)
                if result == 'probe':
                    return IDLE
                self.occupied = result == 'closed'
                if not self.occupied and self.reserve is not None:
                    # Compare planned straight legs to the same return line.
                    # A rear exit adds an outward and a forward leg.
                    clearance = self.block + self.sweep + cfg.margin
                    rear = (2*self.reserve.distance + 2*(self.reserve.edge + clearance)
                            + self.face + clearance)
                    direct = self.outward + self.inward + self.along
                    self.options = direct, rear
                    if rear < direct:
                        return self.other_side(now)
            if stage == 'look' and self.occupied:
                return self.other_side(now)
            if after == 'out':
                self.reserve = None
            if after == 'out' and self.wall and (self.adjusted or self.rear_checked):
                self.leg_x = self.leg_y = 0.
                self.last_distance, self.last_yaw = distance, yaw
            self.enter(after, now, distance)
            return IDLE

        goal, angle, after, label = {
            'exit': (self.exit_distance, 180*self.side, 'flank', 'Выхожу через задний проём'),
            'out': (self.outward, self.angle*self.side, 'parallel', 'Объезд '+direction),
            'pass': (self.along, 0, 'inward', 'Мимо преграды '+direction),
            'return': (self.inward, -self.in_angle*self.side, 'restore', 'Возврат на исходный путь'),
        }[stage]
        self.phase = label
        remaining = goal - (distance - self.start)
        if any(blocked(packet)):
            return self.fail('Преграда на пути манёвра.')
        if stage == 'return':
            clearance = min(d-limit for d, limit in zip(packet, STOP_MM))/1000
            if (not self.wall and cfg.margin < clearance < remaining + cfg.margin
                    and min(l, r) < c):
                # Shorten the diagonal and start straightening now.
                self.revised = True
                self.inward = distance - self.start + max(0., clearance - cfg.margin)
                remaining = self.inward - (distance - self.start)
            elif clearance < remaining:
                return self.fail('Путь назад перекрыт. Недостаточно места для выравнивания.')
        track_exit = self.wall and stage == 'out' and (self.adjusted or self.rear_checked)
        if track_exit:
            # Project each encoder increment using the midpoint gyro heading.
            # Use actual travel after a correction or a long turn around the enclosure.
            a = math.radians((yaw + self.last_yaw)/2 - self.base)
            self.leg_x += (distance - self.last_distance)*math.cos(a)
            self.leg_y += (distance - self.last_distance)*math.sin(a)
            self.last_distance, self.last_yaw = distance, yaw
        if stage == 'return' and self.revised:
            self.phase = 'Корректирую возврат по второму эху'
            # A pivot here can swing the rear tyre into the first obstacle.
            # Start straightening while the remaining measured run is clear.
            # Limit the centre speed by both the turn and the echo budget.
            error = self.base - yaw
            if abs(error) > .6 or abs(rate) >= 1.5:
                u = yaw_command(error, rate)
                # Keep the outer wheel at the original turn command.
                # At half that command the inner wheel is stationary.
                # Re-evaluate the available forward arc as the beams turn.
                # Once clear, roll the outside wheel around the inside one.
                v = min(abs(u)/2, approach_speed(max(0., clearance - cfg.margin)))
                u -= math.copysign(v, u)
                return round(v-u), round(v+u)
            self.enter('restore', now)
            return IDLE
        if remaining < .004:
            if track_exit:
                self.along -= self.leg_x
                self.inward = abs(self.leg_y)
            self.enter(after, now)
            return IDLE
        u = yaw_command(self.base + angle - yaw, rate)
        # On the long outside route put the virtual speed target one
        # corridor margin beyond the stop line. Brake at the full planned
        # distance and use normal precision braking on the final return.
        coast = cfg.margin if self.rear_exit and stage != 'return' else 0.
        v = approach_speed(remaining + coast)
        return round(v-u), round(v+u)
