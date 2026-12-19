"""Interactive pickup experiment. All ports and cameras belong to MuJoCo."""

import gzip
import json
import math

import numpy as np

from lab_near.pick_control import Lock, Pick, Point
from run_near_pick import GRIP_KP, OBSERVE, PROFILE, RING, Bench, sim

from .camera_views import CameraViews
from .corrugation import EXPERIMENTS, FLEX, STIFFNESS, rim_offset, section_ids
from .manual_arm import ManualArm
from .oval import OVAL, Transfer, in_bin, materials, turn
from .ring_navigation import Navigator

REPLAYS = PROFILE.parents[1] / 'viewer' / 'replays'
TITLES = {'near': 'С места · 6 см', '0': 'Прямо · 30 см', '1': 'Слева · 30 см', '2': 'Справа · 45 см'}
TITLES['oval'] = 'Красный овал · в контейнер'
PHASES = {'hover': 'Подвод над ободом', 'descend': 'Опускание', 'close': 'Сжатие', 'lift': 'Подъём'}


def explain_abort(reason):
    for prefix, message in [
        ('timeout_', 'Истекло время'),
        ('stall_', 'Привод остановился'),
        ('no_progress_', 'Привод не достиг заданной позиции'),
    ]:
        if reason.startswith(prefix):
            return f'{PHASES.get(reason[len(prefix) :], "Захват")}. {message}.'
    return {
        'target_moved_or_lost': 'Кольцо сместилось или исчезло из кадра.',
        'tracking_error': 'Положение руки отклоняется от команды.',
        'missing_or_invalid_feedback': 'Нет достоверных показаний датчиков руки.',
    }.get(reason, reason)


def build_scene(pos=None, oval=False, flex=False, stiffness='medium', course=None):
    oval = oval or flex
    profile = json.loads((PROFILE / 'cameras.json').read_text(encoding='utf8'))
    if pos is None and course:
        pos = (1.04, .0214 if flex else .014 if oval else .038)
    if pos is None:
        pos = (0.201, 0.0214) if flex else (0.201, 0.014) if oval else (0.44, 0.08)
    ring = OVAL if oval else RING
    if flex:
        bend, axial = STIFFNESS[stiffness]
        ring = dict(FLEX, bend=bend, axial=axial)
    br = sim.build_bridge('ont', [dict(ring, pos=pos)], **profile, grip_kp=GRIP_KP, sonars=bool(course))
    br.flex = flex
    br.stiffness = stiffness
    if flex:
        # Reduce numerical tangential slip under sustained frictional contact.
        # This is a solver parameter, separate from the material coefficient.
        br.m.opt.impratio = 50.0
        br.sections = section_ids(br.m)
    br.oval = oval
    if oval:
        materials(br)
    br.tw.battery.soc = 1.0
    br.m.vis.headlight.ambient[:] = 0.45
    br.course = None
    if course:
        from .sonars import Course
        br.course = Course(br, course)
    return br


def place_on_floor(br, x, y):
    """The mouse edits the single free joint, never the robot or its clock."""
    if not all(math.isfinite(v) and abs(v) <= 2.94 for v in (x, y)):
        raise ValueError('Поставьте кольцо внутри площадки')
    body = br.d.body('chassis')
    delta = np.array([x, y, 0.0]) - body.xpos
    forward, left, _ = delta @ body.xmat.reshape(3, 3)
    if math.hypot(forward, left) > 1.15:
        raise ValueError('Радиус поиска до 115 см от центра робота')
    if -0.19 < forward < 0.19 and abs(left) < 0.16:
        raise ValueError('Выберите место вне шасси')
    if br.course:
        for bx, by, bz in br.d.mocap_pos:
            if bz > 0 and math.hypot(max(0, abs(x-bx)-bz), max(0, abs(y-by)-bz)) < .06:
                raise ValueError('Кольцо пересекает блок')
    joint = br.d.joint('target_0')
    if br.flex:
        # Only a new mouse placement restores the unloaded shape.
        start = int(br.m.joint('target_0').qposadr[0])
        br.d.qpos[start:] = br.m.key_qpos[0, start:]
        br.d.qvel[int(br.m.joint('target_0').dofadr[0]) :] = 0.0
    joint.qpos[:] = (x, y, RING['tube_radius'] + 0.0005, 1.0, 0.0, 0.0, 0.0)
    if br.oval:
        # Editor-only radial placement. Orientation remains free during the run.
        side = 1 if left >= 0 else -1
        offset = rim_offset(side) if br.flex else side * 0.014
        yaw = math.atan2(delta[1], delta[0]) - math.asin(offset / math.hypot(forward, left))
        joint.qpos[3:] = (math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2))
        if br.flex:
            joint.qpos[2] = FLEX['tube_radius'] + 0.0005
    joint.qvel[:] = 0.0
    br.mujoco.mj_forward(br.m, br.d)


class Recording:
    """Bounded by the attempt time limit. Record output only, independent of steering."""

    dt = 0.04

    def __init__(self):
        self.course = None
        self.frames = []
        self.start = None
        self.oval = False
        self.flex = False
        self.delivered = False

    def __call__(self, br, phase, task, point=None):
        if self.start is None:
            self.start = br.t
        if br.t - self.start + 1e-8 < len(self.frames) * self.dt:
            return
        tw = br.tw
        line = tw.lines[0]
        values = [
            tw.c.v(line),
            tw.peak.get('v_' + line, (0, 0))[0],
            tw.c.v('PI_5V'),
            tw.battery.i_dis,
            abs(br.d.actuator_force[br.act['servo_gripper']]),
            *[s.current for s in tw.servos],
        ]
        self.frames.append(
            [
                PHASES.get(phase, phase),
                task,
                br.d.qpos.round(7).tolist(),
                [round(float(v), 3) for v in values],
                [bool(tw.pi.offline), bool(tw.pi_brownout), bool(tw.pi_brownout_ever)],
                [point.x, point.y] if point else None,
                *([br.d.mocap_pos.tolist()] if br.course else []),
            ]
        )


class Collection:
    def __init__(self, br):
        self.br = br
        self.bench = Bench(br)
        if br.course:
            self.bench.camera.mocap_pos = br.d.mocap_pos
        if br.oval:
            self.bench.table.closed = 79 if br.flex else 75
            self.bench.table.opened = 110 if br.flex else 96
        else:
            # After a turning approach, the round 20 mm tube can slip during
            # lift at the stationary bench setting (72°). At 70° the loaded
            # pads settle about 19.7 mm apart, slightly compressing the tube.
            self.bench.table.closed = 70
        self.observe_pose = (*OBSERVE[:2], self.bench.table.opened)
        self.views = CameraViews(br)
        self.hand = None
        self.bin_samples = 0
        self.pose = self.observe_pose
        self.next_tick = br.k
        self.restart(False)

    def restart(self, active=True):
        if active and self.br.course and not self.br.course.request_drive():
            self.protective_stop()
            return
        self.hand = None
        self.bin_samples = 0
        self.recording = Recording()
        self.recording.course = self.br.course.scene if self.br.course else None
        self.recording.oval = self.br.oval
        self.recording.flex = self.br.flex
        self.recording.stiffness = self.br.stiffness
        self.start = self.br.t
        self.reacquired = False
        self.active = active
        # Keep the floor, suspension and flexible ring at the initial pose
        # while editing. A mouse delay must not change the first pickup.
        self.frozen = bool(self.br.course and not active and self.br.k == 0)
        self.phase = 'Подготовка' if active else 'Автоматика готова'
        self.message = ''
        self.prepare()

    def prepare(self):
        self.nav = Navigator(self.br.oval, self.br.flex)
        if self.br.course:
            from .detour import Detour
            self.detour = Detour(self.br.geo, self.br.course.cfg)
            self.br.course.detour = self.detour
            self.bearing = 0.0
        self.transfer = None
        self.rotation = sim.protocol.ROT_STOP
        self.inside = None
        self.obs = self.pick = None
        self.gate = Lock(self.bench.table)
        self.pose = self.observe_pose
        self.wheels = (0, 0)
        self.ready = self.br.t + 1.5
        self.last_counts = sum(self.br.tw.uno.enc_count)
        self.yaw = 0.0
        self.confirms = self.verify = 0
        self.holding = True
        self.next_tick = self.br.k
        self.next_frame = self.br.t
        self.send()

    def lost_rim(self, reason):
        # Retry once from observation with a fresh lock. The deadline
        # and recording span both passes. Never retry a servo or ADC fault.
        if self.reacquired:
            self.stop('Нет надёжной точки', reason)
            return
        self.reacquired = True
        self.phase = 'Повторный поиск обода'
        self.prepare()

    def send(self):
        if self.br.course:
            # Mission.COLLECT_STAGES starts with visual approach and includes
            # placement. A bypass or a lost target returns us to search.
            tracking = self.nav.side is not None and self.obs is not None and not self.detour.stage
            collecting = self.active and (tracking or self.pick is not None or self.transfer is not None)
            self.br.course.set_collecting(collecting)
        self.bench.link.send(*self.wheels, [self.rotation, *self.pose])

    def stop(self, phase='Остановлен', msg=''):
        self.active = False
        self.rotation = sim.protocol.ROT_STOP
        self.frozen = False
        self.phase, self.message = phase, msg
        self.wheels = (0, 0)
        self.send()

    def protective_stop(self):
        self.stop('Защитный стоп', 'Сдайте назад или поверните в свободную сторону. Для продолжения нужен новый пуск.')

    def switch_control(self, manual):
        """Change command ownership without homing the arm or editing MuJoCo state."""
        # Handing back control always waits for an explicit launch, even if
        # the operator disabled the pauses between steps.
        pause = self.frozen or self.active or self.hand is not None
        if self.hand:
            self.nav.side = self.hand.side
        if manual:
            self.hand = ManualArm(self)
        else:
            self.hand = None
        self.pick = self.transfer = None
        self.gate = Lock(self.bench.table)
        self.stop('Ручное управление' if manual else 'Автоматика готова')
        self.frozen = pause
        if manual and pause:
            self.observe()

    def manual_place(self):
        # The editor moved the target. Keep the arm command and stop the wheels.
        self.stop('Ручное управление')
        self.hand.ready(self)
        self.hand.reach = None
        self.bin_samples = 0
        self.inside = None
        self.obs = None
        self.next_frame = self.br.t

    def gripping(self):
        target = self.br.m.body('target_0').id
        jaws = set()
        for contact in self.br.d.contact:
            if self.br.flex:
                hits = any(i in self.br.sections for i in contact.geom)
            else:
                hits = target in self.br.m.geom_bodyid[contact.geom]
            if hits:
                jaws.update(self.br.m.geom(int(i)).name for i in contact.geom)
        return {'jaw_l_geom', 'jaw_r_geom'} <= jaws

    @property
    def frame(self):
        return self.views.frame

    def observe(self):
        point = self.pick.point if self.pick else (self.gate.history[-1] if self.gate.history else None)
        on_floor = not self.pick or self.pick.stage in ('hover', 'descend', 'close')
        self.obs = self.views.capture(self.br, point, on_floor, self.oval_point if self.br.oval else None)

    def oval_point(self, p):
        if not p or p.camera != 'near' or p.clipped:
            return None
        side = self.nav.side or (1 if p.left >= 0 else -1)
        offset = rim_offset(side) if self.br.flex else side * OVAL['ring_minor']
        right = (offset - p.left) * 1000
        forward = 1000 * (p.forward - self.br.geo['arm']['base']['pos'][0])
        point = Point(right, forward)
        return point if self.bench.table.accepts(point) else None

    def sense_rim(self):
        if not self.br.oval:
            return self.bench.sense()
        # Pick the near-side longitudinal arc of the aligned red oval.
        # Recheck on a new near image before lowering, even between navigation ticks.
        if self.views.last_t != self.br.t:
            self.observe()
        point = self.oval_point(self.obs)
        return self.br.t, [point] if point is not None else []

    def navigate(self):
        now = self.br.t
        counts = sum(self.br.tw.uno.enc_count)
        ds = (counts - self.last_counts) * math.pi * sim.protocol.WHEEL_D_M / (4 * sim.protocol.TICKS_PER_REV)
        self.last_counts = counts
        self.wheels = self.nav.update(self.obs, self.br.tw.mpu.gz_dps, ds, self.yaw)
        self.yaw = 0.0
        self.phase = self.nav.phase
        if self.phase == 'Цель не найдена':
            self.stop(self.phase, 'Обзор завершён. Переместите кольцо или повторите поиск.')
        elif self.phase == 'Проверка обода':
            stamp, points = self.sense_rim()
            target = self.gate.observe(stamp, now, points)
            self.confirms += 1
            if target:
                measured = self.bench.feedback()
                if measured is None or any(abs(a - b) > 3 for a, b in zip(measured, self.observe_pose)):
                    self.stop('Захват прерван', 'Датчики руки не подтвердили исходное положение.')
                else:
                    self.pick = Pick(self.bench.table, target, self.observe_pose, now)
                    self.phase = PHASES['hover']
            elif self.confirms > 9:
                self.lost_rim('Не удалось подтвердить обод по трём кадрам.')
        else:
            self.confirms = 0
            self.gate = Lock(self.bench.table)

    def check_hold(self):
        # Independent score, never fed into navigation or the arm commands.
        b = self.br
        height = b.d.geom_xpos[b.sections, 2].mean() if b.flex else b.body_pos('target_0')[2]
        self.holding &= height >= 0.04 and self.gripping()
        self.verify += 1
        self.phase = 'Проверка удержания'
        if self.verify >= 12:
            if b.oval:
                # The final grip adjustment can shift the start of the lift.
                # In the flexible-ring lab wait for the arm to reach the bin
                # before opening, using the transfer's normal angle tolerance.
                check_pose = b.tw.uno.drive_locked if b.course else b.flex
                feedback = self.bench.feedback if check_pose else None
                self.transfer = Transfer(self.pose, self.nav.side, feedback)
                return
            self.stop(
                'Кольцо поднято' if self.holding else 'Кольцо не удержано',
                'Удержание подтверждено за 0,6 с. Пауза до следующего действия.'
                if self.holding
                else 'Поставьте цель и повторите.',
            )
            self.frozen = bool(self.holding)
            if self.frozen:
                self.observe()

    def deliver(self):
        move = self.transfer
        if move.i < len(move.plan):
            self.phase, self.pose, self.rotation = move.advance(self.br)
            return
        self.phase = 'Проверка контейнера'
        self.rotation = sim.protocol.ROT_STOP
        move.samples += 1
        move.settled &= in_bin(self.br)
        if move.samples >= 12:
            self.inside = self.recording.delivered = bool(move.settled and self.holding)
            self.stop(
                'Кольцо в контейнере' if self.inside else 'Укладка не подтверждена',
                'Кольцо на дне, губки свободны. Пауза.'
                if self.inside
                else 'Не удалось подтвердить захват и укладку. Переставьте кольцо для новой попытки.',
            )
            self.frozen = True
            self.observe()

    def tick(self, manual):
        b = self.br
        if self.active:
            self.recording(b, self.phase, 'Мой заезд', self.pick.point if self.pick else None)
        self.yaw += b.tw.mpu.gz_dps * b.mj_dt
        if b.course:
            self.bearing += b.tw.mpu.gz_dps * b.mj_dt
            if b.tw.uno.drive_locked:
                manual.update(vl=0, vr=0)
                self.wheels = (0, 0)
                if self.active and not self.pick and not self.transfer:
                    self.protective_stop()
        if b.k < self.next_tick:
            return
        self.next_tick = b.k + round(0.05 / b.mj_dt)
        fresh = b.t + 1e-8 >= self.next_frame
        if fresh:
            self.observe()
            self.next_frame = b.t + (0.15 if self.active and not self.pick else 0.4)
        if self.active and b.t - self.start > (64 if b.oval else 48):
            self.stop('Время истекло', 'Повторите поиск или измените положение кольца.')
            return
        if b.course and not self.pick and not self.transfer:
            # Use the received 0x5B frame, never scene or target coordinates.
            packet = b.tw.pi.last.get('sonar', ())
            if self.active and b.t >= self.ready:
                ticks = sum(b.tw.uno.enc_count)
                dist = ticks * math.pi * sim.protocol.WHEEL_D_M / (4 * sim.protocol.TICKS_PER_REV)
                action = self.detour.step(b.t, packet, self.bearing, b.tw.mpu.gz_dps, dist)
                if action is not None:
                    self.wheels, self.phase = action, self.detour.phase
                    self.yaw, self.last_counts = 0., ticks
                    self.nav.still = self.confirms = 0
                    if self.detour.stage == 'help':
                        b.course.set_collecting(False)
                        if b.tw.uno.drive_locked:
                            self.protective_stop()
                            return
                        self.stop(self.phase, self.detour.reason + ' Освободите путь и запустите поиск снова.')
                    elif self.detour.stage is None:
                        self.gate = Lock(self.bench.table)
                        # Даже после короткого объезда перепроверяем дальность по ближней камере.
                        self.nav = Navigator(b.oval, b.flex, refine=True)
                        self.next_frame = b.t
                    self.send()
                    return
        if self.hand:
            self.wheels = (manual['vl'], manual['vr'])
            self.frozen = self.hand.advance(self)
            if b.oval:
                self.bin_samples = self.bin_samples + 1 if in_bin(b) else 0
                self.inside = True if self.bin_samples >= 12 else None
            if self.frozen:
                self.observe()
        elif not self.active:
            self.wheels = (manual['vl'], manual['vr'])
        elif self.transfer:
            self.deliver()
        elif self.pick:
            if self.pick.stage == 'done':
                self.check_hold()
            else:
                feedback = self.bench.feedback()
                pose = self.pick.tick(b.t, feedback, lambda: self.sense_rim()[1])
                if pose is None and self.pick.error == 'target_moved_or_lost':
                    self.lost_rim(explain_abort(self.pick.error))
                elif pose is None:
                    message = explain_abort(self.pick.error)
                    if b.course and self.pick.error == 'no_progress_close':
                        message += (f' Губки CH6 по датчику {feedback[2]:.1f}°, '
                                    f'цель {self.bench.table.closed}°.')
                    self.stop('Захват прерван', message)
                else:
                    self.pose = pose
                    self.phase = PHASES.get(self.pick.stage, 'Проверка удержания')
        elif abs(b.tw.servos[0].angle - 90) > 1 and b.t < self.ready:
            self.rotation = turn(b, 0)
            self.ready = b.t + 1.5
        elif fresh and b.t + 1e-8 >= self.ready:
            self.rotation = sim.protocol.ROT_STOP
            self.navigate()
        elif not self.pick:
            self.rotation = sim.protocol.ROT_STOP
        self.send()

    def status(self):
        lifting = bool(self.pick and self.pick.stage in ('lift', 'done'))
        obs = None if lifting else self.obs
        return {
            'active': self.active,
            'hand': self.hand.status() if self.hand else None,
            'gripping': self.gripping() if not self.active else False,
            'oval': self.br.oval,
            'flex': self.br.flex,
            'stiffness': self.br.stiffness,
            'inside': self.inside,
            'frozen': self.frozen,
            'lifting': lifting,
            'phase': self.phase,
            'message': self.message,
            'frame': self.frame,
            'camera': obs.camera if obs else None,
            'forward': round(obs.forward * 100, 1) if obs else None,
            'left': round(obs.left * 100, 1) if obs else None,
            'gyro': round(float(self.br.tw.mpu.gz_dps), 1),
            'ticks': list(map(int, self.br.tw.uno.enc_count)),
        }

    def close(self):
        self.views.close()
        self.bench.camera.close()


class Replay:
    """Recorded joint states. Forward kinematics only, no new control or grasp."""

    def __init__(self, name, br, last=None):
        if name == 'last' and last is not None:
            data = {'title': 'Мой последний захват', 'frames': last.frames, 'dt': last.dt}
        elif name in TITLES or name in EXPERIMENTS:
            data = json.loads(gzip.decompress((REPLAYS / f'{name}.json.gz').read_bytes()))
        else:
            raise ValueError('Неизвестный повтор')
        self.name, self.title = name, data['title']
        self.delivered = (
            last.delivered if name == 'last' else data.get('result', {}).get('delivered', name == 'oval')
        )
        self.views = CameraViews(br)
        self.frames, self.dt = data['frames'], data['dt']
        self.duration = (len(self.frames) - 1) * self.dt
        self.pick = max(
            (
                i * self.dt
                for i, frame in enumerate(self.frames)
                if frame[0] in ('Подвод', 'ЗАХВАТ', PHASES['hover'])
                and (not i or self.frames[i - 1][0] != frame[0])
            ),
            default=max(0.0, self.duration - 9),
        )
        self.drop = next(
            (i * self.dt for i, frame in enumerate(self.frames) if frame[0] == 'Поворот к контейнеру'),
            self.pick,
        )
        self.paused = False
        self.br = br
        self.index = -1
        self.seek(0)

    def seek(self, seconds):
        self.position = min(self.duration, max(0.0, seconds))
        self.br.t = self.position
        index = round(self.position / self.dt)
        if self.position >= self.duration:
            self.paused = True
        if index == self.index:
            return
        self.index = index
        self.phase, self.task, qpos, self.values, self.flags, *extra = self.frames[index]
        self.point = Point(*extra[0]) if extra and extra[0] else None
        br = self.br
        br.d.qpos[:] = qpos
        if br.course:
            br.d.mocap_pos[:] = extra[1]
        br.mujoco.mj_forward(br.m, br.d)
        br._sync()

    def update(self, elapsed):
        if not self.paused:
            self.seek(self.position + elapsed)

    def refresh(self):
        # Render the recorded joint pose in the camera's own GL context.
        last = self.views.last_t
        if last != self.position and (last is None or self.paused or abs(self.position - last) >= 0.12):
            floor = self.position <= self.pick + 3.5 or self.phase in ('Сжатие', 'Опускание')
            self.views.capture(self.br, self.point, on_floor=floor)

    def close(self):
        self.views.close()

    def status(self, tel):
        v5, vmin, vpi, ibat, squeeze, *servo = self.values
        off, brown, ever = self.flags
        tel.update(
            v5=v5,
            v5_min=vmin,
            v_pi=vpi,
            i_bat=ibat,
            squeeze=squeeze,
            i_servo=servo,
            pi_off=off,
            brownout=brown,
            brownout_ever=ever,
        )
        return {
            'name': self.name,
            'flex': self.br.flex,
            'stiffness': self.br.stiffness,
            'delivered': self.delivered,
            'outcome': ('Кольцо в контейнере' if self.delivered else 'Укладка не подтверждена')
            if self.br.oval
            else 'Кольцо поднято',
            'drop': self.drop,
            'oval': self.br.oval,
            'title': self.title,
            'phase': self.phase,
            'task': self.task,
            'duration': round(self.duration, 3),
            'paused': self.paused,
            'ended': self.position >= self.duration,
            'pick': self.pick,
        }
