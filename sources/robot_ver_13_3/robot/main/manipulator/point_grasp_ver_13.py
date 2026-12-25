"""Захват с неподвижным локтем. Два вида точек, один измеренный маршрут на цель.

Зрение даёт пиксель в исправленном кадре. Положение руки — углы CH4/8/6
из ArmFeedback. Длительности импульсов и координаты пола не используются.
"""
from collections import deque
from dataclasses import dataclass
from math import hypot, isfinite
from statistics import median

from arm_feedback_ver_13 import CHANNELS, TOLERANCE
from control_points_ver_13 import ControlPoints
from robot_common_ver_13 import LIMITS, ROT_STOP, ST_BAD_CRC, ST_NO_CMD

POINT_FW = 1010
POINT_FLAG = 0x40
MAX_FRAME_AGE = .65
RADIUS_PX = 12
PHASES = ('start', 'hover', 'pick', 'grip', 'lift')
STEP_DEG = 4


def axis(degrees):
    return (degrees + 90) % 180 - 90


@dataclass(frozen=True)
class CameraPoint:
    color: str
    u: int
    v: int
    phi: float

    def matches(self, p, radius=RADIUS_PX, angle=10):
        return (p is not None and self.color == p.color and
                hypot(self.u-p.u, self.v-p.v) <= radius and abs(axis(self.phi-p.phi)) <= angle)


def camera_point(perc, size):
    """Ровно одна цель ближней камеры. Не переносить точку из прошлого кадра."""
    if not perc.near_ok or len(perc.tubes) != 1:
        return None
    q = perc.tubes[0]
    if q.px is None or len(q.px) != 2 or q.phi is None:
        return None
    u, v = q.px
    # Узкая полоса у границы обзора иногда проходит как прямая трубка.
    # Для захвата кольца нужна подтверждённая дуга.
    if (not getattr(q, 'curved', False) or q.source != 'near' or q.t != perc.t or not .7 <= q.conf <= 1
            or getattr(q, 'components', 1) != 1 or not isfinite(q.phi)
            or not 0 < u < size[0] or not 0 < v < size[1]):
        return None
    return CameraPoint(q.color, round(u), round(v), float(q.phi))


class CameraLock:
    def __init__(self, after=-1.):
        self.history = deque(maxlen=3)
        self.last = after

    def observe(self, perc, size, now):
        # На Pi 3B+ сама обработка кадра занимает около 250 мс.
        # Проверяем возраст результата и интервалы, а не возраст всей тройки.
        if perc.t - self.last > MAX_FRAME_AGE:
            self.history.clear()
        if not 0 <= now - perc.t <= MAX_FRAME_AGE or perc.t < self.last:
            self.history.clear()
            return None
        if perc.t == self.last:
            return None
        self.last = perc.t
        p = camera_point(perc, size)
        if p is None:
            self.history.clear()
            return None
        if any(not q.matches(p, 6, 6) for _, q in self.history):
            self.history.clear()
        self.history.append((perc.t, p))
        if len(self.history) == 3:
            # Медиана угла с учётом эквивалентности осей +90° и −90°.
            pts = [q for _, q in self.history]
            return CameraPoint(p.color, median(q.u for q in pts), median(q.v for q in pts),
                               axis(p.phi + median(axis(q.phi-p.phi) for q in pts)))


def in_range(pose, feedback):
    """Штатные лимиты и диапазон фактических замеров этой сборки."""
    if len(pose) != 3 or feedback.config_error:
        return False
    for q, ch, (lo, hi) in zip(pose, CHANNELS, LIMITS[1:]):
        low, high = feedback.calibration[ch][-2:]
        if type(q) is not int or not max(lo, low) <= q <= min(hi, high):
            return False
    return True


@dataclass(frozen=True)
class Route:
    name: str
    camera: CameraPoint
    arm: dict

    def validate(self, size, feedback):
        p = self.camera
        if (not self.name or not isinstance(p.color, str) or not p.color
                or not 0 < p.u < size[0] or not 0 < p.v < size[1]
                or not -90 <= p.phi <= 90):
            raise ValueError('Некорректная точка камеры')
        if set(self.arm) != set(PHASES) or not all(in_range(q, feedback) for q in self.arm.values()):
            raise ValueError('Нужны пять поз в пределах калибровки CH4/8/6')
        start, hover, pick, grip, lift = (self.arm[k] for k in PHASES)
        if any(q[1] != start[1] for q in self.arm.values()):
            raise ValueError('CH8 должен быть одинаковым во всех точках')
        if not (start[2] == hover[2] == pick[2] and grip[2] == lift[2]
                and grip[0] == pick[0] and pick[2] - grip[2] > 2*TOLERANCE):
            raise ValueError('Проверить раскрытие, сжатие в точке захвата и удержание при подъёме')
        travel = pick[0] - start[0]
        if not (abs(travel) > 2*TOLERANCE and 0 <= (hover[0]-start[0])/travel < 1
                and abs(hover[0]-pick[0]) > TOLERANCE and 0 <= (lift[0]-start[0])/travel < 1
                and abs(lift[0]-pick[0]) > 2*TOLERANCE):
            raise ValueError('Проверить порядок точек плеча и высоту подъёма')
        return self

    @classmethod
    def taught(cls, name, camera, measured, size, feedback):
        # Допускается только шум неподвижных осей. Не усреднять реальный ход CH8.
        arm = {k: list(map(round, measured[k])) for k in PHASES}
        for index, phases in [(1, PHASES), (2, PHASES[:3]), (0, ('pick','grip')), (2, ('grip','lift'))]:
            anchor = arm[phases[0]][index]
            for key in phases:
                if abs(measured[key][index]-anchor) > TOLERANCE:
                    raise ValueError(f'{key}: CH{CHANNELS[index]} сместился при обучении')
                arm[key][index] = anchor
        return cls(name, camera, arm).validate(size, feedback)


def select_route(routes, camera):
    matches = [r for r in routes if r.camera.matches(camera)]
    if len(matches) != 1:
        raise ValueError('Несколько подходящих маршрутов' if matches else 'Нет обученной точки в допуске')
    return matches[0]


class StablePose:
    """Три неперекрывающихся обхода ADS1115 после остановки."""
    def __init__(self, after):
        self.after = after
        self.rows = deque(maxlen=3)

    def observe(self, feedback):
        angles, error = feedback.pose()
        if error:
            self.rows.clear()
            self.after = feedback.clock()
            return None
        stamps = [feedback.samples[ch][0] for ch in CHANNELS]
        if min(stamps) <= self.after:
            return None
        self.after = max(stamps)
        self.rows.append(angles)
        cols = list(zip(*self.rows))
        if len(self.rows) == 3 and all(max(c)-min(c) <= 2 for c in cols):
            return [median(c) for c in cols]


def check_start(route, feedback, size, pose):
    route.validate(size, feedback)
    actual = list(map(round, pose))
    if not in_range(actual, feedback) or any(abs(a-b) > TOLERANCE
                                            for a,b in zip(pose, route.arm['start'])):
        raise ValueError('Рука вне обученной стартовой позы')
    return actual


class PointCycle:
    """Один проход. Время выдачи команды никогда не заменяет измерение."""
    def __init__(self, link, feedback, route, size, start_pose, *, step_tolerance=2.):
        if (link.uno_cfg or {}).get('fw') != POINT_FW:
            raise ValueError('Нужна прошивка POINT_GRASP')
        if not 0 < step_tolerance < min(STEP_DEG, TOLERANCE):
            raise ValueError('Допуск должен быть меньше шага')
        self.step_tolerance = step_tolerance
        self.link, self.fb, self.route, self.size = link, feedback, route, size
        self.command = check_start(route, feedback, size, start_pose)
        self.fixed = self.command[1]
        self.phase = 'start'
        self.message = ''
        self.sent = None
        self.last_tick = self.started = self.changed = feedback.clock()
        self.hits = 0
        self.lock = None
        self.points = ControlPoints(feedback)
        self.link.flags = POINT_FLAG

    @property
    def finished(self):
        return self.phase in ('stop', 'check_hold')

    def stop(self, reason):
        self.phase, self.message = 'stop', reason

    def tick(self, perc):
        if self.finished:
            return
        try:
            self._update(perc)
            if not self.finished:
                self.link.send(0, 0, [ROT_STOP, *self.command])
                if self.sent is None:
                    self.sent = self.fb.clock()
        except Exception as exc:
            self.stop(str(exc))
            raise

    def _update(self, perc):
        now = self.fb.clock()
        link = self.link
        if not 0 <= now-self.last_tick < .22 or not 0 <= now-link.last_tlm <= .2:
            return self.stop('Потеря телеметрии или задержка цикла')
        self.last_tick = now
        if (link.status & ST_BAD_CRC or link.pwm_l or link.pwm_r
                or (self.sent is not None and now-self.sent > .15 and link.status & ST_NO_CMD)):
            return self.stop('Uno не подтверждает стационарный режим')
        if now-self.started > 75 or now-self.changed > 2.5:
            return self.stop('Нет подтверждения точки ' + self.phase)
        pose, error = self.fb.pose()
        if error or pose is None:
            return self.stop(error or 'Нет обратной связи')
        if (abs(pose[1]-self.fixed) > TOLERANCE
                or abs(pose[1]-self.route.arm['start'][1]) > TOLERANCE):
            return self.stop('Смещение CH8')
        if self.sent is None and any(abs(x-y) > TOLERANCE for x,y in zip(pose, self.command)):
            return self.stop('Рука ушла из начальной позы')
        # Последняя проверка перед первым шагом вниз. При дальнейшем спуске
        # губки могут закрыть объект, поэтому кадр не заменяет датчики.
        if self.phase in ('start', 'hover', 'confirm') or (
                self.phase == 'pick' and self.command[0] == self.route.arm['hover'][0]):
            p = camera_point(perc, self.size)
            if not (0 <= now-perc.t <= MAX_FRAME_AGE and self.route.camera.matches(p)):
                return self.stop('Цель сместилась или потеряна')
        if self.phase == 'confirm':
            arm, offsets = self.points.update(perc.t)
            if not self.fb.arrived(self.command, self.changed):
                # При входе в confirm полный новый обход ещё не готов.
                if any(abs(a-b) > TOLERANCE for a,b in zip(pose, self.command)):
                    return self.stop('Рука сместилась над целью')
                return
            if (offsets and arm['deg'] and all(abs(a-b) <= TOLERANCE
                    for a,b in zip(arm['deg'], self.command)) and self.lock.observe(perc, self.size, now)):
                self.phase, self.changed = 'pick', now
            return

        # Один шаг по одной оси за полный обход. При застревании команда
        # больше не удаляется от реального положения в ожидании таймаута.
        goal = list(self.route.arm[self.phase])
        goal[1] = self.fixed
        if self.phase == 'lift' and abs(pose[2]-self.command[2]) > TOLERANCE:
            return self.stop('Изменение раскрытия при подъёме')
        for i in (0, 2):
            if abs(pose[i]-self.command[i]) > STEP_DEG + TOLERANCE:
                return self.stop(f'Отклонение CH{CHANNELS[i]}')
        if min(self.fb.samples[ch][0] for ch in CHANNELS) <= self.changed:
            return
        if not self.fb.arrived(self.command, self.changed):
            self.hits = 0
            return
        for i in (0, 2):
            if abs(pose[i]-self.command[i]) > self.step_tolerance:
                self.hits = 0
                return
        for i in (0, 2):
            delta = goal[i] - self.command[i]
            if delta:
                self.command[i] += max(-STEP_DEG, min(STEP_DEG, delta))
                self.changed, self.hits = now, 0
                return
        # Два разных полных обхода в допуске в каждой контрольной точке.
        self.hits += 1
        self.changed = now
        if self.hits < 2:
            return
        self.hits = 0
        if self.phase == 'hover':
            self.phase = 'confirm'
            self.lock = CameraLock(now)
        elif self.phase == 'lift':
            self.phase = 'check_hold'
            self.message = 'Подъём подтверждён по углам. Проверьте удержание предмета.'
        else:
            self.phase = PHASES[PHASES.index(self.phase)+1]
