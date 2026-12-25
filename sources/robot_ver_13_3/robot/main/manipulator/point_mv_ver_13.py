"""Отдельная точка M. Команда Uno в её собственной шкале, ошибка только в мВ."""
from dataclasses import dataclass
from hashlib import sha256
import json
from math import isfinite
from statistics import median
from collections import deque

from arm_feedback_ver_13 import CHANNELS
from point_grasp_ver_13 import POINT_FW, POINT_FLAG
from robot_common_ver_13 import LIMITS, ROT_STOP, ST_BAD_CRC, ST_NO_CMD

BAND = 12                         # мВ, по допуску записи эталона 13.3
SCANS = 5
MOVING = (0, 2)


def require(ok, message):
    if not ok:
        raise ValueError(message)


def vector(row):
    require(isinstance(row, (list, tuple)) and len(row) == 3 and
            all(type(v) is int and 10 < v < 5100 for v in row),
            'Нужны три действительных измерения в мВ')
    return tuple(row)


def stable(rows):
    require(isinstance(rows, (list, tuple)) and len(rows) == SCANS,
            'Нужны пять отдельных обходов АЦП')
    columns = list(zip(*(vector(r) for r in rows)))
    for ch, values in zip(CHANNELS, columns):
        span = max(values)-min(values)
        require(span <= BAND, f'CH{ch}: разброс {span} мВ, допустимо {BAND}')
    return tuple(median(col) for col in columns)


def near(actual, expected):
    return all(abs(a-b) <= BAND for a, b in zip(vector(actual), vector(expected)))


@dataclass(frozen=True)
class Profile:
    """Для плеча и губок две пары [команда, мВ] в порядке старт → предел.
    Для CH8 только одна проверенная команда удержания.
    """
    start: tuple
    hold: tuple
    end: tuple
    edge: tuple
    tag: str

    @classmethod
    def load(cls, data, *, simulation=False):
        kind = 'simulation_only' if simulation else 'measured_1010'
        require(isinstance(data, dict) and data.get('source') == kind
                and data.get('version') == 1 and data.get('channels') == list(CHANNELS),
                'Нужен измеренный профиль этого монтажа CH4/8/6 для 1010')
        rows = []
        for i, ch in enumerate(CHANNELS):
            points = data.get(f'CH{ch}')
            require(isinstance(points, list) and len(points) == (1 if ch == 8 else 2),
                    f'CH{ch}: проверьте число опорных пар')
            lo, hi = LIMITS[i+1]
            for p in points:
                require(isinstance(p, list) and len(p) == 2 and all(type(x) is int for x in p)
                        and lo <= p[0] <= hi and 10 < p[1] < 5100, f'CH{ch}: недопустимая пара')
            if ch != 8:
                dq = abs(points[1][0]-points[0][0])
                dv = abs(points[1][1]-points[0][1])
                require(dq > 0 and dv > 2*BAND and dv >= 3*dq,
                        f'CH{ch}: невозможно определить направление и рабочий ход')
                if ch == 6:
                    require(points[0][0] > points[1][0], 'На старте губки должны быть открыты')
            rows.append(points)
        tag = sha256(json.dumps(data, sort_keys=True, allow_nan=False).encode()).hexdigest()
        return cls(*(tuple(axis[pos][unit] for axis in rows)
                     for pos, unit in ((0,0),(0,1),(-1,0),(-1,1))), tag)

    def validate(self, target):
        goal = vector(target)
        require(abs(goal[1]-self.hold[1]) <= BAND, 'Другая поза CH8, перемещение локтя запрещено')
        for i in MOVING:
            lo, hi = sorted((self.hold[i], self.edge[i]))
            require(lo <= goal[i] <= hi or abs(goal[i]-self.hold[i]) <= BAND,
                    f'CH{CHANNELS[i]}: цель вне измеренного участка')
        return goal

    def check(self, target, initial):
        self.validate(target)
        require(near(initial, self.hold), 'Рука вне измеренной стартовой позы')
        require(abs(initial[1]-target[1]) <= BAND, 'CH8 не совпадает с локтем точки')


def current(fb, now):
    values, times = [], []
    for ch in CHANNELS:
        t, v = fb.samples.get(ch, (-1, None))
        require(v is not None and isfinite(v) and .01 < v < 5.1 and 0 <= now-t <= .48,
                f'CH{ch}: потеря или устаревание обратной связи')
        values.append(round(v*1000))
        times.append(t)
    require(max(times)-min(times) <= .32, 'Несогласованные измерения АЦП')
    return vector(values), times


def transport(link, now):
    require((link.uno_cfg or {}).get('fw') == POINT_FW, 'Нужна прошивка 1010')
    require(0 <= now-link.last_tlm <= .2 and not link.status & ST_BAD_CRC,
            'Потеря телеметрии или ошибка CRC')
    require(not link.pwm_l and not link.pwm_r, 'Активны колёса')


def health(link, now, errors):
    transport(link,now)
    require(link.ads_ok and link.ads_errors == errors, 'Ошибка АЦП')


class Window:
    """Собирает пять полных новых обходов, пока Jog продолжает обслуживать Uno."""
    def __init__(self, after):
        self.after = after
        self.rows = deque(maxlen=SCANS)

    def observe(self, fb):
        mv, times = current(fb, fb.clock())
        if min(times) > self.after:
            self.after = max(times)
            self.rows.append(mv)

    def read(self):
        rows = list(self.rows)
        require(len(rows) == SCANS, 'Дождитесь пяти полных обходов датчиков')
        stable(rows)
        return rows


def acquire(link, fb, sleep, *, diagnostic=False):
    """Не использовать буфер, накопленный, пока оператор вводил команду."""
    link.ser.reset_input_buffer()
    link.buf.clear()
    fb.samples.clear()
    fb.confirmed_at = None
    since = start = fb.clock()
    errors = link.ads_errors
    rows = []
    while fb.clock()-start < 5:
        sleep(.05)
        link.poll()
        fb.poll(link)
        if link.ads_errors != errors or not link.ads_ok:
            errors = link.ads_errors
            rows.clear()
            since = fb.clock()
            continue
        if len(fb.samples) != 3:
            rows.clear()
            continue
        now = fb.clock()
        health(link, now, errors)
        mv, times = current(fb, now)
        if min(times) <= since:
            continue
        since = max(times)
        rows.append(mv)
        if len(rows) == SCANS:
            if not diagnostic:
                stable(rows)
            return rows
    raise ValueError('Нет пяти свежих обходов АЦП')


def check_step(p, i, distance):
    """Отрицательное или слишком большое смещение останавливает передачу
    сразу после ответа оси, даже если ещё нет нового полного обхода."""
    slope = abs((p.edge[i]-p.hold[i])/(p.end[i]-p.start[i]))
    require(distance >= -3, f'CH{CHANNELS[i]}: обратное направление')
    require(distance <= 2*slope+BAND, f'CH{CHANNELS[i]}: скачок измерения')
    return distance >= max(3, .25*slope)


class SpikeCheck:
    """Одна сомнительная выборка неподвижной оси. Цель заморожена до двух новых замеров."""
    def __init__(self):
        self.axis = None
        self.last = None
        self.since = None
        self.clean = 0
        self.events = []
        self.paused = False
        self.cooldown = 0

    def observe(self, mv, times, now, refs, enabled):
        # refs содержит только неподвижные оси. Все пределы и шаги проверяются отдельно.
        bad = [i for i, ref in refs.items() if abs(mv[i]-ref) > BAND]
        self.paused = False
        if self.axis is None:
            if not bad:
                if self.cooldown and min(times) > self.last:
                    self.cooldown -= 1
                    self.last = max(times)
                return False
            i = bad[0]
            require(enabled and not self.cooldown and len(bad)==1 and
                    abs(mv[i]-refs[i]) <= 90 and now-times[i] <= .10,
                    f'Сдвиг CH{CHANNELS[i]}')
            self.axis, self.since, self.last, self.clean = i, now, times[i], 0
            self.events.append((now,CHANNELS[i],mv[i],refs[i]))
            print(f'CH{CHANNELS[i]}: {mv[i]} мВ. Перепроверяю, шаги приостановлены.',flush=True)
        else:
            i = self.axis
            require(enabled and i in refs and times[i]>=self.last and now-self.since<.96,
                    f'CH{CHANNELS[i]}: не подтверждено удержание')
            if times[i] == self.last:
                require(not bad or (bad==[i] and not self.clean and mv[i]==self.events[-1][2]),
                        f'Сдвиг CH{CHANNELS[bad[0]]}' if bad else 'Сдвиг')
            else:
                require(not bad and times[i]-self.last<=.48, f'Сдвиг CH{CHANNELS[i]}')
                self.last = times[i]
                self.clean += 1
                if self.clean == 2:
                    self.axis = None
                    self.cooldown = SCANS
                    print(f'CH{CHANNELS[i]}: два свежих замера в допуске.',flush=True)
        self.paused = True
        return True


class Replay:
    """Один проход от измеренного старта. Сначала плечо, затем губки.
    После остановки нет автоповтора, возврата или попытки разжать губки.
    """
    def __init__(self, link, fb, profile, target, initial):
        self.link, self.fb, self.profile = link, fb, profile
        self.target = vector(target)
        self.initial = stable(initial)
        profile.check(target, self.initial)
        self.cmd = list(profile.start)
        self.started = self.last = self.changed = self.after = fb.clock()
        self.errors = link.ads_errors
        self.phase, self.reason = 'start', ''
        self.pending = None
        self.hits = 0
        self.sent = False
        self.mv = self.initial
        self.spikes = SpikeCheck()

    @property
    def finished(self):
        return self.phase in ('stop', 'reached')

    def tick(self, *, hold=False):
        if self.finished:
            return
        try:
            self._tick(hold)
        except Exception as exc:
            self.phase, self.reason = 'stop', str(exc)
            raise

    def _tick(self, hold):
        now = self.fb.clock()
        p, link = self.profile, self.link
        health(link, now, self.errors)
        require(0 <= now-self.last < .22, 'Задержка цикла')
        self.last = now
        require(now-self.started <= 90 and now-self.changed <= 2.5,
                'Нет подтверждения изменения положения')
        self.mv, times = current(self.fb, now)
        mv = self.mv
        refs = {1:p.hold[1]}
        if abs(mv[1]-self.target[1]) > abs(mv[1]-p.hold[1]):
            refs[1] = self.target[1]
        if not self.sent:
            p.check(self.target, mv)
            require(near(mv, self.initial), 'Поза изменилась перед первым сигналом')
            if near(mv, self.target) and near(self.initial, self.target):
                self.phase = 'reached'
                return
        elif now-self.started > .15:
            require(not link.status & ST_NO_CMD, 'Нет подтверждения Uno')
        for i in MOVING:
            lo, hi = sorted((p.hold[i], p.edge[i]))
            require(lo-BAND <= mv[i] <= hi+BAND, f'CH{CHANNELS[i]} вне рабочего участка')
            if self.phase == 'start' or self.phase == 'CH4' and i == 2:
                refs[i] = p.hold[i]
            if self.phase == 'CH6' and i == 0:
                refs[i] = self.target[i]
        if self.pending is not None:
            i = 0 if self.phase == 'CH4' else 2
            sign = 1 if p.edge[i] > p.hold[i] else -1
            check_step(p, i, sign*(mv[i]-self.pending))
            require(sign*(mv[i]-self.target[i]) <= BAND, f'{self.phase}: цель пройдена')
        if self.spikes.observe(mv,times,now,refs,
                               self.sent and not hold and self.phase!='start' and now-self.started>=.6):
            self.after = now
            self.hits = 0
            hold = True
        if self.sent and not hold and min(times) > self.after:
            self.after = max(times)
            self.advance(now)
        if not self.finished:
            link.flags = POINT_FLAG
            link.send(0, 0, [ROT_STOP, *self.cmd])
            self.sent = True

    def advance(self, now):
        if self.phase == 'start':
            self.phase = 'CH4'
        i = 0 if self.phase == 'CH4' else 2
        p = self.profile
        direction = 1 if p.edge[i] > p.hold[i] else -1
        error = direction*(self.target[i]-self.mv[i])
        require(error >= -BAND, f'{self.phase}: цель пройдена')
        if self.pending is not None:
            progress = direction*(self.mv[i]-self.pending)
            if not check_step(p, i, progress) and error > BAND:
                return
            self.pending = None
        if error <= BAND:
            self.hits += 1
            if self.hits >= 2:
                self.phase = 'CH6' if i == 0 else 'reached'
                self.hits, self.changed = 0, now
            return
        require(self.cmd[i] != p.end[i], f'{self.phase}: достигнут предел команды')
        self.hits = 0
        self.cmd[i] += 1 if p.end[i] > p.start[i] else -1
        self.pending = self.mv[i]
        self.changed = now
        # Не принимать частично выполненный шаг за конечную позу.
        self.after = now + .12


class Jog:
    """Ручная подача. Одно подтверждённое нажатие — одна единица команды."""
    KEYS = {'w': (0, 1), 's': (0, -1), 'o': (2, 1), 'c': (2, -1)}

    def __init__(self, link, fb, profile, rows):
        base = stable(rows)
        profile.check(profile.hold, base)
        self._begin(link, fb, profile, base, profile.start)

    def _begin(self, link, fb, profile, base, cmd):
        self.link, self.fb, self.profile = link, fb, profile
        self.base = base
        self.cmd = list(cmd)
        self.started = self.last = self.after = self.changed = fb.clock()
        self.errors = link.ads_errors
        self.pending = None
        self.hits = 0
        self.stopped = False
        self.window = Window(self.started)
        self.spikes = SpikeCheck()
        self.continuing = False
        self.sent = False

    @classmethod
    def resume(cls, replay):
        """Передаём управление с теми же заданиями, только после успешного GO."""
        require(replay.phase == 'reached' and replay.sent and near(replay.mv, replay.target),
                'Возобновление без подтверждения точки запрещено')
        c = cls.__new__(cls)
        c._begin(replay.link, replay.fb, replay.profile, replay.mv, replay.cmd)
        c.last = replay.last
        c.errors = replay.errors
        c.continuing = True
        c.sent = True
        return c

    @property
    def ready(self):
        return not self.stopped and not self.spikes.paused and self.hits >= 2 and self.pending is None

    def capture(self):
        require(self.ready, 'Шаг ещё не подтверждён')
        return self.window.read()

    def tick(self, key=''):
        require(not self.stopped, 'Сеанс окончен')
        try:
            self.update(key)
        except Exception:
            self.stopped = True
            raise

    def update(self, key):
        p, link = self.profile, self.link
        now = self.fb.clock()
        health(link, now, self.errors)
        require(0 <= now-self.last < .22, 'Задержка цикла')
        self.last = now
        require((not self.continuing and now-self.started <= .15) or not link.status & ST_NO_CMD,
                'Uno не принимает команды')
        mv, times = current(self.fb, now)
        if not self.continuing and self.hits == 0 and self.pending is None:
            p.check(p.hold, mv)
        refs = {1:p.hold[1]}
        for i in MOVING:
            lo, hi = sorted((p.hold[i], p.edge[i]))
            require(lo-BAND <= mv[i] <= hi+BAND, f'CH{CHANNELS[i]} вне диапазона')
            if self.pending is None or self.pending[0] != i:
                refs[i] = self.base[i]
        moved = False
        if self.pending is not None:
            require(now-self.changed <= 1.8, 'Движение не подтверждено')
            axis, sign = self.pending
            distance = sign*(mv[axis]-self.base[axis])
            moved = check_step(p, axis, distance)
        if self.spikes.observe(mv,times,now,refs,self.sent and now-self.started>=.6):
            self.after = now
            self.window = Window(now)
        if min(times) > self.after:
            self.after = max(times)
            if self.pending is None or moved:
                self.hits += 1
                if self.pending is not None and self.hits >= 2:
                    self.base = tuple(mv[i] if i == axis else self.base[i] for i in range(3))
                    self.pending = None
            else:
                self.hits = 0
        if self.ready:
            self.window.observe(self.fb)
        if key in self.KEYS and self.ready:
            i, step = self.KEYS[key]
            lo, hi = sorted((p.start[i], p.end[i]))
            require(lo <= self.cmd[i]+step <= hi, 'Предел ручного хода')
            sign = 1 if (p.edge[i]-p.hold[i])*(p.end[i]-p.start[i])*step > 0 else -1
            # Изменение нагрузки от другой оси в пределах допуска уже проверено.
            # Сравниваем шаг с последним показанием непосредственно перед ним.
            self.base = tuple(mv[j] if j==i else self.base[j] for j in range(3))
            self.pending, self.hits = (i, sign), 0
            self.window = Window(now)
            self.cmd[i] += step
            self.after = self.changed = now
        link.flags = POINT_FLAG
        link.send(0, 0, [ROT_STOP, *self.cmd])
        self.sent = True


class FeedbackGap:
    """Краткий пропуск данных при исправной связи с Uno. Выполняется до обработки ввода."""
    TIMEOUT = 1.5

    def __init__(self):
        self.since = None
        self.resume_until = None

    def handle(self, c, line):
        now, link = c.fb.clock(), c.link
        transport(link, now)
        require(0 <= now-c.last < .22, 'Задержка цикла')
        lost = link.ads_errors != c.errors or not link.ads_ok
        samples = c.fb.samples
        missing = any(samples.get(ch,(0,None))[1] is None or
                      now-samples[ch][0] > .48 for ch in CHANNELS)
        if c.spikes.axis is not None:
            require(not lost and not missing, 'Потеря обратной связи при перепроверке скачка')
        if not lost and not missing and self.since is None:
            if self.resume_until is None:
                return False
            require(now <= self.resume_until, 'Время подтверждения истекло')
            require(not link.status & ST_NO_CMD,'Нет подтверждения Uno')
            require(near(current(c.fb,now)[0], self.rows[-1]), 'Сдвиг при ожидании команды R')
            if line is not None:
                if line.strip().lower() != 'r':
                    raise ValueError('Возврат прерван')
                self.resume_until = None
                c.after = now
                return False
            c.tick(hold=True)
            if c.pending is None:
                c.changed = now
            return True

        require(c.sent and not link.status & ST_NO_CMD, 'Нет подтверждённой команды удержания')
        if self.since is None:
            self.since = self.after = now
            self.rows = []
            self.resume_until = None
            if isinstance(c,Jog):
                c.window = Window(now)
            print('Нет показаний. Задание зафиксировано, ввод шагов сброшен.',flush=True)
        require(now-self.since < self.TIMEOUT, 'Ошибка АЦП: связь не восстановлена за 1,5 с')
        # Даже неполный обход может показать реальное смещение или обрыв провода.
        for i,ch in enumerate(CHANNELS):
            t,v = samples.get(ch, (0,None))
            if v is None or now-t > .48:
                continue
            require(isfinite(v) and .01<v<5.1 and t<=now, f'CH{ch}: недействительное напряжение')
            value = round(v*1000)
            lo,hi = sorted((c.profile.hold[i],c.profile.edge[i]))
            require(lo-BAND <= value <= hi+BAND, f'CH{ch}: выход за пределы')
            if isinstance(c,Jog):
                if c.pending is not None and c.pending[0]==i:
                    check_step(c.profile,i,c.pending[1]*(value-c.base[i]))
                else:
                    require(abs(value-c.base[i])<=BAND, f'Сдвиг CH{ch}')
            else:
                if i==1 or c.phase=='CH6' and i==0:
                    require(abs(value-c.target[i])<=BAND, f'Сдвиг CH{ch}')
                elif c.phase=='start' or c.phase=='CH4' and i==2:
                    require(abs(value-c.profile.hold[i])<=BAND, f'Сдвиг CH{ch}')
                elif c.pending is not None:
                    sign=1 if c.profile.edge[i]>c.profile.hold[i] else -1
                    check_step(c.profile,i,sign*(value-c.pending))
                    require(sign*(value-c.target[i])<=BAND, f'CH{ch}: цель пройдена')
        if lost:
            self.rows.clear()
            self.after=now
            c.errors=link.ads_errors
        elif not missing:
            mv,times=current(c.fb,now)
            if min(times)>self.after:
                self.after=max(times)
                self.rows.append(mv)
                if len(self.rows)==2:
                    require(near(*self.rows), 'Нестабильная поза после пропуска')
                    self.since=None
                    c.after=now
                    if isinstance(c,Replay):
                        self.resume_until=now+10
                        c.hits=0
                        if c.pending is not None:
                            i=0 if c.phase=='CH4' else 2
                            sign=1 if c.profile.edge[i]>c.profile.hold[i] else -1
                            require(check_step(c.profile,i,sign*(mv[i]-c.pending))
                                    or abs(mv[i]-c.target[i])<=BAND,'Последний шаг не подтверждён')
                            c.pending=None
                        c.changed=now
                        print('Датчики восстановлены. R + Enter за 10 с продолжит GO. X — выход.')
                    else:
                        c.window=Window(now)
                        print('Датчики восстановлены. Введите новую команду.')
        # Тот же кадр поддерживает watchdog 1010. Никакого нового целевого положения.
        c.last=now
        link.flags=POINT_FLAG
        link.send(0,0,[ROT_STOP,*c.cmd])
        return True


class Teach:
    """Снятие пяти пар на 1010. Один ручной шаг, затем пять новых обходов."""
    TRAVEL=12

    def __init__(self,link,fb,q,rows,*,free=False):
        require(len(q)==3 and all(type(a) is int and lo<=a<=hi for a,(lo,hi) in zip(q,LIMITS[1:])),
                'Нужны три допустимых задания 1010')
        require(not free or tuple(q)==(90,90,90),'Свободные валы — только середина')
        self.link,self.fb,self.free=link,fb,free
        self.start,self.cmd=tuple(q),list(q)
        self.initial=stable(rows)
        self.base=self.hold=None
        self.slope={}
        self.edge={}
        self.errors=link.ads_errors
        self.sent=self.ready=self.stopped=False
        self.pending=None
        self.last=self.started=self.changed=fb.clock()
        self.window=Window(self.started+.5)
        self.gap=None

    def record(self,mv):
        if self.hold is None:
            self.hold=mv
        if self.pending is not None:
            i,step=self.pending
            diff=mv[i]-self.base[i]
            require(abs(diff)>=3 and abs(diff)<=90,f'CH{CHANNELS[i]}: шаг не подтверждён или скачок')
            require(i not in self.slope or self.slope[i]*step*diff>0, 'Движение в обратную сторону')
            self.slope[i]=diff*step
            offset=self.cmd[i]-self.start[i]
            if offset and (i not in self.edge or abs(offset)>abs(self.edge[i][0]-self.start[i])):
                self.edge[i]=[self.cmd[i],mv[i]]
            if not offset:
                require(near(mv,self.hold),'Не подтверждён возврат на старт')
        self.base=mv
        self.pending=None
        self.ready=True

    def raw(self):
        require(self.ready and tuple(self.cmd)==self.start,'Вернитесь на старт обеими осями')
        require(near(stable(self.window.read()),self.hold),'Поза ушла со старта')
        require(all(i in self.edge for i in MOVING),'Нужны движения плечом и губками')
        data=dict(version=1,source='measured_1010',channels=list(CHANNELS))
        for i,ch in enumerate(CHANNELS):
            data[f'CH{ch}']=[[self.start[i],self.hold[i]]]+([self.edge[i]] if i in MOVING else [])
        Profile.load(data)
        return data

    def allowed(self,key):
        i,step=Jog.KEYS[key]
        val=self.cmd[i]+step
        lo,hi=LIMITS[i+1]
        if not self.ready or not lo<=val<=hi or abs(val-self.start[i])>self.TRAVEL:
            return False
        if i==2 and val>self.start[i]:
            return False
        if i in self.edge and (val-self.start[i])*(self.edge[i][0]-self.start[i])<0:
            return False
        return self.cmd[2-i]==self.start[2-i]

    def tick(self,key=''):
        require(not self.stopped,'Калибровка завершена')
        try:
            self.update(key)
        except Exception:
            self.stopped=True
            raise

    def update(self,key):
        now=self.fb.clock()
        link=self.link
        transport(link,now)
        require(0<=now-self.last<.22,'Задержка цикла')
        require(now-self.started<=.15 or not link.status & ST_NO_CMD,'Нет подтверждения Uno')
        self.last=now
        require(self.ready or now-self.changed<5,'Нет устойчивых показаний при калибровке')
        lost=not link.ads_ok or self.errors!=link.ads_errors
        self.errors=link.ads_errors
        for i,ch in enumerate(CHANNELS):
            t,v=self.fb.samples.get(ch,(0,None))
            if v is None or now-t>.48:
                lost=True
                continue
            require(isfinite(v) and .01<v<5.1 and t<=now,f'CH{ch}: неверное напряжение')
            x=round(v*1000)
            if self.hold is None:
                if not self.free or not self.sent:
                    require(abs(x-self.initial[i])<=BAND,f'CH{ch}: неверное начальное задание')
            elif self.pending and self.pending[0]==i:
                delta=x-self.base[i]
                require(abs(delta)<=90,'Слишком большой шаг')
                if i in self.slope and abs(delta)>3:
                    require(delta*self.slope[i]*self.pending[1]>0,'Обратное направление')
            else:
                require(abs(x-self.base[i])<=BAND,f'Сдвиг CH{ch}')
                if self.cmd[i]==self.start[i]:
                    require(abs(x-self.hold[i])<=BAND,f'Сдвиг CH{ch} от старта')
        if lost:
            require(self.sent and not link.status & ST_NO_CMD,'Нет показаний для старта')
            if self.gap is None:
                self.gap=now
                if self.ready:
                    self.ready=False
                    self.changed=now
            require(now-self.gap<FeedbackGap.TIMEOUT,'Ошибка АЦП при калибровке')
            self.window=Window(now)
        else:
            self.gap=None
            self.window.observe(self.fb)
            if not self.ready and len(self.window.rows)==SCANS:
                self.record(stable(self.window.read()))
            elif key in Jog.KEYS and self.allowed(key):
                rows=self.window.read()
                require(near(stable(rows),self.base),'Поза изменилась')
                i,step=Jog.KEYS[key]
                self.pending=(i,step)
                self.cmd[i]+=step
                self.ready=False
                self.changed=now
                self.window=Window(now+.2)
        link.flags=POINT_FLAG
        link.send(0,0,[ROT_STOP,*self.cmd])
        self.sent=True
