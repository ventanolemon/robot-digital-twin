"""Interactive controls for the virtual arm. All positions go through the simulator link."""

import math

from lab_near.pick_control import Point

from .oval import Transfer, turn

LIMITS = ((-180, 180), (13, 167), (13, 167), (26, 124))
STEPS = {
    'hover': 'Подвод',
    'down': 'Опускание',
    'close': 'Сжатие',
    'lift': 'Подъём',
    'open': 'Раскрытие',
    'home': 'Обзор',
    'carry': 'Над бортом',
    'rotate': 'Поворот',
    'release': 'Разжим над контейнером',
    'clear': 'Отвод',
}


def yaw(br):
    return float(br.tw.servos[0].angle - 90)


class ManualArm:
    """One operator command at a time. A step never starts the next one."""

    def __init__(self, lab):
        self.pause_after = True
        self.reach = None
        self.side = lab.nav.side or (1 if not lab.obs or lab.obs.left >= 0 else -1)
        self.ready(lab)

    def ready(self, lab):
        self.goal = [round(yaw(lab.br)), *lab.pose]
        self.moving = self.turning = False
        self.segment = None
        self.settled = 0
        self.label = ''
        self.time = lab.br.t

    def begin(self, lab, label):
        self.label = label
        self.time = lab.br.t
        self.settled = 0
        self.moving = True
        lab.phase = label
        lab.message = ''
        lab.frozen = False
        lab.next_tick = lab.br.k
        lab.next_frame = lab.br.t

    def set_axis(self, lab, axis, value):
        if not isinstance(axis, int) or not 0 <= axis < 4 or not math.isfinite(value):
            raise ValueError('Неверная команда для сустава')
        lo, hi = LIMITS[axis]
        if self.segment or not self.moving:
            self.ready(lab)
        self.goal[axis] = round(min(hi, max(lo, value)))
        self.turning |= axis == 0
        self.begin(lab, ('Основание', 'Плечо', 'Локоть', 'Губки')[axis])

    def preset(self, lab, name):
        if name not in STEPS:
            raise ValueError('Неизвестное положение руки')
        self.ready(lab)
        table = lab.bench.table
        if name in ('hover', 'down'):
            # Only the longitudinal reach comes from the camera. The operator
            # chooses alignment, closure, lifting, rotation and release.
            if name == 'hover' or self.reach is None:
                obs = lab.obs
                self.reach = 71
                if obs and obs.camera == 'near':
                    self.side = 1 if obs.left >= 0 else -1
                    self.reach = round(1000 * (obs.forward - lab.br.geo['arm']['base']['pos'][0]))
                    self.reach = max(table.rows[0][0], min(table.rows[-1][0], self.reach))
            pose = table.plan(Point(0, self.reach))[int(name == 'down')][1]
            self.goal[1:3] = pose[:2]
        elif name == 'lift':
            self.goal[1:3] = table.lift
        elif name in ('open', 'close'):
            self.goal[3] = table.opened if name == 'open' else table.closed
        elif name == 'home':
            self.goal[:3] = [0, *lab.observe_pose[:2]]
            self.turning = True
        else:
            # Use just the selected portion of the calibrated carry path.
            start, self.end = {'carry': (0, 1), 'rotate': (1, 2), 'release': (2, 4), 'clear': (4, 5)}[name]
            if name in ('release', 'clear') and abs(yaw(lab.br)) > 90:
                self.side = 1 if yaw(lab.br) > 0 else -1
            self.segment = Transfer(lab.pose, self.side)
            self.segment.i = start
            if name in ('carry', 'rotate'):
                # A movement must not open closed jaws or close empty ones.
                stage, ticks, pose, angle = self.segment.plan[start]
                aperture = lab.pose[2]
                if name == 'carry' and aperture <= table.closed:
                    aperture = min(aperture, pose[2])
                self.segment.plan[start] = stage, ticks, (*pose[:2], aperture), angle
            _, _, pose, angle = self.segment.plan[self.end - 1]
            self.goal = [angle, *pose]
        self.begin(lab, STEPS[name])

    def advance(self, lab):
        if not self.moving:
            return False
        if self.segment is not None:
            _, lab.pose, lab.rotation = self.segment.advance(lab.br)
            done = self.segment.i == self.end
        else:
            lab.rotation = turn(lab.br, self.goal[0]) if self.turning else 115
            delta = [goal - ref for goal, ref in zip(self.goal[1:], lab.pose)]
            distance = max(map(abs, delta))
            # Coordinate shoulder and elbow. Slow down if the motor lags.
            feedback = lab.bench.feedback()
            if feedback is None:
                return self.finish(lab, 'Нет обратной связи от руки')
            lag = max(abs(x - y) for x, y in zip(feedback, lab.pose))
            if distance and lag <= 4:
                fraction = min(1.0, 1.5 / distance)
                pose = tuple(x + fraction * y for x, y in zip(lab.pose, delta))
                if max(abs(x - y) for x, y in zip(feedback, pose)) <= 4:
                    lab.pose = pose
            aligned = not self.turning or abs(yaw(lab.br) - self.goal[0]) < 1
            self.settled = self.settled + 1 if distance < 0.01 and aligned and lag <= 4 else 0
            done = self.settled >= (17 if self.label == STEPS['lift'] else 5)
        if done:
            return self.finish(lab, '')
        if lab.br.t - self.time > 9:
            return self.finish(lab, 'Движение остановлено. Проверьте положение руки.')
        return False

    def finish(self, lab, message):
        self.ready(lab)
        lab.rotation = 115
        lab.phase = 'Ручное управление'
        lab.message = message
        return self.pause_after and lab.wheels == (0, 0)

    def status(self):
        return {
            'target': [round(a, 1) for a in self.goal],
            'moving': self.moving,
            'pauseAfter': self.pause_after,
        }
