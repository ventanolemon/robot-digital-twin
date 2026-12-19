"""Small motion primitives for Test_Manip. No camera or robot-complex dependencies."""
import math
from dataclasses import dataclass

HOME = (13.0, 13.0, 120.0)  # ver_9: транспортная поза — совпадает с исходной позой прошивки Uno
ROT_STOP = 115
HARD_LIMITS = ((13, 167), (13, 167), (26, 124))


def number(value, name, low=-1e6, high=1e6):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f'{name}: ожидается число')
    if not math.isfinite(value) or not low <= value <= high:
        raise ValueError(f'{name}: допустимый диапазон {low}…{high}')
    return float(value)


def limits_from_config(cfg):
    limits = []
    for name, hard in zip(('shoulder_limits', 'elbow_limits', 'grip_limits'), HARD_LIMITS):
        pair = cfg[name]
        if len(pair) != 2:
            raise ValueError(f'{name}: нужны два предела')
        lo, hi = (number(v, name, *hard) for v in pair)
        if lo >= hi:
            raise ValueError(f'{name}: нижний предел должен быть меньше верхнего')
        limits.append((lo, hi))
    return tuple(limits)


def validate_pose(pose, limits=HARD_LIMITS):
    if len(pose) != 3:
        raise ValueError('Поза: нижний сустав, средний сустав, захват')
    result = tuple(number(v, 'Угол серво', *lim) for v, lim in zip(pose, limits))
    if any(not lo <= round(v) <= hi for v, (lo, hi) in zip(result, limits)):
        raise ValueError('Округлённая команда выходит за пределы суставов')
    return result


def validate_base(command):
    number(command, 'Команда основания', ROT_STOP-20, ROT_STOP+20)
    if int(command) != command:
        raise ValueError('Команда основания должна быть целым числом')
    return int(command)


@dataclass(frozen=True)
class Step:
    name: str
    pose: tuple
    seconds: float
    base: int = ROT_STOP


def movement(name, start, end, speed, pause=0.0):
    duration = max(max(abs(a-b) for a, b in zip(start, end))/speed, 0.1)
    out = [Step(name, tuple(end), duration)]
    if pause:
        out.append(Step(name + ' — выдержка', tuple(end), pause))
    return out


def validate_steps(steps, cfg):
    limits = limits_from_config(cfg['arm'])
    if not steps:
        raise ValueError('Пустой сценарий')
    for s in steps:
        validate_pose(s.pose, limits)
        number(s.seconds, 'Длительность этапа', 0.01, 30)
        validate_base(s.base)
    # Turning the base is allowed only with the other joints stationary.
    previous = HOME
    for s in steps:
        if s.base != ROT_STOP and tuple(s.pose) != tuple(previous):
            raise ValueError('Одновременный поворот основания и движение суставов запрещены')
        previous = s.pose
    return steps


def wave_steps(cfg):
    """Test 1: wave with positional joints, then open/close; base stays still."""
    wave, arm = cfg['test1'], cfg['arm']
    cycles = number(wave['cycles'], 'cycles', 1, 10)
    if int(cycles) != cycles:
        raise ValueError('cycles должен быть целым')
    steps, cur = [], HOME
    for _ in range(int(cycles)):
        for pose in wave['poses']:
            steps.extend(movement('Взмах', cur, pose, arm['speed_deg_s'], 0.3))
            cur = tuple(pose)
    for name, pose in [('Открыть захват', (*HOME[:2], arm['grip_open'])),
                       ('Закрыть захват', (*HOME[:2], arm['grip_closed'])), ('Исходная поза', HOME)]:
        steps.extend(movement(name, cur, pose, arm['speed_deg_s'], 0.5))
        cur = tuple(pose)
    return validate_steps(steps, cfg)


def pick_place_steps(cfg):
    """Test 2: the measured front/rear sequence; no guessed floor/container poses."""
    p, arm = cfg['test2'], cfg['arm']
    if p['calibrated'] is not True:
        raise ValueError('Тест 2 ещё не обучен. Запустите --teach --execute и сохраните точки 1–4.')
    for name in ('floor_pose', 'lift_pose', 'drop_pose'):
        if not isinstance(p[name], list) or len(p[name]) != 2:
            raise ValueError(f'{name}: нужно сохранить два угла')
    for name in ('to_rear', 'to_front'):
        turn = p[name]
        validate_base(turn['command'])
        if turn['command'] == ROT_STOP:
            raise ValueError('Поворот основания не может быть STOP')
        number(turn['seconds'], name, 0.05, 20)
    if (p['to_rear']['command']-ROT_STOP)*(p['to_front']['command']-ROT_STOP) >= 0:
        raise ValueError('Повороты к контейнеру и обратно должны иметь разные направления')
    go, gc = arm['grip_open'], arm['grip_closed']
    steps, cur = [], HOME

    def move(name, pose, speed=None):
        nonlocal cur
        steps.extend(movement(name, cur, pose, speed or arm['speed_deg_s'], arm['settle_s']))
        cur = tuple(pose)

    move('Раскрыть', (*cur[:2], go))
    move('Над полом', (*p['lift_pose'], go))
    move('Опустить к полу', (*p['floor_pose'], go), arm['slow_speed_deg_s'])
    move('Сжать', (*p['floor_pose'], gc), arm['slow_speed_deg_s'])
    steps.append(Step('Удержать', cur, arm['hold_s']))
    move('Поднять', (*p['lift_pose'], gc), arm['slow_speed_deg_s'])
    steps.append(Step('Повернуть к заднему контейнеру', cur, p['to_rear']['seconds'], p['to_rear']['command']))
    steps.append(Step('Остановить основание', cur, arm['settle_s']))
    move('Подвести над контейнером', (*p['drop_pose'], gc), arm['slow_speed_deg_s'])
    move('Отпустить предмет', (*p['drop_pose'], go))
    steps.append(Step('Выдержка выгрузки', cur, arm['hold_s']))
    move('Поднять перед возвратом', (*p['lift_pose'], go), arm['slow_speed_deg_s'])
    steps.append(Step('Вернуться вперёд', cur, p['to_front']['seconds'], p['to_front']['command']))
    steps.append(Step('Остановить основание', cur, arm['settle_s']))
    move('Исходная поза', HOME)
    return validate_steps(steps, cfg)


def aim_steps(cfg, target):
    """Test 3: bounded direction demonstration, not IK or a grasp prediction."""
    p, arm = cfg['test3'], cfg['arm']
    dx = target['u'] - p['center_x']
    steps, cur = [], HOME
    if abs(dx) > p['deadband_x']:
        direction = (1 if dx > 0 else -1) * p['base_direction']
        seconds = p['max_turn_s'] * min(1, abs(dx)/0.5)
        base = ROT_STOP + direction*cfg['teaching']['base_power']
        steps.append(Step('Указать направо' if dx > 0 else 'Указать налево', cur, max(0.05, seconds), base))
        steps.append(Step('Остановить основание', cur, arm['settle_s']))
    # Y is only a visual cue for demonstration; it is NOT a metric distance.
    fraction = 0.4 + 0.6*(1-max(0, min(1, target['v'])))
    reach = tuple(HOME[i]+(p['reach_pose'][i]-HOME[i])*fraction for i in (0, 1)) + (HOME[2],)
    steps.extend(movement('Потянуться в сторону цели (условно)', cur, reach, arm['slow_speed_deg_s'], p['hold_s']))
    steps.extend(movement('Убрать руку', reach, HOME, arm['slow_speed_deg_s'], arm['settle_s']))
    # Base remains pointing at the demonstrated direction. No blind inverse turn.
    return validate_steps(steps, cfg)


class Player:
    """Advance by bounded dt; never jump over an entire step on a delayed tick."""
    def __init__(self, steps):
        self.steps, self.index, self.elapsed, self.start = steps, 0, 0.0, HOME
        self.pose, self.base = HOME, ROT_STOP

    @property
    def done(self):
        return self.index >= len(self.steps)

    @property
    def name(self):
        return 'Готово' if self.done else self.steps[self.index].name

    def advance(self, dt):
        if self.done:
            self.base = ROT_STOP
            return self.pose, self.base
        step = self.steps[self.index]
        self.elapsed = min(step.seconds, self.elapsed + max(0, min(dt, 0.05)))
        u = self.elapsed / step.seconds
        self.pose = tuple(a+(b-a)*u for a, b in zip(self.start, step.pose))
        self.base = step.base
        if self.elapsed >= step.seconds:
            self.start = step.pose
            self.elapsed = 0.0
            self.index += 1
            # Send stop at the boundary, including the very last rotating step.
            self.base = ROT_STOP
        return self.pose, self.base
