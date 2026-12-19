"""Keyboard teaching of front/rear poses; serial output remains in the main loop."""
import copy
import os
import sys

from motion import HOME, ROT_STOP, limits_from_config, pick_place_steps

HELP = '''
Обучение теста 2 (английская раскладка):
  Q/A — нижний сустав +/-; W/S — средний +/-; O/C — открыть/закрыть.
  J/L — короткие импульсы для выставления основания вперёд.
  Z/X — НЕПРЕРЫВНЫЙ поворот для измерения. Пробел — остановка (не позже 20 с).
  H — суставы в исходную позу 13/13/120 (основание не меняется). Esc или Ctrl+C — выход.

Порядок: выровняйте основание ВПЕРЁД с J/L и нажмите F.
  1 — сохраните позу губок у предмета на полу (нижний/средний).
  2 — сохраните поднятую позу для переноса. Затем поверните основание к контейнеру.
      Для измерения нажмите Z или X ОДИН раз и остановите Пробелом ровно сзади.
  3 — сохраните позу над контейнером и время поворота от переднего положения.
      Снова поднимите руку в позу 2; другой клавишей Z/X поверните вперёд, Пробел.
  4 — когда основание снова смотрит вперёд, сохраните время возврата и весь профиль.
Все точки подтверждайте после остановки. До клавиши 4 файл не изменяется.
'''


class Keyboard:
    def __enter__(self):
        if not sys.stdin.isatty():
            raise RuntimeError('Обучение требует интерактивного терминала (SSH: ssh -t)')
        self.old = None
        if os.name != 'nt':
            import termios
            import tty
            self.old = termios.tcgetattr(sys.stdin.fileno())
            tty.setcbreak(sys.stdin.fileno())
        return self

    def read(self):
        if os.name == 'nt':
            import msvcrt
            return msvcrt.getwch() if msvcrt.kbhit() else None
        import select
        if select.select([sys.stdin], [], [], 0)[0]:
            return sys.stdin.read(1)
        return None

    def __exit__(self, *args):
        if self.old is not None:
            import termios
            termios.tcsetattr(sys.stdin.fileno(), termios.TCSADRAIN, self.old)


class TeachingSession:
    def __init__(self, cfg):
        self.cfg = cfg
        self.limits = limits_from_config(cfg['arm'])
        self.profile = dict(calibrated=False, floor_pose=None, lift_pose=None, drop_pose=None,
                            to_rear=None, to_front=None)
        self.pose = self.target = HOME
        self.base = self.requested_base = ROT_STOP
        self.until = 0.0
        self.spent = {-1: 0.0, 1: 0.0}
        self.rotation_starts = 0
        self.measured_continuous = False
        self.front_marked = self.saved = False

    def tick(self, dt, now):
        dt = max(0, min(dt, 0.05))
        if self.base != ROT_STOP:
            self.spent[1 if self.base > ROT_STOP else -1] += dt
        self.base = self.requested_base if now < self.until else ROT_STOP
        step = self.cfg['arm']['slow_speed_deg_s'] * dt
        self.pose = tuple(a + max(-step, min(step, b-a)) for a, b in zip(self.pose, self.target))
        return self.pose, self.base

    def _stationary(self, now):
        if now < self.until or self.base != ROT_STOP or max(abs(a-b) for a, b in zip(self.pose, self.target)) > 0.1:
            raise ValueError('Дождитесь остановки суставов и основания')

    def _turn_record(self):
        if self.rotation_starts != 1 or not self.measured_continuous:
            raise ValueError('Для измерения нужен один непрерывный поворот Z/X с остановкой Пробелом; импульсы J/L не подходят')
        plus, minus = self.spent[1], self.spent[-1]
        if min(plus, minus) > 0.01:
            raise ValueError('Поворот был в обе стороны. Верните основание вперёд, нажмите F и повторите одним направлением.')
        seconds = max(plus, minus)
        if not 0.05 <= seconds <= 20:
            raise ValueError('Нужно измерить поворот длительностью 0.05…20 секунд')
        direction = 1 if plus > minus else -1
        return dict(command=ROT_STOP + direction*self.cfg['teaching']['base_power'], seconds=round(seconds, 3))

    def handle(self, key, now):
        key = key.lower()
        if key in ('\x1b', '\x03'):
            raise KeyboardInterrupt
        if key == ' ':
            self.until = 0
            self.base = self.requested_base = ROT_STOP
            self.target = self.pose
            return 'Стоп; поза удерживается.'
        if key in ('q', 'a', 'w', 's', 'o', 'c', 'h'):
            self.until = 0
            self.base = ROT_STOP
            p = list(self.target)
            if key in ('q', 'a', 'w', 's'):
                index = 0 if key in ('q', 'a') else 1
                direction = 1 if key in ('q', 'w') else -1
                lo, hi = self.limits[index]
                p[index] = max(lo, min(hi, p[index] + direction*self.cfg['teaching']['joint_step_deg']))
            elif key in ('o', 'c'):
                p[2] = self.cfg['arm']['grip_open' if key == 'o' else 'grip_closed']
            else:
                p = list(HOME)
            self.target = tuple(p)
            return 'Углы по командам: ' + '/'.join(f'{v:.1f}' for v in self.target)
        if key in ('j', 'l', 'z', 'x'):
            if max(abs(a-b) for a, b in zip(self.pose, self.target)) > 0.1:
                raise ValueError('Сначала дождитесь окончания движения суставов')
            if now < self.until and key in ('z', 'x'):
                return None  # Key repeat must not extend or restart a measured turn.
            if now >= self.until:
                self.rotation_starts += 1
            self.measured_continuous = key in ('z', 'x')
            self.requested_base = ROT_STOP + (1 if key in ('l', 'x') else -1)*self.cfg['teaching']['base_power']
            self.until = now + (20.0 if self.measured_continuous else self.cfg['teaching']['pulse_s'])
            return None
        if key not in ('f', '1', '2', '3', '4'):
            return None
        self._stationary(now)
        if key == 'f':
            self.front_marked = True
            self.profile.update(drop_pose=None, to_rear=None, to_front=None)
            self.spent = {-1: 0.0, 1: 0.0}
            self.rotation_starts = 0
            self.measured_continuous = False
            return 'Переднее положение отмечено. Сохраните 1 и 2, затем поверните назад одним направлением.'
        if not self.front_marked:
            raise ValueError('Сначала выставьте основание вперёд и нажмите F')
        if key in ('1', '2'):
            if max(self.spent.values()) > 0.01 or self.profile['to_rear'] is not None:
                raise ValueError('Позы 1/2 сохраняйте в переднем положении; при необходимости вернитесь и нажмите F')
            field = 'floor_pose' if key == '1' else 'lift_pose'
            self.profile[field] = [round(v, 1) for v in self.pose[:2]]
            return f'{field} = {self.profile[field]} (пока в памяти).'
        if key == '3':
            if self.profile['floor_pose'] is None or self.profile['lift_pose'] is None:
                raise ValueError('Сначала сохраните 1 и 2')
            if self.profile['to_rear'] is not None:
                raise ValueError('Положение 3 уже записано. Для повторного обучения начните с F впереди.')
            self.profile['to_rear'] = self._turn_record()
            self.profile['drop_pose'] = [round(v, 1) for v in self.pose[:2]]
            self.spent = {-1: 0.0, 1: 0.0}
            self.rotation_starts = 0
            self.measured_continuous = False
            return f'Контейнер: {self.profile["drop_pose"]}, поворот {self.profile["to_rear"]}. Поднимите руку и вернитесь вперёд.'
        if self.profile['to_rear'] is None:
            raise ValueError('Сначала сохраните положение 3 над контейнером')
        turn = self._turn_record()
        if (turn['command']-ROT_STOP)*(self.profile['to_rear']['command']-ROT_STOP) >= 0:
            raise ValueError('Возврат нужно измерить противоположным направлением')
        self.profile.update(to_front=turn, calibrated=True)
        candidate = copy.deepcopy(self.cfg)
        candidate['test2'] = self.profile
        pick_place_steps(candidate)
        self.saved = True
        return 'Все точки записаны; профиль готов к сохранению.'
