#!/usr/bin/env python3
"""
test_cube_grasp.py — замкнутый контур «увидел → выровнялся → траектория → схватил» без железа и OpenCV.

Что моделируется (всё это — допущения теста, не измерения вашего робота):
  • корпус: команды в % → скорость колёс (коэффициент и мёртвая зона на 10 % / 1 п.п. отличаются от тех, что знает Odom),
    гироскоп со смещением и шумом; Odom — настоящий класс robot_common_ver_13.Odom;
  • камера: видит предмет на расстоянии от слепой зоны (12.5 см, наклон 18° → 13.7 см) до 100 см в конусе ±25°,
    шум дальности 0.4 см + 0.5 %, шум бокового смещения 0.3 см, 10 кадров/с;
  • рука: углы серво идут к цели не быстрее ARM_SPEED, уходят на Uno целыми градусами; ИСТИННАЯ геометрия руки
    отличается от той, что знает планировщик (длины ±0.2 см, нули серв ±0.6°), монтаж камеры/руки — на 0.3–0.5 см;
  • губки: предмет высотой OBJ_H (по умолчанию 4 см — кубик 40 мм; у Егора — 1 см). Захват «взял» только если в момент сжатия губки в допуске от предмета:
    боковой промах ≤ 1.0 см, по вылету ≤ 1.0 см, по высоте ≤ 0.8 см.
Успех = контроллер сказал 'done' И предмет реально взят (ложное 'done' считается провалом).

Запуск:  python3 test/manipulator/test_calc_grasp_ver_13.py [число_прогонов] [seed]
"""
# --- комплекс 13_2: найти корень комплекса (папка с «common») и общие модули ---
import os as _os, sys as _sys
ROOT = _os.path.dirname(_os.path.abspath(__file__))
while not _os.path.isdir(_os.path.join(ROOT, 'common')) and _os.path.dirname(ROOT) != ROOT:
    ROOT = _os.path.dirname(ROOT)            # корень комплекса — папка, где лежит «common»
for _d in ('common', 'gamepad', 'manipulator', 'vision', 'auto', 'calib/manipulator'):
    _p = _os.path.join(ROOT, _d)
    if _p not in _sys.path:
        _sys.path.insert(0, _p)
# --- конец вставки ---

import math
import os
import random
import sys


from robot_common_ver_13 import ARM_SPEED, GRIP_CLOSED, GRIP_OPEN, ROT_STOP, TRAVEL_POSE  # noqa: E402
from frames_ver_13 import Frames, blind_zone_cm  # noqa: E402
from robot_common_ver_13 import Perception, RobotState, TubeObs  # noqa: E402
from robot_common_ver_13 import Odom  # noqa: E402
from arm_kinematics_ver_13 import ArmGeometry  # noqa: E402
from calc_grasp_ver_13 import CalcGraspController as CubeGraspController  # noqa: E402

DT = 0.05
NOMINAL = ArmGeometry(l1=11.5, l2=13.2, shoulder_h=9.0, q1_zero=100, q1_sign=-1, q2_zero=80, q2_sign=1, calibrated=True)
TRUE_ARM = ArmGeometry(l1=11.7, l2=13.0, shoulder_h=9.2, q1_zero=100.6, q1_sign=-1, q2_zero=79.4, q2_sign=1, calibrated=True)
FRAMES = Frames(cam_x_m=0.0, cam_z_m=0.12, cam_height_cm=12.5, cam_pitch_deg=18.0, arm_right_of_cam_cm=5.0, arm_ahead_of_cam_cm=3.0, calibrated=True)
TRUE_FRAMES = Frames(cam_x_m=0.0, cam_z_m=0.12, cam_height_cm=12.5, cam_pitch_deg=18.0, arm_right_of_cam_cm=5.3, arm_ahead_of_cam_cm=3.5, calibrated=True)
BLIND = blind_zone_cm(12.5, 18.0)
TOL_Y, TOL_R, TOL_Z = 1.0, 1.0, 0.8          # допуски «губки обхватили предмет», см
OBJ_H = 4.0                                   # 13_2: высота предмета, см (кубик 40 мм из требований; у Егора был 1 см)


class Sim:
    def __init__(self, seed, ideal=False):
        self.rnd = random.Random(seed)
        self.true_arm, self.true_frames = (NOMINAL, FRAMES) if ideal else (TRUE_ARM, TRUE_FRAMES)
        self.t = 0.0
        # истинное положение робота в мире (мир — произвольный, Odom стартует в своём нуле)
        self.x, self.z, self.th = self.rnd.uniform(-1, 1), self.rnd.uniform(-1, 1), self.rnd.uniform(-math.pi, math.pi)
        for _ in range(100):                          # контроллер включается, когда цель УЖЕ видна: берём только такие сцены
            dist, bear = self.rnd.uniform(0.45, 0.90), math.radians(self.rnd.uniform(-20, 20))
            c, s = math.cos(self.th), math.sin(self.th)
            xr, zr = dist * math.sin(bear), dist * math.cos(bear)         # куб в системе робота
            self.cube = [self.x + xr * c + zr * s, self.z - xr * s + zr * c]   # (мир)
            self.cube_taken = False
            if self.perception().tubes:
                break
        self.arm = [float(TRAVEL_POSE[0]), float(TRAVEL_POSE[1]), 100.0]  # нижний, средний, захват (отправленные)
        self.grip_prev = self.arm[2]
        self.grasp_events = []                                           # (боковой, по вылету, по высоте) см
        self.k_true, self.dead_true, self.omega_scale = 0.0066, 17.0, 0.9
        self.gyro_bias = 0.4
        self.odom = Odom(k_m_s_per_pct=0.006, dead_pct=18.0, gyro_sign=-1.0)
        self.last_cmd = (0.0, 0.0)
        self.rate_deg = 0.0

    def clock(self):
        return self.t

    # ---------- физика ----------
    def _side(self, pct):
        a = abs(pct)
        return 0.0 if a <= self.dead_true else math.copysign(self.k_true * (a - self.dead_true), pct)

    def move(self, vl, vr):
        vL, vR = self._side(vl), self._side(vr)
        v = (vL + vR) / 2
        w = (vL - vR) / 0.20 * self.omega_scale                        # рад/с, + вправо
        self.th += w * DT
        self.x += v * DT * math.sin(self.th)
        self.z += v * DT * math.cos(self.th)
        self.rate_deg = math.degrees(w)

    def to_robot(self, wx, wz):
        dx, dz = wx - self.x, wz - self.z
        c, s = math.cos(self.th), math.sin(self.th)
        return dx * c - dz * s, dx * s + dz * c

    def move_arm(self, target):
        if target is None:
            return
        step = ARM_SPEED * DT
        for j in range(3):
            self.arm[j] += max(-step, min(step, target[j] - self.arm[j]))
            self.arm[j] = float(round(self.arm[j]))                    # на Uno уходят целые градусы
        mid = (GRIP_OPEN + GRIP_CLOSED) / 2
        if self.grip_prev > mid >= self.arm[2] and not self.cube_taken:
            self._grasp_check()
        self.grip_prev = self.arm[2]

    def _grasp_check(self):
        (_, _), (r_t, z_t), _ = self.true_arm.fk(self.arm[0], self.arm[1])
        xr, zr = self.to_robot(*self.cube)
        r_c, y_c = self.true_frames.robot_to_arm(xr, zr)
        ev = (y_c, r_t - r_c, z_t - OBJ_H / 2.0)
        self.grasp_events.append(ev)
        if abs(ev[0]) <= TOL_Y and abs(ev[1]) <= TOL_R and abs(ev[2]) <= TOL_Z:
            self.cube_taken = True

    # ---------- датчики ----------
    def state(self):
        gz = -self.rate_deg + self.gyro_bias + self.rnd.gauss(0, 0.25)  # Odom: rate = sign·(gz − bias), sign = −1
        return RobotState(dist_cm=999, gz_dps=gz, status=0, arm=[ROT_STOP, self.arm[0], self.arm[1], self.arm[2]], arm_arrived=True, t=self.t)

    def perception(self):
        tubes = []
        if not self.cube_taken:
            xr, zr = self.to_robot(*self.cube)
            d_cm, x_cm = (zr - self.true_frames.cam_z_m) * 100, (xr - self.true_frames.cam_x_m) * 100
            if BLIND <= d_cm <= 100 and abs(math.degrees(math.atan2(x_cm, d_cm))) <= 25:
                d_n = d_cm + self.rnd.gauss(0, 0.4 + 0.005 * d_cm)
                x_n = x_cm + self.rnd.gauss(0, 0.3)
                x, z = FRAMES.cam_ground_to_robot(d_n, x_n)
                tubes.append(TubeObs('куб', x, z, 0.0, conf=0.9, t=self.t, source='near'))
        return Perception(self.t, tubes, near_ok=True)


def run(seed, verbose=False, limit_s=150.0, ideal=False):
    sim = Sim(seed, ideal)
    ctrl = CubeGraspController(FRAMES, NOMINAL, cfg={'object_height_cm': OBJ_H}, clock=sim.clock)
    started, last_perc_t, perc = False, -1.0, Perception(0.0)
    log = []
    while sim.t < limit_s:
        st = sim.state()
        sim.odom.update(*sim.last_cmd, st, DT)
        if sim.t - last_perc_t >= 0.1 - 1e-9:                         # 10 кадров/с
            perc, last_perc_t = sim.perception(), sim.t
        if not started:
            if perc.target is not None:                               # как AutoMode: увидел цель → reset(цель)
                ctrl.reset(perc.target)
                started = True
            else:
                sim.t += DT
                continue
        cmd = ctrl.step(perc, st, sim.odom, DT)
        if verbose and (not log or log[-1] != (cmd.state, cmd.message)):
            log.append((cmd.state, cmd.message))
            print(f'  {sim.t:6.1f} с  {cmd.state:9s} {cmd.message}')
        sim.move(cmd.vl, cmd.vr)
        sim.move_arm(cmd.arm)
        sim.last_cmd = (cmd.vl, cmd.vr)
        sim.t += DT
        if cmd.status != 'run':
            break
    return {'seed': seed, 'status': ctrl.status if started else 'не увидел', 't': sim.t, 'taken': sim.cube_taken,
            'tries': ctrl.tries + 1, 'events': sim.grasp_events, 'msg': ctrl.msg,
            'ok': ctrl.status == 'done' and sim.cube_taken}


def summarize(res, title):
    ok = [r for r in res if r['ok']]
    n = len(res)
    print(f'{title}: успешно {len(ok)}/{n} ({100 * len(ok) / n:.0f} %)')
    first = [r['events'][0] for r in res if r['events']]
    if first:
        ey, er, ez = (sorted(abs(e[i]) for e in first) for i in range(3))
        med = lambda a: a[len(a) // 2]
        print(f'    ошибка в момент 1-го сжатия, см (медиана / макс): боковая {med(ey):.2f} / {ey[-1]:.2f}, '
              f'по вылету {med(er):.2f} / {er[-1]:.2f}, по высоте {med(ez):.2f} / {ez[-1]:.2f}')
    if ok:
        print(f'    успешные: {sum(r["t"] for r in ok) / len(ok):.0f} с в среднем, попыток {sum(r["tries"] for r in ok) / len(ok):.2f}')
    bad = {}
    for r in res:
        if not r['ok']:
            bad[r['status']] = bad.get(r['status'], 0) + 1
    if bad:
        print('    провалы по статусу: ' + ', '.join(f'{k}: {v}' for k, v in bad.items()))
    return len(ok) / n


def main():
    global OBJ_H
    n = int(sys.argv[1]) if len(sys.argv) > 1 else 30
    seed0 = int(sys.argv[2]) if len(sys.argv) > 2 else 100
    OBJ_H = float(sys.argv[3]) if len(sys.argv) > 3 else OBJ_H
    print(f'Предмет высотой {OBJ_H:g} см (точка захвата на {OBJ_H / 2:g} см). Один прогон подробно (seed {seed0}):')
    run(seed0, verbose=True)
    print(f'\n{n} прогонов, предмет в 45–90 см, ±20°, курс случайный, камера слепа ближе {BLIND:.1f} см:')
    rate_ideal = summarize([run(seed0 + i, ideal=True) for i in range(n)], 'калибровка идеальная (вклад контроллера, шума и целых градусов)')
    rate_real = summarize([run(seed0 + i) for i in range(n)], 'калибровка неточная (длины ±0.2 см, нули ±0.6°, монтаж 0.3–0.5 см)')
    good = rate_real >= 0.85 and rate_ideal >= 0.9
    print('ВСЕ ПРОВЕРКИ ПРОЙДЕНЫ' if good else 'ПРОВАЛЕНО: нужно ≥ 90 % при идеальной калибровке и ≥ 85 % при неточной')
    return 0 if good else 1


if __name__ == '__main__':
    sys.exit(main())
