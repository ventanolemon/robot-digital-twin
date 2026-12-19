"""
arm_planner_ver_13.py — обратная кинематика руки и траектория захвата.

Комплекс 13_2: перенесено из версии Егора (planning/manipulation/arm_planner.py). Доработки:
  • тип Trajectory и проигрыватель TrajectoryPlayer теперь здесь же (у Егора — core/types.py и control/arm_control.py);
  • пределы суставов — LIMITS из common/robot_common_ver_13.py (строка 138, их меняет пользователь);
  • раскрытие и сжатие захвата можно передать снаружи (calc_grasp берёт их из calib/data/grasp_calib.json).

  Planner.solve(r, z)           точка захвата в плоскости руки → (нижний°, средний°) в пределах серв и над полом
  Planner.reach_limits(z)       какой диапазон r рука достаёт на высоте z (полоса достижимости)
  Planner.plan_pick(r, z_obj)   траектория: подход вдоль оси губок → прямой отрезок к объекту → сжать → вернуться
                                по тому же отрезку → поза переезда (Trajectory)

Геометрия руки — arm_kinematics_ver_13.ArmGeometry, преобразование «камера → рука» — frames_ver_13.Frames,
вызывает всё это calc_grasp_ver_13.py. Проверка: test/manipulator/test_arm_planner_ver_13.py.
"""
import math
from dataclasses import dataclass, field

from arm_feedback_ver_13 import TOLERANCE
from robot_common_ver_13 import GRIP_CLOSED, GRIP_OPEN, LIMITS, TRAVEL_POSE
from arm_kinematics_ver_13 import GeometryNotCalibrated  # noqa: F401  (тестам удобно брать отсюда)


@dataclass
class Trajectory:
    """Траектория руки во времени: ключи (t, нижний°, средний°, захват°), t по возрастанию, линейно между ключами."""
    keys: list = field(default_factory=list)
    notes: list = field(default_factory=list)

    @property
    def duration(self):
        return self.keys[-1][0] if self.keys else 0.0

    def at(self, t):
        """(нижний, средний, захват) в момент t — прямо в Command.arm."""
        k = self.keys
        if t <= k[0][0]:
            return tuple(k[0][1:])
        if t >= k[-1][0]:
            return tuple(k[-1][1:])
        lo, hi = 0, len(k) - 1
        while hi - lo > 1:
            m = (lo + hi) // 2
            lo, hi = (m, hi) if k[m][0] <= t else (lo, m)
        (t0, *a), (t1, *b) = k[lo], k[hi]
        sc = (t - t0) / (t1 - t0) if t1 > t0 else 1.0
        return tuple(x + (y - x) * sc for x, y in zip(a, b))

    def done(self, t):
        return t >= self.duration


class TrajectoryPlayer:
    """Ведёт время траектории и каждый тик отдаёт цель (нижний, средний, захват) для Command.arm.
    Главная программа сама плавно ведёт суставы к цели не быстрее ARM_SPEED; проигрыватель добавляет то, чего там
    нет: если фактические углы отстают от траектории больше lag_limit°, время траектории СТОИТ (рука не «убегает»
    вперёд при просадке питания или упоре), а если стоит дольше stall_s — сигнал stalled."""

    def __init__(self, lag_limit_deg=6.0, stall_s=3.0):
        self.lag_limit, self.stall_s = lag_limit_deg, stall_s
        self.traj = None
        self.t = 0.0
        self.waited = 0.0

    def start(self, traj):
        self.traj, self.t, self.waited = traj, 0.0, 0.0

    def abort(self):
        self.traj = None

    @property
    def active(self):
        return self.traj is not None and not self.done

    @property
    def done(self):
        return self.traj is not None and self.t >= self.traj.duration

    @property
    def stalled(self):
        return self.waited > self.stall_s

    @property
    def progress(self):
        return 0.0 if not self.traj or self.traj.duration <= 0 else min(1.0, self.t / self.traj.duration)

    def step(self, dt, actual=None):
        """Продвинуть время на dt и вернуть цель. actual — (нижний, средний) сейчас; без него время идёт всегда."""
        if self.traj is None:
            return None
        target = self.traj.at(self.t)
        tolerance = TOLERANCE if self.done else self.lag_limit
        if actual is not None and max(abs(goal - deg) for goal, deg in zip(target, actual)) > tolerance:
            self.waited += dt
            return target
        self.waited = 0.0
        self.t += dt
        return self.traj.at(self.t)

Q1_LIM, Q2_LIM = LIMITS[1], LIMITS[2]


class Planner:
    def __init__(self, geom, v_move=25.0, v_final=12.0, step_cm=0.5, elbow_min_z=1.0, tip_min_z=-0.3):
        self.g = geom
        self.v_move, self.v_final = v_move, v_final       # °/с: переезды / финальный отрезок
        self.step = step_cm
        self.elbow_min_z, self.tip_min_z = elbow_min_z, tip_min_z

    # ---------- обратная кинематика ----------
    def solve(self, r, z, prefer=None):
        """Точка захвата (r, z) → список решений [{'q1','q2','phi','elbow'}] в пределах серв и над полом.
        prefer=(q1, q2) — отсортировать по близости к этой позе (непрерывность траектории)."""
        g = self.g
        dx, dz = r, z - g.shoulder_h
        d2 = dx * dx + dz * dz
        c2 = (d2 - g.l1 ** 2 - g.l2 ** 2) / (2 * g.l1 * g.l2)
        if abs(c2) > 1.0:
            return []
        out = []
        for sgn in (1, -1):
            t2 = sgn * math.acos(c2)
            t1 = math.atan2(dz, dx) - math.atan2(g.l2 * math.sin(t2), g.l1 + g.l2 * math.cos(t2))
            q1 = g.q1_zero + g.q1_sign * math.degrees(t1)
            q2 = g.q2_zero + g.q2_sign * math.degrees(t2)
            if not (Q1_LIM[0] <= q1 <= Q1_LIM[1] and Q2_LIM[0] <= q2 <= Q2_LIM[1]):
                continue
            (ex, ez), (tx, tz), phi = g.fk(q1, q2)
            if ez < self.elbow_min_z or tz < self.tip_min_z:
                continue
            out.append({'q1': q1, 'q2': q2, 'phi': phi, 'elbow': (ex, ez)})
        if prefer is not None:
            out.sort(key=lambda s: abs(s['q1'] - prefer[0]) + abs(s['q2'] - prefer[1]))
        return out

    def reach_limits(self, z, r_max=60.0):
        """Диапазон r, который рука достаёт на высоте z (для отладки и решения «подъехать ближе»)."""
        rs = [r / 4 for r in range(-40, int(r_max * 4)) if self.solve(r / 4, z)]
        return (min(rs), max(rs)) if rs else None

    # ---------- траектория ----------
    def plan_pick(self, r, z_grasp, hover_cm=6.0, grip_open=None, grip_close=None, hold_s=0.7,
                  carry_pose=None, start_pose=None, force=False, elbow='any'):
        """r — вперёд от оси плеча до объекта (см), z_grasp — высота точки захвата над полом (обычно половина
        высоты предмета: кубик 4 см → 2 см). Подход к объекту идёт вдоль оси губок: точка «над объектом» берётся НАЗАД по оси
        губок от точки захвата, поэтому губки не бьют по объекту сверху или сбоку."""
        g = self.g
        if not (g.calibrated or force):
            raise GeometryNotCalibrated('Геометрия руки не замерена (calib/data/arm_geometry.json, calibrated=false): '
                                        'рука ушла бы в произвольные углы. Сначала calibrate_arm_ver_13.py arm.')
        go = GRIP_OPEN if grip_open is None else grip_open
        gc = GRIP_CLOSED if grip_close is None else grip_close
        carry = tuple(TRAVEL_POSE if carry_pose is None else carry_pose)
        start = tuple(start_pose) if start_pose else carry
        notes = []

        sols = self.solve(r, z_grasp)
        if elbow == 'up':
            sols = [s for s in sols if s['elbow'][1] >= max(x['elbow'][1] for x in sols)] if sols else sols
        elif elbow == 'down':
            sols = [s for s in sols if s['elbow'][1] <= min(x['elbow'][1] for x in sols)] if sols else sols
        if not sols:
            lim = self.reach_limits(z_grasp)
            raise ValueError(f'Точка r={r:.1f} см, z={z_grasp:.1f} см вне досягаемости руки'
                             + (f' (на этой высоте достаёт r от {lim[0]:.1f} до {lim[1]:.1f} см)' if lim else ''))
        # Кандидаты подхода по убыванию «правильности»: вдоль оси губок (полный, потом короткий), затем сверху.
        best = None
        for s in sols:
            ph = math.radians(s['phi'])
            for kind, h in (('ось', hover_cm), ('ось', hover_cm * 0.5), ('сверху', hover_cm * 0.7), ('сверху', hover_cm * 0.4)):
                pre = self._pre_point(r, z_grasp, ph, h) if kind == 'ось' else (r, z_grasp + h)
                ps = self.solve(*pre, prefer=(s['q1'], s['q2']))
                if not ps:
                    continue
                try:
                    line = self._line(pre, (r, z_grasp), s)
                except ValueError:
                    continue
                rank = (0 if (kind, h) == ('ось', hover_cm) else 1 if kind == 'ось' else 2,
                        abs(ps[0]['q1'] - s['q1']) + abs(ps[0]['q2'] - s['q2']))
                if best is None or rank < best[0]:
                    best = (rank, s, ps[0], pre, line, kind, h)
                break                      # для этого решения лучший из доступных способов найден
        if best is None:
            raise ValueError('Точка захвата достижима, а подход к ней (вдоль губок и сверху) — нет: пределы серв или пол. '
                             'Подъехать ближе/дальше корпусом.')
        _, grasp, pre_sol, pre, line, kind, h = best
        notes.append(f"захват: нижний {grasp['q1']:.1f}°, средний {grasp['q2']:.1f}°, губки {grasp['phi']:+.0f}° к горизонтали; "
                     f"подход {'вдоль губок' if kind == 'ось' else 'СВЕРХУ (вдоль губок не вышло)'} {h:.1f} см, "
                     f"точка подхода r={pre[0]:.1f} z={pre[1]:.1f}")
        if grasp['phi'] < -80:
            notes.append('ВНИМАНИЕ: губки почти вертикально вниз — кубик на полу берётся «сверху», проверьте раскрытие.')

        keys = [(0.0, *start, go)]
        t = 0.0

        def add_joint_move(q1, q2, grip, v):
            nonlocal t
            p = keys[-1]
            dt = max(abs(q1 - p[1]) / v, abs(q2 - p[2]) / v, 0.25 if abs(grip - p[3]) > 0.5 else 0.0, 0.05)
            t += dt
            keys.append((t, q1, q2, grip))

        add_joint_move(*start, go, self.v_move)                                   # открыть губки на месте
        add_joint_move(pre_sol['q1'], pre_sol['q2'], go, self.v_move)             # в точку подхода
        for q1, q2 in line:                                                       # прямой отрезок к объекту
            add_joint_move(q1, q2, go, self.v_final)
        add_joint_move(grasp['q1'], grasp['q2'], gc, self.v_final)                # сжать (на месте)
        t += hold_s
        keys.append((t, grasp['q1'], grasp['q2'], gc))                            # подержать
        for q1, q2 in reversed(line[:-1]):                                        # назад по тому же отрезку
            add_joint_move(q1, q2, gc, self.v_final)
        add_joint_move(pre_sol['q1'], pre_sol['q2'], gc, self.v_move)
        add_joint_move(carry[0], carry[1], gc, self.v_move)                       # в позу переезда
        return Trajectory(keys, notes)

    def _pre_point(self, r, z, phi_rad, hover):
        return r - hover * math.cos(phi_rad), z - hover * math.sin(phi_rad)

    def _line(self, a, b, grasp):
        """Отрезок a→b в плоскости руки, IK по ветви, ближайшей к предыдущей точке. → [(q1, q2), …] (a, …, b)."""
        n = max(2, int(math.hypot(b[0] - a[0], b[1] - a[1]) / self.step))
        out, prev = [], None
        for i in range(1, n + 1):
            s = i / n
            p = (a[0] + (b[0] - a[0]) * s, a[1] + (b[1] - a[1]) * s)
            sol = self.solve(*p, prefer=prev or (grasp['q1'], grasp['q2']))
            if not sol:
                raise ValueError(f'Прямой подход вдоль губок выходит за пределы руки в точке r={p[0]:.1f} z={p[1]:.1f}.')
            prev = (sol[0]['q1'], sol[0]['q2'])
            out.append(prev)
        out[-1] = (grasp['q1'], grasp['q2'])
        return out
