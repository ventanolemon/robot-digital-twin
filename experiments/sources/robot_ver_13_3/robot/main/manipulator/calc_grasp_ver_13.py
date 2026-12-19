#!/usr/bin/env python3
"""
calc_grasp_ver_13.py — захват предмета ПО РАСЧЁТУ: положение по камере → положение относительно руки →
обратная кинематика → траектория → серво. Обучать позу клавишей G не нужно.

Комплекс 13_2: перенесено из версии Егора (planning/manipulation/cube_grasp.py: CubeGraspController). Доработки:
  • высота предмета (а значит, высота точки захвата) берётся из того же detector_config.yaml (секция object),
    по которому зрение ищет предмет: поменяли предмет в конфиге — захват подстроился сам;
  • раскрытие/сжатие губок и поза «Размещение» (клавиша U) — общие с захватом по обучению
    (calib/data/grasp_calib.json), поэтому этап РАЗМЕЩЕНИЕ авто-режима работает с обоими захватами;
  • клавиша U работает и здесь, клавиша G честно отвечает, что обучение не нужно;
  • поворот корпуса по гироскопу (HeadingController) перенесён сюда же.

Интерфейс тот же, что у grasp_ver_13.GraspController (договор robot_common_ver_13.py), авто-режим берёт любой:
  CalcGraspController.reset(target)
  CalcGraspController.step(perc, st, odom, dt)   → Command (ЦЕЛЬ / ПОДЪЕЗД / ЗАХВАТ / ПРОВЕРКА; run/done/lost/fail)

    ЦЕЛЬ      стоим, медиана 3 свежих наблюдений → цель в «мировых» координатах одометрии.
    ПОДЪЕЗД   «постоял → посмотрел → довернул / проехал»: убрать боковой промах ПОВОРОТОМ КОРПУСА (основание руки
              угол не держит) и встать так, чтобы предмет оказался в полосе, которую рука достаёт на уровне пола.
              Ближе слепой зоны камеры цель ведётся по одометрии.
    ЗАХВАТ    plan_pick(r, высота) → траектория: подход вдоль губок, прямой отрезок к предмету, сжать, подъём.
    ПРОВЕРКА  отъехать назад, чтобы место захвата вышло из слепой зоны, посмотреть: предмет остался → ещё попытка
              (прицел «качается» 0, +0.6, −0.6 см), пропал → 'done'; после max_tries неудач → 'fail'.

Для КОМПАКТНЫХ предметов (кубик, pop-it, шарик). Трубочки — по-прежнему grasp_ver_13 (обучение G): там ось трубки
выставляется поперёк губок поворотом корпуса, а здесь поворот корпуса уже занят боковым промахом.

Нужно: calib/data/arm_geometry.json (calibrated=true) и calib/data/frames.json — оба пишет
calib/manipulator/calibrate_arm_ver_13.py. Настройки (необязательно) — calib/data/calc_grasp.json.
Система координат: «робот» (м) и «рука» (см) — common/frames_ver_13.py.
"""
import json
import math
import os
import time

from robot_common_ver_13 import CALIB_DATA, GRIP_CLOSED, GRIP_OPEN, TRAVEL_POSE, Command, wrap
from frames_ver_13 import Frames, detector_cfg_path
from arm_kinematics_ver_13 import ArmGeometry, GeometryNotCalibrated
from arm_planner_ver_13 import Planner, TrajectoryPlayer


class HeadingController:
    """Поворот корпуса по гироскопу к курсу target_th (рад, система Odom: + вправо).
    Большие углы — непрерывно, малые (< 12°) — импульсами «повернул → постоял → проверил» с самоподстройкой
    длительности импульса (у Егора вынесено из grasp GraspController._turn_cmd, который работал на роботе).
    Проценты — «старые» (nav/grasp писались под ШИМ; главная программа пересчитывает их в скорость, legacy_pct)."""

    def __init__(self, turn_fast=45, turn_slow=34, tol_deg=2.0, clock=time.monotonic, fine_extra_pct=None,
                 min_pulse_s=0.05):
        self.turn_fast, self.turn_slow, self.tol = turn_fast, turn_slow, tol_deg
        self.fine_extra, self.min_pulse = fine_extra_pct, min_pulse_s
        self.clock = clock
        self.reset()

    def reset(self):
        self.pulse_until, self.pulse_err, self.pulse_scale, self.turn_rate = 0.0, 0.0, 1.0, 60.0
        self.pulse_cmd = (0, 0)

    def command(self, odom, target_th):
        """→ (vl, vr) в процентах или None — курс в допуске (стоять)."""
        err = math.degrees(wrap(target_th - odom.th))
        now = self.clock()
        if self.pulse_until and now < self.pulse_until:
            return self.pulse_cmd
        if self.pulse_until and now < self.pulse_until + 0.3:
            return 0, 0
        if self.pulse_until:
            if (err > 0) != (self.pulse_err > 0) and abs(err) > self.tol:
                self.pulse_scale = max(0.4, self.pulse_scale * 0.7)
            elif abs(self.pulse_err) - abs(err) < 0.3 * abs(self.pulse_err):
                self.pulse_scale = min(6.0, self.pulse_scale * 1.6)
            self.pulse_until = 0.0
        if abs(err) < self.tol:
            return None
        sgn = 1 if err > 0 else -1
        if abs(err) >= 12:
            s = self.turn_slow if abs(err) < 30 else self.turn_fast
            if abs(odom.rate) > 10:
                self.turn_rate = 0.9 * self.turn_rate + 0.1 * abs(odom.rate) * self.turn_slow / s
            return s * sgn, -s * sgn
        pct, rate = self.turn_slow, max(self.turn_rate, 10)
        if self.fine_extra is not None:
            pct = min(self.turn_slow, odom.dead + self.fine_extra)
            rate *= max(0.05, (pct - odom.dead) / max(1.0, self.turn_slow - odom.dead))
        dur = max(self.min_pulse, min(0.6, abs(err) / rate * self.pulse_scale))
        self.pulse_cmd = (pct * sgn, -pct * sgn)
        self.pulse_until, self.pulse_err = now + dur, err
        return self.pulse_cmd


def object_height_cm(calib_dir):
    """Высота предмета из detector_config.yaml (object.height_cm) или None."""
    try:
        import yaml
        with open(detector_cfg_path(calib_dir), encoding='utf-8') as f:
            return float((yaml.safe_load(f) or {})['object']['height_cm'])
    except Exception:
        return None


class PlaceCalib:
    """То, что этап РАЗМЕЩЕНИЕ (auto_mode_ver_13) берёт у захвата: губки и позы.
    grip_open / grip_closed / place_pose — из calib/data/grasp_calib.json (общие с захватом по обучению);
    pose и spot — поза «у пола» и точка перед рукой, посчитанные обратной кинематикой (в файл не пишутся)."""

    def __init__(self, path):
        self.path = path
        self.grip_open, self.grip_closed, self.place_pose = GRIP_OPEN, GRIP_CLOSED, None
        self.pose = self.spot = None
        self._raw = {}
        if path and os.path.exists(path):
            try:
                with open(path, encoding='utf-8') as f:
                    self._raw = json.load(f) or {}
                self.grip_open = self._raw.get('grip_open', GRIP_OPEN)
                self.grip_closed = self._raw.get('grip_closed', GRIP_CLOSED)
                pp = self._raw.get('place_pose')
                self.place_pose = tuple(pp) if pp else None
            except (OSError, ValueError, TypeError):
                self._raw = {}

    def save_place_pose(self, pose):
        """Записать только place_pose, остальное в grasp_calib.json не трогать (там обучение G для трубочек)."""
        self.place_pose = tuple(pose)
        d = dict(self._raw)
        d.setdefault('spot', None)
        d.setdefault('pose', None)
        d.setdefault('grip_open', self.grip_open)
        d.setdefault('grip_closed', self.grip_closed)
        d['place_pose'] = list(pose)
        self._raw = d
        if self.path:
            os.makedirs(os.path.dirname(self.path) or '.', exist_ok=True)
            with open(self.path, 'w', encoding='utf-8') as f:
                json.dump(d, f, ensure_ascii=False, indent=2)


DEFAULT_CFG = {
    'object_height_cm': None,     # высота предмета; None — из detector_config.yaml (object.height_cm), иначе 4 см
    'grasp_height_cm': None,      # или задать высоту точки захвата явно
    'hover_cm': 6.0,              # подход вдоль губок: на сколько не доходя до предмета начинается прямой отрезок
    'tol_y_cm': 0.5,              # допустимый боковой промах (рука не поворачивается!)
    'bias_y_cm': 0.0,             # поправка по боку: цель на самом деле на столько ПРАВЕЕ, чем видит камера (прибавляется)
    'bias_r_cm': 0.0,             # то же по вылету: на столько ДАЛЬШЕ (замеряется по промахам)
    'dither_cm': 0.6,             # повторные попытки: прицел качается 0, +d, −d, +2d … — перекрыть неизвестную ошибку
    'turn_tol_deg': 0.5,          # допуск доворота корпуса (меньше нужной точности!)
    'turn_fine_extra_pct': 5,     # малые углы: скорость «мёртвая зона колёс + столько %»
    'band_margin': 0.2,           # от краёв полосы достижимости отступаем на эту долю её ширины
    'settle_s': 0.45,             # постоять перед замером
    'n_obs': 3,                   # сколько свежих наблюдений усреднять (медиана)
    'obs_max_age_s': 0.6,         # наблюдение старше — не считается свежим
    'gate_cm': 8.0,               # наблюдение дальше этого от запомненной цели — другой предмет
    'drive_pct': 34, 'fine_pct': 28,   # скорость проезда, «старые» % (главная программа пересчитывает в м/с)
    'max_burst_cm': 6.0,          # шаг доводки вблизи
    'far_burst_cm': 25.0,         # шаг, когда до полосы больше 30 см
    'max_tries': 3,               # попыток захвата одного предмета
    'max_align_s': 90.0,          # на весь ПОДЪЕЗД
    'lost_s': 4.0,                # ЦЕЛЬ: столько секунд нет наблюдений → 'lost'
    'verify_back_cm': 12.0,       # ПРОВЕРКА: отъехать назад минимум на столько (0 — не отъезжать)
    'verify_back_max_cm': 30.0,   # … а чтобы место захвата вышло из слепой зоны камеры — до стольки
    'vis_margin_cm': 3.0,         # запас от слепой зоны, когда решаем «предмет должен быть виден»
    'vis_half_deg': 25.0,         # полуугол конуса камеры (с запасом 3° от краёв)
    'miss_looks_max': 2,          # столько осмотров подряд «должен быть виден, а не виден» → предмет пропал
    'check_radius_cm': 4.0,       # предмет ближе этого к месту захвата после подъёма — не взят
    'pushed_radius_cm': 25.0,     # … или сдвинут губками и лежит рядом
}


class CalcGraspController:
    kind = 'calc'

    def __init__(self, frames: Frames, geom: ArmGeometry, cfg=None, navigator=None, clock=time.monotonic,
                 place_calib=None):
        self.frames, self.geom = frames, geom
        self.cfg = dict(DEFAULT_CFG)
        self.cfg.update(cfg or {})
        self.nav, self.clock = navigator, clock
        self.calib = place_calib or PlaceCalib(None)
        self.planner = Planner(geom)
        self.floor_visible = None
        self.heading = HeadingController(tol_deg=self.cfg['turn_tol_deg'], clock=clock,
                                         fine_extra_pct=self.cfg['turn_fine_extra_pct'])
        self.player = TrajectoryPlayer()
        h = self.cfg['object_height_cm'] if self.cfg['object_height_cm'] is not None else 4.0
        self.z_grasp = self.cfg['grasp_height_cm'] if self.cfg['grasp_height_cm'] is not None else h / 2.0
        self.band = None
        self.reset(None)

    @classmethod
    def from_calib(cls, calib_dir=CALIB_DATA, navigator=None, **kw):
        """Загрузить монтаж, геометрию руки и настройки из calib/data. Без замеренной руки — GeometryNotCalibrated."""
        geom = ArmGeometry.load(os.path.join(calib_dir, 'arm_geometry.json'))
        if not geom.calibrated:
            raise GeometryNotCalibrated('нет calib/data/arm_geometry.json с calibrated=true — '
                                        'сначала calib/manipulator/calibrate_arm_ver_13.py arm')
        cfg = {}
        p = os.path.join(calib_dir, 'calc_grasp.json')
        if os.path.exists(p):
            with open(p, encoding='utf-8') as f:
                cfg = json.load(f)
        if cfg.get('object_height_cm') is None:
            h = object_height_cm(calib_dir)
            if h is not None:
                cfg['object_height_cm'] = h
        place = PlaceCalib(os.path.join(calib_dir, 'grasp_calib.json'))
        return cls(Frames.load(calib_dir), geom, cfg, navigator, place_calib=place, **kw)

    # ------------------------------------------------------------ интерфейс GraspController
    def teach(self, perc, arm_now):
        return ('Захват по расчёту: обучать точку клавишей G не нужно. Геометрия руки и монтаж — '
                'calib/manipulator/calibrate_arm_ver_13.py (arm, frames).')

    def teach_place(self, arm_now):
        """Клавиша U: запомнить позу руки «Размещение» (над резервуаром / местом укладки)."""
        arm = list(arm_now)
        if len(arm) == 4:
            arm = arm[1:]
        self.calib.save_place_pose((round(arm[0]), round(arm[1])))
        return (f'Запомнил позу «Размещение»: нижний {arm[0]:.0f}°, средний {arm[1]:.0f}°. '
                f'В авто-режиме после захвата рука будет класть цель так.')

    def reset(self, target):
        self.target = target
        self.wt = None                       # цель в «мировых» координатах одометрии: (x, z, 0)
        self.tries = 0
        self.miss_looks = 0
        self.obs_buf = []
        self.status, self.msg = 'run', ''
        self.heading.reset()
        self.player.abort()
        self.grasp_info = None
        self._go('ЦЕЛЬ', 'Цель: ' + (f'{target.color}, {target.dist * 100:.0f} см.' if target is not None else '—'))
        self.arm_out = None

    def step(self, perc, st, odom, dt):
        if self.status != 'run':
            return self._cmd()
        now = self.clock()
        if self.band is None and not self._init_band():
            return self._cmd()
        if self.state == 'ЦЕЛЬ':
            return self._st_target(perc, odom, now)
        if self.state == 'ПОДЪЕЗД':
            return self._st_approach(perc, st, odom, now)
        if self.state == 'ЗАХВАТ':
            return self._st_grasp(st, dt)
        return self._st_check(perc, st, odom, now)

    # ------------------------------------------------------------ служебное
    def _go(self, state, msg=None, phase=''):
        self.state, self.phase = state, phase
        self.t_state = self.t_phase = self.clock()
        self.obs_buf = []
        self.drive = None
        if msg:
            self.msg = msg

    def _phase(self, phase):
        self.phase, self.t_phase = phase, self.clock()
        self.obs_buf = []

    def _end(self, status, msg):
        self.status, self.msg = status, msg
        self.player.abort()
        if self.nav is not None and hasattr(self.nav, 'resume'):
            try:
                self.nav.resume(success=(status == 'done'))
            except Exception:
                pass
        return self._cmd()

    def _cmd(self, vl=0.0, vr=0.0, arm=None):
        return Command(vl, vr, arm, 0.0, self.state, self.msg, self.status)

    def _init_band(self):
        """Полоса r, которую рука достаёт на высоте точки захвата, чуть сжатая с краёв."""
        lim = self.planner.reach_limits(self.z_grasp)
        if lim is None:
            self._end('fail', f'Рука не достаёт до высоты {self.z_grasp:.1f} см — проверьте геометрию (calib/data/arm_geometry.json).')
            return False
        w = lim[1] - lim[0]
        m = self.cfg['band_margin'] * w
        self.band = (lim[0] + m, lim[1] - m)
        # для РАЗМЕЩЕНИЯ «в зону»: поза «у пола» посередине полосы и где эта точка относительно робота
        rm = (self.band[0] + self.band[1]) / 2.0
        sol = self.planner.solve(rm, self.z_grasp, prefer=TRAVEL_POSE)
        if sol:
            self.calib.pose = (round(sol[0]['q1']), round(sol[0]['q2']))
            x, z = self.frames.arm_to_robot(rm, 0.0)
            self.calib.spot = (x, z, 0.0)
        return True

    def _blocked(self, perc, st, need_m):
        if st is not None and getattr(st, 'blocked', False):
            return True
        if self.nav is not None and hasattr(self.nav, 'obstacle_ahead'):
            try:
                return bool(self.nav.obstacle_ahead(perc, st, need_m))
            except Exception:
                return False
        return False

    def _observe(self, perc, odom, now, since=None, gate_cm=None):
        """Свежее наблюдение цели → (мир x, мир z, время кадра) или None. gate — от запомненной цели."""
        t = perc.target if perc is not None else None
        if t is None or now - perc.t > self.cfg['obs_max_age_s']:
            return None
        if since is not None and perc.t < since:
            return None
        wx, wz = odom.to_world(t.x, t.z)
        if self.wt is not None:
            gate = (gate_cm if gate_cm is not None else self.cfg['gate_cm']) / 100.0
            if math.hypot(wx - self.wt[0], wz - self.wt[1]) > gate:
                return None
        return wx, wz, perc.t

    def _collect(self, perc, odom, now, since=None, gate_cm=None):
        o = self._observe(perc, odom, now, since, gate_cm)
        if o is not None and (not self.obs_buf or o[2] != self.obs_buf[-1][2]):
            self.obs_buf.append(o)

    @staticmethod
    def _median(buf):
        xs, zs = sorted(o[0] for o in buf), sorted(o[1] for o in buf)
        k = len(buf) // 2
        return xs[k], zs[k]

    def y_aim(self):
        """Боковое смещение (в «сырых» измерениях камеры), на которое целимся: качание на повторных попытках
        (0, +d, −d, +2d, …) минус поправка монтажа. y_сырой = y_aim() ⇒ цель ровно в плоскости руки."""
        k = self.tries
        dither = 0.0 if k == 0 else (1 if k % 2 == 1 else -1) * ((k + 1) // 2) * self.cfg['dither_cm']
        return dither - self.cfg['bias_y_cm']

    def _expected_visible(self, odom):
        x, z = odom.to_robot(self.wt[0], self.wt[1])
        c = self.cfg
        if self.floor_visible is not None:
            return self.floor_visible(x, z)
        return self.frames.expected_visible(x, z, c['vis_margin_cm'], c['vis_half_deg'])

    def _target_arm(self, odom):
        """Где цель относительно руки сейчас: (r, y, x_робот, z_робот). r — с поправкой bias_r; y — отклонение
        от прицела (0 — цель ровно в плоскости руки с учётом поправки и качания), см."""
        x, z = odom.to_robot(self.wt[0], self.wt[1])
        r, y = self.frames.robot_to_arm(x, z)
        return r + self.cfg['bias_r_cm'], y - self.y_aim(), x, z

    # ------------------------------------------------------------ ЦЕЛЬ
    def _st_target(self, perc, odom, now):
        self._collect(perc, odom, now)
        if len(self.obs_buf) >= self.cfg['n_obs']:
            self.wt = self._median(self.obs_buf) + (0.0,)
            r, y, _, _ = self._target_arm(odom)
            self._go('ПОДЪЕЗД', f'Цель: {r:.0f} см вперёд от оси руки, {y:+.1f} см вбок. Подъезжаю.', 'look')
            return self._cmd()
        if now - self.t_state > self.cfg['lost_s']:
            return self._end('lost', 'Цель потеряна — не вижу предмет.')
        return self._cmd()

    # ------------------------------------------------------------ ПОДЪЕЗД
    def _st_approach(self, perc, st, odom, now):
        c = self.cfg
        if now - self.t_state > c['max_align_s']:
            return self._end('lost', 'Не удаётся встать к предмету — ищу снова.')
        if self.phase == 'look':
            self._collect(perc, odom, now, since=self.t_phase + 0.25)
            waited = now - self.t_phase
            if len(self.obs_buf) >= c['n_obs'] or waited >= c['settle_s'] + 0.6:
                if self.obs_buf:
                    self.wt = self._median(self.obs_buf) + (0.0,)
                    self.miss_looks = 0
                elif self._expected_visible(odom):
                    self.miss_looks += 1                       # по одометрии он в кадре, а камера его не видит
                    if self.miss_looks >= c['miss_looks_max']:
                        return self._end('lost', 'Предмет пропал из поля зрения (по расчёту он должен быть виден) — ищу снова.')
                return self._decide(perc, st, odom)
            return self._cmd()
        if self.phase == 'turn':
            if now - self.t_phase > 8.0:
                self._phase('look')
                return self._cmd()
            v = self.heading.command(odom, self.turn_target)
            if v is None:
                self._phase('look')
                return self._cmd()
            return self._cmd(*v)
        if self.phase == 'drive':
            return self._drive(perc, st, odom, now)
        self._phase('look')
        return self._cmd()

    def _decide(self, perc, st, odom):
        c = self.cfg
        r, y, x, z = self._target_arm(odom)
        lo, hi = self.band
        far = r > hi + 15.0
        tol_y = max(c['tol_y_cm'], r * math.tan(math.radians(2.0))) if far else c['tol_y_cm']
        if abs(y) > tol_y:
            d = self.frames.turn_to_align(x, z, self.y_aim())
            if d is None:                                          # цель сбоку ближе оси руки — поворотом не поймать
                self._start_drive(odom, -1, 5.0, 'Цель слишком близко сбоку от руки — отъезжаю.')
            else:
                self.turn_target = odom.th + math.radians(d)
                self.heading.reset()
                self.msg = f'Довернуть корпус на {d:+.1f}° (боковое смещение {y:+.1f} см).'
                self._phase('turn')
            return self._cmd()
        if r < lo or r > hi:
            er = r - (lo + hi) / 2.0
            burst = min(abs(er), c['far_burst_cm'] if abs(er) > 30.0 else c['max_burst_cm'])
            self._start_drive(odom, 1 if er > 0 else -1, burst, f'До полосы захвата {er:+.1f} см — проезжаю {burst:.0f} см.')
            return self._cmd()
        return self._start_grasp(st, odom, r, y)

    def _start_drive(self, odom, direction, cm, msg):
        self.drive = (odom.x, odom.z, cm / 100.0, direction)
        self.msg = msg
        self._phase('drive')

    def _drive(self, perc, st, odom, now):
        sx, sz, goal, direction = self.drive
        done = math.hypot(odom.x - sx, odom.z - sz)
        pct = self.cfg['fine_pct'] if goal <= 0.08 else self.cfg['drive_pct']
        v_est = max(0.02, odom.k * (pct - odom.dead))
        if done >= goal or now - self.t_phase > goal / v_est + 2.0:
            self._phase('look')
            return self._cmd()
        if direction > 0 and self._blocked(perc, st, goal - done + 0.10):
            return self._end('lost', 'Препятствие на пути к предмету.')
        return self._cmd(direction * pct, direction * pct)

    # ------------------------------------------------------------ ЗАХВАТ
    def _start_grasp(self, st, odom, r, y):
        arm = list(getattr(st, 'arm', []) or [])
        start = (arm[1], arm[2]) if len(arm) >= 3 else tuple(TRAVEL_POSE)
        try:
            traj = self.planner.plan_pick(r, self.z_grasp, hover_cm=self.cfg['hover_cm'], start_pose=start,
                                          grip_open=self.calib.grip_open, grip_close=self.calib.grip_closed)
        except (ValueError, GeometryNotCalibrated) as e:
            return self._end('lost', f'Захват не построить: {e}')
        self.player.start(traj)
        self.grasp_info = (r, y)
        self._go('ЗАХВАТ', f'Беру: {r:.1f} см вперёд, {y:+.1f} см вбок. {traj.notes[0] if traj.notes else ""}')
        return self._cmd()

    def _st_grasp(self, st, dt):
        arm = list(getattr(st, 'arm', []) or [])
        if len(arm) != 4:
            return self._end('arm_fault', 'Нет измеренного положения трёх суставов.')
        actual = arm[1:]
        target = self.player.step(dt, actual=actual)
        if self.player.stalled:
            return self._end('arm_fault', 'Рука не движется (отстаёт от траектории) — проверьте питание серв.')
        if self.player.done and st.at_pose(target):
            self._go('ПРОВЕРКА', 'Поднял. Отъезжаю и смотрю, взял ли.', 'back' if self.cfg['verify_back_cm'] > 0 else 'look')
        return self._cmd(0.0, 0.0, target)

    # ------------------------------------------------------------ ПРОВЕРКА
    def _st_check(self, perc, st, odom, now):
        c = self.cfg
        if self.phase == 'back':
            if self.drive is None:
                x, z = odom.to_robot(self.wt[0], self.wt[1])
                d, _ = self.frames.cam_ground_from_robot(x, z)
                need = self.frames.blind_cm() + c['vis_margin_cm'] - d     # на сколько отъехать, чтобы место вышло из слепой зоны
                back = min(c['verify_back_max_cm'], max(c['verify_back_cm'], need))
                self.drive = (odom.x, odom.z, back / 100.0, -1)
                self.t_phase = now
            sx, sz, goal, _ = self.drive
            done = math.hypot(odom.x - sx, odom.z - sz)
            pct = c['drive_pct']
            travel_limit = max(goal, c['verify_back_max_cm'] / 100) if self.floor_visible else goal
            ready = done >= goal and (not self.floor_visible or self._expected_visible(odom))
            if ready or done >= travel_limit or now - self.t_phase > travel_limit / max(0.02, odom.k * (pct - odom.dead)) + 2.0:
                self._phase('look')
                return self._cmd()
            return self._cmd(-pct, -pct)
        # 'look': ждём до секунды; предмет виден рядом с местом захвата — не взят
        self._collect(perc, odom, now, since=self.t_phase + 0.3, gate_cm=c['pushed_radius_cm'])
        if self.obs_buf:
            self.tries += 1
            wx, wz = self._median(self.obs_buf)
            moved = math.hypot(wx - self.wt[0], wz - self.wt[1]) * 100.0
            if self.tries >= c['max_tries']:
                return self._end('fail', f'Не взял за {self.tries} попытки.')
            self.wt = (wx, wz, 0.0)
            self._go('ПОДЪЕЗД', ('Предмет остался на месте' if moved <= c['check_radius_cm'] else
                                 f'Предмет сдвинут на {moved:.0f} см') + f' — попытка {self.tries + 1}.', 'look')
            return self._cmd()
        if now - self.t_phase > 1.0 and perc.near_ok and self.t_phase < perc.t and now - perc.t < 0.75:
            seen_ok = self._expected_visible(odom)
            if not seen_ok:
                return self._end('fail', 'Место захвата вне поля зрения. Захват не подтверждён.')
            return self._end('done', 'Предмет в захвате.')
        return self._cmd()


CubeGraspController = CalcGraspController      # имя из версии Егора — для совместимости
