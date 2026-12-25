#!/usr/bin/env python3
"""
robot_main_ver_13.py — главная программа робота для Raspberry Pi (комплекс версии 13_3).

КОМПЛЕКС 13_3 — Uno ver_10, обратная связь через ADS1115, гомография и общий видеопоток.

КОМПЛЕКС 13_2 (2026-11-19, Uno не меняется — ver_8):
  • Зрение «предмет по пропорциям» (из версии Егора): --vision vision_object_ver_13. Конфиг текущей сборки —
    один файл calib/data/detector_config.yaml (камера, высота/наклон Pi Camera, размеры и цвет предмета).
  • Захват ПО РАСЧЁТУ (обратная кинематика, из версии Егора): --grasp calc. Нужны calib/data/arm_geometry.json и
    frames.json (calib/manipulator/calibrate_arm_ver_13.py). По умолчанию — прежний захват по обучению (G).
  • Оба выбора можно записать в calib/data/auto.json: "vision": "vision_object_ver_13", "grasp": "calc".

ВЕРСИЯ 13 (2026-11-19):
  • Arduino: robot_uno_usb_ver_8.ino — замер напряжения АКБ на A0 (делитель 100 к / 8,2 к),
    пороги остановки сонаров задаёт Pi (по подрежиму). Энкодер ПЛ, канал B перенесён A0 → D11.
    Перепрошивка ОБЯЗАТЕЛЬНА (поэтому версия 13).
  • Авто-режим разбит на ПОДРЕЖИМЫ (mission_ver_13.py): Ожидание → Поиск ⇄ Сбор → Возврат,
    Аварийный останов. Текущий подрежим и этап — во второй строке экрана.
  • Текстовые команды оператора: Enter → набрать «Пуск» / «Остановка» / «Возврат» → Enter.
    Клавиши: 2 — авто (Ожидание), 2 ещё раз — «Пуск», пробел — «Остановка», V — «Возврат».
  • Езда по маршруту calib/data/route.json (route_ver_13.py); нет файла — свободный поиск, как раньше.
  • CSV-журнал каждые 50 мс: logs/journal/журнал_ДАТА_ВРЕМЯ.csv (journal_ver_13.py).
  • Заряд АКБ (В и %) на экране и в журнале (battery_ver_13.py); ≤ 20 % — Возврат, ≤ 5 % — останов.
  • U в ручном режиме — запомнить позу руки «положить цель» (резервуар на борту).

ВЕРСИЯ 12 (2026-11-13):
  • Arduino: robot_uno_usb_ver_7.ino — новый регулятор скорости колёс (упреждение по замеру +
    ПИ(Д)), настройки ходовой в EEPROM Uno (записывает pid_diag_ver_13.py). Перепрошивка
    ОБЯЗАТЕЛЬНА (поэтому версия 12).
  • Если энкодеры борта не подтверждают движение, Uno не выключает борт, а ведёт его без обратной
    связи; на экране строка «Энкодеры» пишет причину. Программа больше не останавливает робота
    при ST_STALL (с прошивкой ver_7).
  • На Uno отправляется только то, что есть в calib/pid.json; max_tps берётся с Uno.

ВЕРСИЯ 11 (2026-11-13):
  • Arduino: robot_uno_usb_ver_6.ino — подключены все 4 энкодера; скорость борта для ПИД —
    среднее исправных колёс. Перепрошивка ОБЯЗАТЕЛЬНА (поэтому версия 11).
  • На экране — скорость каждого колеса и неисправные энкодеры.
  • Пока сонаров нет (USE_SONARS = false в прошивке), авто-режим не едет: объезжать нечем.

ВЕРСИЯ 10 (2026-11-13):
  • Arduino: robot_uno_usb_ver_5.ino — ПИД скорости колёс по энкодерам JGA25-370B (4 колеса),
    MPU-6050 необязателен, левый сонар на A2/A3. Перепрошивка ОБЯЗАТЕЛЬНА (поэтому версия 10).
    При запуске программа отправляет на Uno параметры ПИД из calib/pid.json.
    Клавиша P — ПИД вкл/выкл (выкл — как раньше, % = ШИМ; если отвалился энкодер).
  • Ручной режим: проценты — это теперь СКОРОСТЬ колёс (% от максимума), не ШИМ.
    Авто-режим (nav/grasp писались под старый ШИМ) пересчитывается в те же м/с (legacy_pct).
  • Зрение — по договору vision_api_ver_13.py: две камеры (Pi Camera — вблизи,
    веб-камера — вдаль). По умолчанию vision_default_ver_13.py; своя программа команды зрения:
    --vision имя_модуля. Новый этап авто-режима ПОДХОД (едет на цель, найденную вдали).
  • Пульт 8BitDo Ultimate 2.4G (приёмник в USB Pi) — gamepad_ver_13.py; --no-pad — без пульта.
  • Одометрия по энкодерам (calib/motion.json: wheel_d_m, track_m).

Авто-режим (auto_mode_ver_13.py) — конечный автомат:
  ПОИСК / ОБЪЕЗД → (ПОДХОД) → ЦЕЛЬ → ПОДЪЕЗД → ЗАХВАТ → ПРОВЕРКА → ГОТОВО
  ПОИСК    — ездит по аудитории, периодически осматривается           (nav_ver_13.py)
  ОБЪЕЗД   — три сонара / застревание → объезд                        (nav_ver_13.py)
  ПОДХОД   — веб-камера видит трубочку вдали → едет на неё по пеленгу (v10)
  ЦЕЛЬ     — Pi Camera видит трубочку 3 кадра подряд → навестись      (grasp_ver_13.py)
  ПОДЪЕЗД  — встать так, чтобы трубочка оказалась в точке захвата
  ЗАХВАТ   — открыть, опустить руку, сжать, поднять
  ПРОВЕРКА — трубочка осталась на полу? → ещё раз (или ОТХОД и искать другую)

Рядом с программой должны лежать все файлы *_ver_13.py из архива и папка calib/
(калибровки — см. README_ver_13.md). Если камера не открылась — ручной режим всё равно работает.

РЕЖИМЫ (клавиши в терминале):
  1 — РУЧНОЙ: езда стрелками, рука клавишами (как в версии 4), P — ПИД вкл/выкл
  2 — АВТО (подрежим «Ожидание»); 2 ещё раз — команда «Пуск»
  пробел — стоп колёс (в авто — команда «Остановка»: Аварийный останов), V — «Возврат», X — выход
  Enter — набрать текстовую команду (Пуск / Старт / Остановка / Стоп / Возврат), Esc — отмена

ОБУЧЕНИЕ ТОЧКИ ЗАХВАТА (один раз, ручной режим): G — см. README_ver_13.md (шаги пишутся на экране).

ЗАПУСК:
  python3 robot_main_ver_13.py                   обычный режим (пульт подхватится сам)
  python3 robot_main_ver_13.py --stream          + видео обеих камер: http://robot.local:8000
  python3 robot_main_ver_13.py --color красный   цвет трубочек (по умолчанию все цвета из calib/colors.json)
  python3 robot_main_ver_13.py --vision vision_team   зрение команды (договор: vision_api_ver_13.py)
  python3 robot_main_ver_13.py --vision vision_object_ver_13 --grasp calc   13_2: предмет по пропорциям + захват по расчёту
  python3 robot_main_ver_13.py --no-vision       без камер, только ручной режим
  python3 robot_main_ver_13.py --no-pad          без пульта
  python3 robot_main_ver_13.py --auto            без экрана, сразу авто-режим и «Пуск» (печатает подрежим)
  python3 robot_main_ver_13.py --auto --release 5   …и через 5 с класть трубочку и искать следующую
  python3 robot_main_ver_13.py --sim             СИМУЛЯЦИЯ без железа (Uno ver_8, 2 камеры, 3 сонара)
  python3 robot_main_ver_13.py --sim --auto --minutes 3   симуляция без экрана, итог в конце
"""
# --- комплекс 13_1: программы разложены по папкам, данные калибровок — в calib/data/ ---
import os as _os, sys as _sys
ROOT = _os.path.dirname(_os.path.abspath(__file__))
while not _os.path.isdir(_os.path.join(ROOT, 'common')) and _os.path.dirname(ROOT) != ROOT:
    ROOT = _os.path.dirname(ROOT)            # корень комплекса — папка, где лежит «common»
for _d in ('common', 'gamepad', 'manipulator', 'vision', 'auto'):
    _p = _os.path.join(ROOT, _d)
    if _p not in _sys.path:
        _sys.path.insert(0, _p)
CALIB_DATA_DIR = _os.path.join(ROOT, 'calib', 'data')   # pid.json, motion.json, colors.json …
LOG_DIR = _os.path.join(ROOT, 'logs')                     # отчёты диагностики и записи тестов
JOURNAL_DIR = _os.path.join(LOG_DIR, 'journal')           # v13: CSV-журнал выполнения задания
if __name__ == '__main__':
    _os.makedirs(CALIB_DATA_DIR, exist_ok=True)
    _os.makedirs(LOG_DIR, exist_ok=True)
    _os.chdir(ROOT)
# --- конец вставки ---

import argparse
import curses
import json
import os
import threading
import time

from robot_common_ver_13 import (RELEASE, ARM_SPEED, FLAG_PID_OFF, GRIP_CLOSED, GRIP_OPEN, HOME, LIMITS, LOOP_HZ,
                                ROT_STOP, ST_BAD_CRC, ST_IMU_ERR, ST_NO_CMD, ST_OBST_L, ST_OBST_R, ST_OBSTACLE,
                                ST_SONAR_ERR, ST_STALL, TRAVEL_POSE, WHEEL_NAMES, FB_TEXT, Link, apply_pid, legacy_pct, odom_from_calib)
from arm_feedback_ver_13 import ArmFeedback, CHANNELS
from battery_ver_13 import Battery
from journal_ver_13 import Journal
from mission_ver_13 import limit_speeds

HERE = os.path.dirname(os.path.abspath(__file__))

# ============================ НАСТРОЙКИ (как в версии 4) ============================
DRIVE_SPEED = 50                  # скорость ручной езды, % (клавиши + / -)
TURN_SPEED = 60                   # скорость разворота на месте, %
ROT_SPEED = 25                    # скорость ручного вращения основания: ROT_STOP ± это число
ROT_HOLD = 0.6                    # вращение длится, пока держат клавишу (+0.6 с)
ARM_STEP = 5                      # шаг ручного управления рукой, °
TLM_LOST_S = 1.0                  # нет телеметрии дольше — авто-режим стоит
CALIB_DIR = CALIB_DATA_DIR
PAD_ARM_SPEED = 60                # °/с — нижний сустав правым стиком, средний крестовиной
PAD_TAKEOVER = 0.5                # в АВТО левый стик дальше этого — перехват, переход в РУЧНОЙ
                                  # v13: только в «Ожидании»/«Аварийном останове», если в auto.json
                                  # нет "pad_takeover": true (по маршруту ручное управление после «Старт» запрещено)


# ============================ МОДУЛИ ВЕТОК ============================
def load_odom(calib_dir):
    """Одометрия с калибровкой движения calib/motion.json (v10: энкодеры — wheel_d_m, track_m)."""
    return odom_from_calib(calib_dir)


def make_grasp(kind, calib_dir, nav, warn):
    """13_2: 'taught' — захват по обученной позе (G, трубочки); 'calc' — по расчёту (обратная кинематика).
    Если для расчёта нет замеров руки — честно предупредить и взять захват по обучению."""
    from grasp_ver_13 import GraspController
    if kind == 'calc':
        try:
            from calc_grasp_ver_13 import CalcGraspController
            g = CalcGraspController.from_calib(calib_dir, navigator=nav)
            if not g.frames.calibrated:
                warn.append('захват по расчёту: frames.json не замерен — монтаж камеры/руки по умолчанию')
            return g
        except Exception as e:
            warn.append(f'захват по расчёту недоступен ({e}) — беру захват по обучению (G)')
    return GraspController(calib_dir=calib_dir, navigator=nav)


def build_auto(vision, calib_dir, grasp_kind='taught'):
    """Собрать авто-режим из модулей. → (AutoMode или None, список предупреждений, Mission или None)."""
    warn = []
    try:
        from auto_mode_ver_13 import AutoMode
        from grasp_ver_13 import GraspController
        from nav_ver_13 import Navigator
        from mission_ver_13 import Mission, load_auto_cfg
        from route_ver_13 import load_route
    except ImportError as e:
        return None, [f'авто-режим недоступен: нет модуля ({e})'], None
    odom, motion_ok = load_odom(calib_dir)
    if not motion_ok:
        warn.append('нет calib/motion.json — колесо 72 мм «по умолчанию»')
    nav = Navigator(calib_dir=calib_dir)
    grasp = make_grasp(grasp_kind, calib_dir, nav, warn)
    if getattr(grasp, 'kind', '') == 'calc':
        grasp.floor_visible = getattr(vision, 'floor_visible', None)
    auto = AutoMode(vision, nav, grasp, odom)
    try:
        cfg = load_auto_cfg(calib_dir)
    except (OSError, ValueError) as e:
        from mission_ver_13 import DEFAULTS
        cfg = dict(DEFAULTS)
        warn.append(f'auto.json не прочитан ({e}) — настройки по умолчанию')
    try:
        route = load_route(calib_dir)
    except (OSError, ValueError) as e:
        route = None
        warn.append(f'маршрут не прочитан: {e} — свободный поиск')
    mission = Mission(auto, cfg, route=route, free_nav=nav)
    return auto, warn, mission


# ============================ ВИДЕО В БРАУЗЕРЕ ============================
def start_stream(robot, port=8000):
    import cv2
    from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

    def frame():
        v = robot.vision
        imgs = v.images() if v is not None and hasattr(v, 'images') else {}
        near, far = imgs.get('near'), imgs.get('far')
        if near is None and far is None:
            return None
        if near is not None and far is not None:                 # две камеры рядом
            width = max(1, round(far.shape[1] * near.shape[0] / far.shape[0]))
            img = cv2.hconcat([near, cv2.resize(far, (width, near.shape[0]))])
        else:
            img = (near if near is not None else far).copy()
        if hasattr(robot, 'point_status'):
            from point_station_ver_13 import draw_points
            draw_points(img, robot.point_status)
        else:
            cv2.putText(img, f'{robot.auto_state}', (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
        return cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 70])[1].tobytes()

    class H(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def do_GET(self):
            if self.path == '/':
                self.send_response(200)
                self.send_header('Content-Type', 'text/html; charset=utf-8')
                self.end_headers()
                self.wfile.write(b'<html><body style="margin:0;background:#111"><img src="/s" style="width:100%"></body></html>')
            elif self.path == '/frame.jpg':
                source = getattr(robot.vision, 'raw_frame', None)
                raw = source() if source else None
                if raw is None:
                    self.send_error(503, 'No fresh raw frame')
                    return
                ok, jpg = cv2.imencode('.jpg', raw)
                if not ok:
                    self.send_error(503)
                    return
                self.payload('image/jpeg', jpg.tobytes())
            elif self.path == '/vision.json':
                perc = robot.auto.perception() if robot.auto else None
                data = {'near_ok': bool(perc and perc.near_ok), 't': perc.t if perc else None,
                        'targets': [dict(color=o.color, x_m=o.x, z_m=o.z, phi_deg=o.phi)
                                    for o in perc.tubes] if perc else []}
                if hasattr(robot, 'point_status'):
                    data['points'] = robot.point_status
                self.payload('application/json; charset=utf-8', json.dumps(data, ensure_ascii=False).encode())
            elif self.path == '/s':
                self.send_response(200)
                self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=f')
                self.end_headers()
                try:
                    while not stopped.is_set():
                        jpg = frame()
                        if jpg:
                            self.wfile.write(b'--f\r\nContent-Type: image/jpeg\r\n\r\n' + jpg + b'\r\n')
                        time.sleep(0.15)
                except (BrokenPipeError, ConnectionResetError):
                    pass

        def payload(self, kind, body):
            self.send_response(200)
            self.send_header('Content-Type', kind)
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(body)

    stopped = threading.Event()

    class StreamServer(ThreadingHTTPServer):
        def server_close(self):
            stopped.set()
            super().server_close()

    srv = StreamServer(('', port), H)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    return srv


# ============================ ЛОГИКА РОБОТА ============================
class Robot:
    def __init__(self, vision, auto, warnings=(), pad=None, vmax_m_s=0.0, mission=None, battery=None,
                 journal=None, track_m=0.20, feedback=None):
        self.vision, self.auto = vision, auto
        self.mission = mission            # v13: подрежимы авто-режима
        self.battery = battery or Battery()
        self.journal = journal            # v13: CSV-журнал (None — не вести)
        self.track = track_m
        self.typing = None                # v13: набираемая текстовая команда (None — не набирается)
        self.last_cmd_text = ''
        self.pad = pad
        self.vmax = vmax_m_s              # v10: м/с при 100 % (MAX_TPS · m_per_tick) — для legacy_pct
        self.pid_off = False              # v10: P — ПИД выключен (% = ШИМ)
        self.pad_driving = False
        self.pad_text = ''
        self.warnings = list(warnings)
        self.mode = 'РУЧНОЙ'
        self.vl = self.vr = 0.0
        self.drive_speed = DRIVE_SPEED
        self.rot_stop = ROT_STOP
        self.feedback = feedback or ArmFeedback(CALIB_DIR)
        self.target_since = self.feedback.clock()
        self.arm_on_hold = False
        self.arm = [self.rot_stop, 13, 13, 120]  # SERVO_HOME прошивки ver_10 после открытия USB
        self.arm_target = list(self.arm)
        self.rot_until = 0.0
        self.auto_state = '—'
        self.message = 'Готов. 1 — ручной режим, 2 — авто.'

    @property
    def sub(self):
        """v13: подрежим авто-режима для экрана и журнала ('' — ручной режим)."""
        return self.mission.sub if self.mode == 'АВТО' and self.mission is not None else ''

    def event(self, text):
        if self.journal is not None:
            self.journal.event(text)

    # ---------- рука (как в версии 4) ----------
    def set_arm(self, pose):
        target = [max(lo, min(hi, a)) for a, (lo, hi) in zip(pose[1:], LIMITS[1:])]
        if target != self.arm_target[1:]:
            self.target_since = self.feedback.clock()
        self.arm_target = [self.rot_stop, *target]

    def nudge(self, j, delta):
        pose = list(self.arm_target)
        pose[j] += delta
        self.set_arm(pose)

    def rotate(self, direction, hold=ROT_HOLD):
        self.arm_target[0] = self.rot_stop + direction * ROT_SPEED
        self.rot_until = time.monotonic() + hold

    def trim_stop(self, delta):
        self.rot_stop = max(60, min(150, self.rot_stop + delta))
        self.rot_until = 0
        self.message = (f'«Стоп» серво 360° = {self.rot_stop}. Когда основание стоит совсем — '
                        f'впишите {self.rot_stop} в ROT_STOP в robot_common_ver_13.py и в скетче.')

    def arm_arrived(self):
        return self.feedback.arrived(self.arm_target[1:], self.target_since)

    def step_arm(self, dt):
        if time.monotonic() > self.rot_until:
            self.arm_target[0] = self.rot_stop
        self.arm[0] = self.arm_target[0]
        step = ARM_SPEED * dt
        for j in range(1, 4):
            d = self.arm_target[j] - self.arm[j]
            self.arm[j] += max(-step, min(step, d))

    # ---------- режимы ----------
    def set_mode(self, mode):
        self.vl = self.vr = 0
        if mode == self.mode:
            return
        if mode == 'АВТО':
            if self.auto is None or self.mission is None:
                self.message = 'Авто недоступен: ' + ('; '.join(self.warnings) or 'камера не подключена.')
                return
            self.auto.reset()
            self.mission.enter_wait()                    # v13: авто начинается с подрежима «Ожидание»
            if self.feedback.pose()[0] is not None:
                self.set_arm(HOME)
            self.auto_state = self.mission.sub
            self.message = self.mission.msg
            self.event('режим: РУЧНОЙ → АВТО')
        else:
            if self.mission is not None and self.mode == 'АВТО':
                self.event(f'режим: АВТО ({self.mission.sub}) → РУЧНОЙ')
            self.auto_state = '—'
            self.message = 'Ручной режим.'
        self.mode = mode

    def command(self, text):
        """v13: текстовая команда оператора (Пуск / Остановка / Возврат) или такая же клавиша."""
        t = text.strip()
        if not t:
            return
        words = t.split()
        if words[0].lower() == 'ос':
            if self.mode != 'РУЧНОЙ' or self.vl or self.vr:
                self.message = 'Для калибровки остановите колёса и включите ручной режим.'
                return
            try:
                if words[1:] == ['сохранить']:
                    self.feedback.save()
                    self.message = 'Калибровка трёх суставов сохранена и применена.'
                elif len(words) == 3 and words[1].upper() in self.feedback.points:
                    name = words[1].upper()
                    if words[2].lower() == 'сброс':
                        self.feedback.points[name] = []
                        self.message = f'{name}: черновик замеров очищен.'
                    else:
                        j = CHANNELS.index(int(name[2:])) + 1
                        if abs(self.arm[j] - self.arm_target[j]) > 0.5:
                            raise ValueError('дождитесь остановки сустава')
                        self.message = self.feedback.record(name, float(words[2].replace(',', '.')), self.target_since)
                else:
                    raise ValueError('ос CH4|CH8|CH6 угол (или сброс), ос сохранить')
            except (ValueError, OSError) as exc:
                self.message = str(exc)
            self.event(self.message)
            return
        if self.mode != 'АВТО':
            if t.lower() in ('пуск', 'старт', 'start', 'go'):
                self.set_mode('АВТО')                    # «Пуск» из ручного — сначала в Ожидание
                if self.mode != 'АВТО':
                    return
            elif t.lower() in ('остановка', 'стоп', 'stop'):
                self.vl = self.vr = 0
                self.event('команда «Остановка» (ручной режим)')
                self.message = 'Принято: «Остановка» — колёса стоят.'
                return
            else:
                self.message = f'«{t}»: команда для авто-режима (клавиша 2). Команды: Пуск, Остановка, Возврат.'
                return
        if t.lower() in ('остановка', 'стоп', 'stop'):
            self.vl = self.vr = 0                        # колёса — сразу, не дожидаясь следующего шага
        self.last_cmd_text = self.mission.command(t)
        self.message = self.last_cmd_text

    def step_auto(self, link, dt=1.0 / LOOP_HZ):
        """v13: шаг подрежима (mission_ver_13): связь, отказы, АКБ и препятствия проверяет Mission."""
        m = self.mission
        tlm_ok = time.monotonic() - link.last_tlm <= TLM_LOST_S
        angles, error = self.feedback.pose()
        state = link.state([self.arm[0], *angles] if angles is not None else [], self.arm_arrived())
        state.arm_feedback_error = error
        cmd = m.step(state, dt, tlm_ok, self.battery)
        if m.sub == 'Аварийный останов':
            self.rot_until = 0.0
            if not self.arm_on_hold:
                self.set_arm([self.rot_stop, *(angles if angles is not None else self.arm[1:])])
                self.arm = list(self.arm_target)
                self.arm_on_hold = True
        else:
            self.arm_on_hold = False
        for e in m.events():
            self.event(e)
        link.set_stop(*m.stop_cm())                          # пороги стопа сонаров — по подрежиму (Uno ver_8)
        # v10: nav/grasp думают в «старых» процентах ШИМ → проценты скорости ПИД (те же м/с)
        if link.pid_on:
            vl, vr = legacy_pct(cmd.vl, self.vmax), legacy_pct(cmd.vr, self.vmax)
            v_max, w_max = m.speed_limits()                   # v13: ≤ 0,3 м/с в Поиске, ≤ 0,1 м/с в Сборе
            self.vl, self.vr = limit_speeds(vl, vr, self.vmax, self.track, v_max, w_max)
        else:
            self.vl, self.vr = cmd.vl, cmd.vr
        if cmd.arm and angles is not None:
            self.set_arm([0, *cmd.arm])
        if cmd.rot:
            self.rotate(1 if cmd.rot > 0 else -1, hold=0.1)
            self.arm_target[0] = self.rot_stop + cmd.rot * ROT_SPEED
        self.auto_state = cmd.state or ''
        self.message = cmd.message or self.message

    def teach_place(self):
        """v13: U в ручном режиме — запомнить текущую позу руки как «положить цель» (резервуар на борту)."""
        if self.auto is None or self.auto.grasp is None:
            self.message = 'Нет модуля захвата.'
            return
        angles, error = self.feedback.pose()
        if angles is None:
            self.message = error
            return
        self.message = self.auto.grasp.teach_place(angles)
        if self.mission is not None and self.mission.cfg.get('place') == 'auto' and not self.auto.drop_xz:
            self.auto.place_mode = 'pose'

    def teach(self):
        """G в ручном режиме: обучение точки захвата (шаги — в grasp_ver_13.GraspController.teach)."""
        if self.auto is None:
            self.message = 'Обучение недоступно: нет камеры или модуля захвата.'
            return
        angles, error = self.feedback.pose()
        if angles is None:
            self.message = error
            return
        self.message = self.auto.grasp.teach(self.auto.perception(), angles)

    def toggle_pid(self, link):
        """P: ПИД на Uno вкл/выкл. Выкл — % идут прямо в ШИМ (как в ver_4): если энкодер не считает."""
        self.pid_off = not self.pid_off
        link.flags = FLAG_PID_OFF if self.pid_off else 0
        self.vl = self.vr = 0
        self.message = ('ПИД ВЫКЛЮЧЕН: проценты = ШИМ, как в версии 9. P — включить.' if self.pid_off else
                        'ПИД включён: проценты = скорость колёс.')

    # ---------- v10: пульт ----------
    def step_pad(self, link, dt):
        pad = self.pad
        if pad is None:
            return
        if not pad.connected:
            if self.pad_driving:                         # пульт пропал во время езды — стоп
                self.vl = self.vr = 0
                self.pad_driving = False
                self.message = 'Пульт пропал — стоп.'
            self.pad_text = 'пульт не найден'
            return
        self.pad_text = 'пульт OK'
        for b in pad.pressed():
            if b == 'START':                             # v13: в АВТО — команда «Пуск»
                if self.mode == 'АВТО':
                    self.command('Пуск')
                else:
                    self.set_mode('АВТО')
            elif b == 'BACK':
                self.vl = self.vr = 0
                self.set_mode('РУЧНОЙ')
            elif b == 'HOME':                            # v13: в АВТО — «Остановка» (аварийный останов)
                self.key(' ')
            elif b == 'A':
                self.key('o')
            elif b == 'B':
                self.key('c')
            elif b == 'X':
                self.key('h')
            elif b == 'Y':
                self.key('t')
            elif b == 'LB':
                self.key('-')
            elif b == 'RB':
                self.key('+')
        ly, lx = -pad.axis('LY'), pad.axis('LX')        # стик вверх — минус по оси
        if self.mode == 'АВТО':
            m = self.mission
            allowed = m is None or m.cfg.get('pad_takeover') or m.sub in ('Ожидание', 'Аварийный останов')
            if max(abs(ly), abs(lx)) > PAD_TAKEOVER and allowed:     # перехват управления
                self.set_mode('РУЧНОЙ')
                self.message = 'Перехват с пульта: ручной режим.'
            else:
                return
        if self.mode != 'РУЧНОЙ':
            return
        if lx or ly:
            s = self.drive_speed
            fwd, turn = ly * s, lx * max(TURN_SPEED, s) * (0.6 if abs(ly) > 0.2 else 1.0)
            vl, vr = fwd + turn, fwd - turn
            m = max(abs(vl), abs(vr), 100) / 100
            self.vl, self.vr = vl / m, vr / m
            self.pad_driving = True
        elif self.pad_driving:                           # отпустили стик — стоп
            self.vl = self.vr = 0
            self.pad_driving = False
        rx, ry = pad.axis('RX'), -pad.axis('RY')
        if abs(rx) > 0.3:
            self.rotate(1 if rx > 0 else -1, hold=0.15)
        if ry:
            self.nudge(1, ry * PAD_ARM_SPEED * dt)
        hy = -pad.axis('HATY')
        if hy:
            self.nudge(2, (1 if hy > 0 else -1) * PAD_ARM_SPEED * dt)

    def show_target(self):
        """T: что видит зрение сейчас — трубочки и свободное место впереди."""
        if self.auto is None:
            self.message = 'Зрение недоступно.'
            return
        p = self.auto.perception()
        txt = [f'{tb.color}: x {tb.x * 100:+.0f} z {tb.z * 100:.0f} см, ось {tb.phi:+.0f}° '
               '(по полу)' for tb in p.tubes[:3]] or ['вблизи трубочек не видно']
        txt += [f'вдали {f.color}: пеленг {f.bearing:+.0f}°' + (f', ~{f.dist:.1f} м' if f.dist_known else '')
                for f in p.far[:2]]
        if p.obstacles and p.obstacles.sectors:
            txt.append('свободно: ' + ' '.join(f'{f * 100:.0f}' for _, f in p.obstacles.sectors) + ' см (слева→направо)')
        self.message = 'Зрение: ' + '; '.join(txt)

    # ---------- клавиши ----------
    def key(self, k):
        km = {'й': 'q', 'ф': 'a', 'ц': 'w', 'ы': 's', 'у': 'e', 'в': 'd', 'щ': 'o', 'с': 'c',
              'р': 'h', 'ч': 'x', 'к': 'r', 'п': 'g', 'е': 't', 'х': '[', 'ъ': ']', 'м': 'v', 'г': 'u'}
        if isinstance(k, str):
            k = km.get(k.lower(), k.lower())
        if k == '1':
            self.set_mode('РУЧНОЙ')
        elif k == '2':
            if self.mode == 'АВТО':                      # v13: второе нажатие — «Пуск»
                self.command('Пуск')
            else:
                self.set_mode('АВТО')
        elif k == ' ':
            self.vl = self.vr = 0
            self.rot_until = 0
            if self.mode == 'АВТО':                      # v13: «Остановка» — Аварийный останов, режим АВТО
                self.command('Остановка')
            else:
                self.message = 'Стоп.'
        elif k == 'v' and self.mode == 'АВТО':
            self.command('Возврат')
        elif k == 'r' and self.mode == 'АВТО':
            self.auto.release()
        elif k == 't':
            self.show_target()
        elif self.mode == 'РУЧНОЙ':
            s, t = self.drive_speed, TURN_SPEED
            moves = {curses.KEY_UP: (s, s), curses.KEY_DOWN: (-s, -s),
                     curses.KEY_LEFT: (-t, t), curses.KEY_RIGHT: (t, -t)}
            arm_keys = {'w': (1, ARM_STEP), 's': (1, -ARM_STEP), 'e': (2, ARM_STEP), 'd': (2, -ARM_STEP)}
            if k in moves:
                self.vl, self.vr = moves[k]
            elif k in ('+', '='):
                self.drive_speed = min(100, self.drive_speed + 10)
            elif k in ('-', '_'):
                self.drive_speed = max(10, self.drive_speed - 10)
            elif k in arm_keys:
                self.nudge(*arm_keys[k])
            elif k in ('q', 'a'):
                self.rotate(+1 if k == 'q' else -1)
            elif k == 'o':
                self.nudge(3, GRIP_OPEN - self.arm_target[3])
            elif k == 'c':
                self.nudge(3, GRIP_CLOSED - self.arm_target[3])
            elif k == 'h':
                self.set_arm(HOME)
            elif k in ('[', ']'):
                self.trim_stop(-1 if k == '[' else +1)
            elif k == 'g':
                self.teach()
            elif k == 'u':
                self.teach_place()


# ============================ ЭКРАН ============================
HELP = [
    '1 — РУЧНОЙ   2 — АВТО (ещё раз — «Пуск»)   пробел — стоп / «Остановка»   V — «Возврат»   X — выход',
    'Enter — текстовая команда: Пуск / Остановка / Возврат (Esc — отмена)',
    'Езда:  ↑ вперёд  ↓ назад  ← → разворот на месте   + / − скорость',
    'Рука:  Q/A вращение (держать)   W/S нижний   E/D средний   O/C захват   H домой   [ ] «стоп» поворота',
    'ПИД:   P — вкл/выкл (выкл: % = ШИМ, как в v9)   Пульт: левый стик езда, START авто, BACK ручной',
    'Авто:  R — положить трубочку и искать следующую      T — что видит зрение',
    'Обучение (ручной): G — точка захвата, U — поза «положить цель» (резервуар)',
]


def draw_screen(scr, robot, link, sim):
    scr.erase()
    h, w = scr.getmaxyx()

    def put(y, x, text, attr=0):
        if 0 <= y < h:
            try:
                scr.addstr(y, x, text[:max(0, w - x - 1)], attr)
            except curses.error:
                pass

    B = curses.A_BOLD
    put(0, 0, f' РОБОТ v{RELEASE} ' + (' [СИМУЛЯЦИЯ] ' if sim else ''), curses.A_REVERSE | B)
    put(0, 26, robot.battery.text() + (' — ВЕРНУТЬСЯ' if robot.battery.low_return else ''),
        B if robot.battery.low_return else 0)
    m = robot.mission
    if robot.mode == 'АВТО' and m is not None:      # v13: подрежим — крупно во второй строке
        sub_attr = curses.A_REVERSE | B if m.sub == 'Аварийный останов' else B
        put(2, 0, 'Режим: АВТО | Подрежим: ', B)
        put(2, 24, f' {m.sub} ', sub_attr)
        extra = f'этап: {m.stage}' if m.stage else ''
        if m.sub == 'Аварийный останов' and m.stop_reason:
            extra = f'причина: {m.stop_reason}'
        put(2, 26 + len(m.sub), f'| {extra} | собрано {m.collected()}'
            + (f' | {m.task_time:.0f} с' if m.t_task0 else ''))
    else:
        put(2, 0, f'Режим: {robot.mode}', B)
    if robot.typing is not None:
        put(3, 0, f'Команда: {robot.typing}_   (Enter — выполнить, Esc — отмена)', curses.A_REVERSE)
    elif robot.journal is not None:
        put(3, 0, f'Журнал: {os.path.relpath(robot.journal.path, ROOT)} ({robot.journal.rows} строк)', curses.A_DIM)
    put(4, 0, f'Колёса:  левый {robot.vl:+5.0f} %   правый {robot.vr:+5.0f} %   (скорость езды {robot.drive_speed} %)'
              + (f'   | {robot.pad_text}' if robot.pad is not None else ''))
    put(6, 0, wheels_text(link))
    rot = robot.arm[0] - robot.rot_stop
    rot_txt = 'стоп' if abs(rot) < 1 else ('вращение ' + ('+' if rot > 0 else '−') + f'{abs(rot):.0f}')
    angles, error = robot.feedback.pose()
    raw = robot.feedback.raw()
    measured = (' / '.join(f'{a:.1f}°' for a in angles) if angles is not None else
                ' / '.join(f'{raw[c]:.3f}В' if c in raw else '—' for c in CHANNELS))
    put(5, 0, f'CH11 {rot_txt} | CH4 / CH8 / CH6: {measured} | задание ' +
        '/'.join(f'{a:.0f}°' for a in robot.arm_target[1:]))
    st = [n for n, b in (('нет команд', ST_NO_CMD), ('ПРЕПЯТСТВИЕ', ST_OBSTACLE), ('ошибка CRC', ST_BAD_CRC),
                         ('слева близко', ST_OBST_L), ('справа близко', ST_OBST_R),
                         ('СОНАР НЕ ОТВЕЧАЕТ', ST_SONAR_ERR), ('нет MPU-6050', ST_IMU_ERR),
                         ('ЕДЕТ БЕЗ ЭНКОДЕРОВ' if link.fw7 else 'КОЛЕСО ЗАКЛИНИЛО/ЭНКОДЕР', ST_STALL)) if link.status & b]
    if link.fw8 and link.stop_c is not None:
        st.append(f'стоп < {link.stop_c} см')
    age = time.monotonic() - link.last_tlm
    conn = 'связь OK' if age < 0.5 else f'НЕТ ТЕЛЕМЕТРИИ {age:.0f} с'
    put(7, 0, f'Arduino: {conn} | {sonar_text(link)} | ω_z {link.gz / 131:+6.1f} °/с | '
              f'{", ".join(st) or "статус норм."}')
    a = robot.auto
    if a:
        p = a.perception()
        tb = p.target
        tgt = (f'вблизи {tb.color} x {tb.x * 100:+.0f} z {tb.z * 100:.0f} см, ось {tb.phi:+.0f}°'
               if tb else 'вблизи нет')
        f = p.far[0] if p.far else None
        far = (f'вдали {f.color} {f.bearing:+.0f}°' + (f' ~{f.dist:.1f} м' if f.dist_known else '')) if f else 'вдали нет'
        vs = robot.vision.status() if hasattr(robot.vision, 'status') else ''
        put(8, 0, f'Зрение:  {a.worker.fps:4.1f} Гц ({vs}) | {tgt} | {far}')
        o = a.odom
        put(9, 0, f'Одометрия ({"энкодеры" if o.uses_encoders else "по команде"}): x {o.x:+.2f} z {o.z:+.2f} м, '
                  f'курс {o.th * 57.3:+.0f}° | взято трубочек: {a.done_count}'
                  + (f' | размещено: {a.placed_count} ({a.place_mode})' if a.place_mode != 'hold' else ''))
    elif robot.vision:
        put(8, 0, 'Зрение есть, авто-режим недоступен')
    else:
        put(8, 0, 'Камеры:  не подключены (авто-режим недоступен)')
    if robot.warnings or error:
        put(10, 0, 'Внимание: ' + '; '.join(filter(None, [error, *robot.warnings])), curses.A_DIM)
    put(11, 0, '» ' + robot.message, B)
    put(12, 0, wheels4_text(link), curses.A_DIM)
    for i, line in enumerate(HELP):
        put(13 + i, 0, line, curses.A_DIM if i else 0)
    scr.refresh()


# ============================ v13: CSV-ЖУРНАЛ ============================
def journal_row(robot, link):
    """Одна строка журнала (поля — journal_ver_13.FIELDS)."""
    a, m, b = robot.auto, robot.mission, robot.battery
    row = {'режим': robot.mode, 'подрежим': robot.sub, 'этап': robot.auto_state if robot.mode == 'АВТО' else '',
           'vл_%': f'{robot.vl:.0f}', 'vп_%': f'{robot.vr:.0f}',
           'шим_л_%': link.pwm_l, 'шим_п_%': link.pwm_r,
           'омега_град_с': f'{link.gz / 131:.1f}',
           'акб_в': '' if b.volts is None else f'{b.volts:.2f}',
           'акб_%': '' if b.pct is None else f'{b.pct:.0f}',
           'статус_uno': f'{link.status:02X}',
           'рука': '/'.join(f'{x:.0f}' for x in robot.arm[1:]),
           'сообщение': robot.message}
    angles, error = robot.feedback.pose()
    raw = robot.feedback.raw()
    row['рука_измерено'] = '/'.join(f'{v:.1f}' for v in angles) if angles is not None else ''
    row['рука_вольты'] = '/'.join(f'{raw[c]:.4f}' if c in raw else '' for c in CHANNELS)
    row['рука_статус'] = error or 'ОС исправна'
    son = lambda d: '' if d in (0, 999) else d * 10           # noqa: E731  см → мм, пусто — нет/эха нет
    row['сонар_ц_мм'] = son(link.dist) if link.sonars_on else ''
    if getattr(link, 'sonars3', False) and link.sonars_on:
        row['сонар_л_мм'], row['сонар_п_мм'] = son(link.dist_l), son(link.dist_r)
    if link.wheels_ok:
        row['энк_пл'], row['энк_пп'], row['энк_зл'], row['энк_зп'] = link.wheel_cnt
    elif link.enc_ok:
        row['энк_пл'], row['энк_пп'] = link.enc_l, link.enc_r
    if a is not None:
        o = a.odom
        row['x_см'], row['y_см'] = f'{o.x * 100:.1f}', f'{o.z * 100:.1f}'
        row['курс_град'] = f'{round(o.th * 57.2958, 1) % 360:.1f}'
        p = a.perception()
        row['цели_вблизи'] = ', '.join(f'{t.color} {t.x * 100:+.0f}/{t.z * 100:.0f}' for t in p.tubes[:3])
        row['цели_вдали'] = ', '.join(f'{f.color} {f.bearing:+.0f}°' + (f'/{f.dist:.1f}' if f.dist_known else '')
                                      for f in p.far[:3])
        row['собрано'] = m.collected() if m is not None else a.done_count
    return row


# ============================ ГЛАВНЫЙ ЦИКЛ ============================
def tick(robot, link, dt):
    link.poll()
    robot.feedback.poll(link)
    robot.battery.update(link.bat_adc)                  # v13: заряд АКБ (кадр 0x5E Uno ver_8)
    robot.step_pad(link, dt)
    if robot.mode == 'АВТО':
        robot.step_auto(link, dt)
    elif link.fw8:
        link.set_stop(15, 10)                            # ручной режим — пороги по умолчанию
    if link.status & ST_STALL and not link.fw7 and (robot.vl or robot.vr):   # v10: только ver_5/6: борт выключен
        robot.vl = robot.vr = 0
        robot.pad_driving = False
        robot.message = 'Колесо заклинило или энкодер не считает — стоп. (P — езда без ПИД)'
    robot.step_arm(dt)
    link.send(robot.vl, robot.vr, robot.arm)       # каждые 50 мс — даже если ничего не менялось
    if robot.journal is not None:
        robot.journal.write(journal_row(robot, link))


def run(scr, robot, link, sim):
    curses.curs_set(0)
    scr.nodelay(True)
    scr.keypad(True)
    dt = 1.0 / LOOP_HZ
    while True:
        t0 = time.monotonic()
        while True:
            try:
                k = scr.get_wch()
            except curses.error:
                break
            if robot.typing is not None:                 # v13: набор текстовой команды
                if k in ('\n', '\r', curses.KEY_ENTER):
                    txt, robot.typing = robot.typing, None
                    robot.event(f'введено: «{txt}»')
                    robot.command(txt)
                elif k in ('\x1b',):
                    robot.typing = None
                    robot.message = 'Команда отменена.'
                elif k in (curses.KEY_BACKSPACE, '\x7f', '\b'):
                    robot.typing = robot.typing[:-1]
                elif isinstance(k, str) and k.isprintable() and len(robot.typing) < 30:
                    robot.typing += k
                continue
            if k in ('\n', '\r', curses.KEY_ENTER):
                robot.typing = ''
                continue
            if k in ('x', 'X', 'ч', 'Ч'):
                return
            if k in ('p', 'P', 'з', 'З'):
                robot.toggle_pid(link)
                continue
            robot.key(k)
        tick(robot, link, dt)
        draw_screen(scr, robot, link, sim)
        time.sleep(max(0.0, dt - (time.monotonic() - t0)))


def run_headless(robot, link, minutes=0.0, world=None):
    """Без экрана: авто-режим и сразу «Пуск»; подрежим и этап печатаются раз в секунду и при смене.
    Задание закончилось (подрежим снова «Ожидание» после отчёта) — программа завершается."""
    robot.set_mode('АВТО')
    if robot.mode != 'АВТО':
        print(robot.message, flush=True)
        return
    robot.command('Пуск')
    print(robot.message, flush=True)
    dt, last_print, last_state = 1.0 / LOOP_HZ, 0.0, None
    t_end = time.monotonic() + minutes * 60 if minutes else None
    started = False
    while t_end is None or time.monotonic() < t_end:
        t0 = time.monotonic()
        tick(robot, link, dt)
        m = robot.mission
        state = (m.sub, robot.auto_state)
        if t0 - last_print > 1 or state != last_state:
            extra = f' | sim: {world.summary()}' if world is not None else ''
            print(f'{m.sub:17s} | {robot.auto_state[:22]:22s} | колёса {robot.vl:+4.0f} {robot.vr:+4.0f} | '
                  f'{robot.battery.text()} | {sonar_text(link)} | {robot.message}{extra}', flush=True)
            last_print = t0
        last_state = state
        started = started or m.sub != 'Ожидание'
        if not started and not m.pending_start and m.sub == 'Ожидание':
            print(m.msg, flush=True)
            return
        if started and m.sub == 'Ожидание' and getattr(m, 'report', ''):
            print(m.report, flush=True)
            break
        time.sleep(max(0.0, dt - (time.monotonic() - t0)))


def wheels_text(link):
    """v10: энкодеры и ПИД: «Колёса: ПИД вкл | Л 820 имп/с ШИМ 41 % (Σ 12034) | П ...»."""
    if not link.enc_ok:
        return 'Энкодеры: нет (на Uno прошивка без энкодеров — залейте robot_uno_usb_ver_8)'
    pid = 'ПИД вкл' if link.pid_on else 'ПИД ВЫКЛ'
    fb = ''
    if link.fw7 and link.pid_on and (link.fb_l or link.fb_r):     # v12: борт без обратной связи
        fb = ' | ' + '; '.join(f'{n}: {FB_TEXT[f]}' for n, f in (('Л', link.fb_l), ('П', link.fb_r)) if f)
    elif link.enc_ok and not link.fw8:
        fb = ' | прошивка не ver_8 (нет замера АКБ)!'
    return (f'Энкодеры: {pid} | Л {link.spd_l:+5d} имп/с ШИМ {link.pwm_l:+4d} % (Σ {link.enc_l}) | '
            f'П {link.spd_r:+5d} имп/с ШИМ {link.pwm_r:+4d} % (Σ {link.enc_r}){fb}')


def wheels4_text(link):
    """v11: все 4 колеса (кадр 0x5C прошивки ver_6)."""
    if not link.wheels_ok:
        return 'Колёса по отдельности: нет данных (нужна прошивка robot_uno_usb_ver_8)'
    parts = [f'{n} {t:+5d}{" НЕИСПР." if b else ""}'
             for n, t, b in zip(WHEEL_NAMES, link.wheel_tps, link.wheel_bad)]
    return 'Колёса, имп/с: ' + '  '.join(parts) + ('' if link.sonars_on else '   | сонаров нет')


def send_pid(link, calib_dir):
    """v12: на Uno ver_7 — только calib/pid.json (замер хранится в EEPROM Uno); max_tps — с Uno."""
    return apply_pid(link, calib_dir)


def sonar_text(link):
    """v9: «Л 45 | Ц 120 | П 999 см» (левый, центр, правый); 0 — датчик не отвечает, 999 — эха нет."""
    if not getattr(link, 'sonars3', False):
        return f'сонары: 1 | дистанция {link.dist:3d} см'
    f = lambda d: 'нет!' if d == 0 else f'{d:3d}'            # noqa: E731
    return f'сонары Л {f(link.dist_l)} | Ц {f(link.dist)} | П {f(link.dist_r)} см'


def main():
    ap = argparse.ArgumentParser(description=f'Робот {RELEASE}: управление, обратная связь MG90S и зрение по гомографии')
    ap.add_argument('port', nargs='?', help='порт Arduino (по умолчанию ищется сам)')
    ap.add_argument('--sim', action='store_true', help='симуляция без железа')
    ap.add_argument('--seed', type=int, default=1, help='симуляция: вариант расстановки')
    ap.add_argument('--minutes', type=float, default=0, help='--auto: остановиться через N минут')
    ap.add_argument('--stream', action='store_true', help='видео на http://robot.local:8000')
    ap.add_argument('--auto', action='store_true', help='без экрана, сразу авто-режим')
    ap.add_argument('--release', type=float, default=0, help='--auto: через N с класть трубочку и искать дальше')
    ap.add_argument('--color', action='append', help='цвет трубочек (можно несколько раз); по умолчанию — все')
    ap.add_argument('--vision', default=None,
                    help='модуль зрения (файл без .py в папке vision), см. vision_api_ver_13.py; '
                         'по умолчанию — "vision" из calib/data/auto.json, иначе vision_color_floor_ver_13')
    ap.add_argument('--grasp', choices=('taught', 'calc'), default=None,
                    help='taught — захват по обученной позе (G), calc — по расчёту (обратная кинематика); '
                         'по умолчанию — "grasp" из calib/data/auto.json, иначе taught')
    ap.add_argument('--no-vision', action='store_true', help='без камер (только ручной режим)')
    ap.add_argument('--no-pad', action='store_true', help='не искать пульт')
    ap.add_argument('--calib', default=CALIB_DIR, help='папка калибровок (по умолчанию calib/data/ в корне комплекса)')
    ap.add_argument('--no-journal', action='store_true', help='не вести CSV-журнал')
    ap.add_argument('--points', choices=('observe', 'watch', 'monitor', 'calibrate', 'teach', 'check', 'run'),
                    help='стационарный захват с фиксированным CH8, отдельно от миссии')
    ap.add_argument('--point-name', help='имя записываемой или проверяемой точки')
    ap.add_argument('--point-config', help='профиль ближней камеры для --points')
    ap.add_argument('--point-url', help='для observe адрес штатного наблюдателя, по умолчанию http://127.0.0.1:8000')
    ap.add_argument('--base-mark', action='store_true', help='CH11 механически зафиксирован на измеренной метке')
    ap.add_argument('--elbow-mounted', action='store_true',
                    help='подтверждаю установку сервы CH8 и проводку CH4/8/6 на AIN0/1/2')
    ap.add_argument('--seconds', type=float, help='длительность --points watch, monitor или observe')
    args = ap.parse_args()
    if args.points:
        if args.auto or args.sim or args.no_vision or args.grasp or args.vision or args.release:
            ap.error('--points работает отдельно от миссии и использует vision_color_floor_ver_13')
        if args.points == 'teach' and not args.point_name:
            ap.error('для обучения укажите --point-name')
        if args.points == 'observe' and any((args.port, args.stream, args.point_config, args.color, args.base_mark)):
            ap.error('observe только читает /vision.json. Допустимы --point-url, --seconds, --calib и --point-name')
        if args.points != 'observe' and args.point_url:
            ap.error('--point-url только для --points observe')
        if args.points not in ('watch', 'observe') and not args.port:
            ap.error('для POINT_GRASP укажите порт Uno явно')
        from point_station_ver_13 import run_points
        # Важно выйти до штатного открытия USB, команд ПИД, HOME и обработчика выхода.
        raise SystemExit(run_points(args, start_stream))
    if args.point_name or args.point_config or args.point_url or args.base_mark or args.elbow_mounted or args.seconds is not None:
        ap.error('для параметров точек укажите --points')

    world, vision, warnings = None, None, []
    try:
        from mission_ver_13 import load_auto_cfg
        _acfg = load_auto_cfg(args.calib)
    except Exception:
        _acfg = {}
    args.vision = args.vision or _acfg.get('vision') or 'vision_color_floor_ver_13'
    args.grasp = args.grasp or _acfg.get('grasp') or 'taught'
    if args.sim:
        try:
            from sim_ver_13 import open_sim
        except ModuleNotFoundError as e:
            if e.name != 'sim_ver_13':
                raise
            ap.error('В поставке нет sim_ver_13. Проверка без железа: python3 test/run_all_ver_13.py')
        world, ser, args.calib = open_sim(seed=args.seed)
        link = Link(ser)
    else:
        link = Link.open_real(args.port)
    params = send_pid(link, args.calib)
    odom_probe, _ = odom_from_calib(args.calib)
    vmax = params['max_tps'] * odom_probe.m_per_tick
    if not args.no_vision:
        try:
            from vision_api_ver_13 import load_vision
            vision = load_vision(args.vision, args.calib, args.color, sim=world)
            warnings += list(getattr(vision, 'warnings', []))[:2]
        except Exception as e:                       # нет камеры / нет библиотек — ручной режим работает
            print(f'Зрение недоступно ({type(e).__name__}: {e}). Авто-режим будет отключён.')
            warnings.append(f'зрение: {e}')
            time.sleep(2)
    auto = mission = None
    if vision:
        auto, w, mission = build_auto(vision, args.calib, args.grasp)
        warnings += w
    pad = None
    if not args.no_pad and not args.sim and not args.auto:
        from gamepad_ver_13 import Gamepad
        pad = Gamepad(args.calib).start()
    battery = Battery(args.calib)
    journal = None if args.no_journal else Journal(JOURNAL_DIR)
    robot = Robot(vision, auto, warnings, pad, vmax, mission, battery, journal, odom_probe.track,
                  feedback=ArmFeedback(args.calib))
    if mission is not None:
        print('Маршрут:', f'{len(mission.route["legs"])} отрезков из calib/data/route.json' if mission.route
              else 'нет calib/data/route.json — свободный поиск', '| размещение цели:', auto.place_mode)
    if journal is not None:
        print('Журнал:', journal.path)
    server = None
    try:
        if vision:
            vision.start()
        if auto:
            if world is not None and getattr(auto.grasp, 'kind', 'taught') == 'taught':
                from sim_ver_13 import sim_teach
                for message in sim_teach(world, auto.grasp, vision.near_cam, vision.detector):
                    print('Обучение (симуляция):', message)
            auto.start()
            auto.release_after = args.release
        if args.stream and vision:
            server = start_stream(robot)
            print('Видео: http://robot.local:8000')
        if args.auto:
            run_headless(robot, link, args.minutes, world)
        else:
            curses.wrapper(run, robot, link, args.sim)
    except KeyboardInterrupt:
        pass
    finally:                                         # безопасное завершение
        robot.mode = 'РУЧНОЙ'
        robot.vl = robot.vr = 0
        robot.rot_until = 0.0
        robot.arm[0] = robot.rot_stop
        return_home = robot.feedback.pose()[0] is not None and not (mission and mission.sub == 'Аварийный останов')
        robot.set_arm(HOME if return_home else robot.arm)
        t_end = time.monotonic() + 3
        while return_home and not robot.arm_arrived() and time.monotonic() < t_end:
            link.poll()
            robot.feedback.poll(link)
            if robot.feedback.pose()[0] is None:
                break
            robot.step_arm(1 / LOOP_HZ)
            link.send(0, 0, robot.arm)
            time.sleep(1 / LOOP_HZ)
        link.send(0, 0, robot.arm)
        if server:
            server.shutdown()
            server.server_close()
        if auto:
            auto.stop()
        if vision:
            vision.stop()
        if world is not None:
            print('Итог симуляции:', world.summary())
        if journal is not None:
            journal.event('программа завершена')
            journal.write(journal_row(robot, link), force=True)
            journal.close()
            print(f'Журнал: {journal.path} ({journal.rows} строк)')
        link.ser.close()
        print('Робот остановлен. ' + ('Исходная поза подтверждена.' if return_home and robot.arm_arrived()
                                     else 'Исходная поза не подтверждена.'))


if __name__ == '__main__':
    main()
