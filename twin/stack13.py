"""Штатная программа 13_3 поверх MuJoCo. Нет доступа к USB, GPIO или Pi Camera."""
import copy
import json
from concurrent.futures import ThreadPoolExecutor
from contextlib import contextmanager
from contextvars import ContextVar, copy_context
from functools import wraps
from types import FunctionType, MethodType
import math
from pathlib import Path
import struct
import sys
import time

import cv2
import mujoco

from .geometry import load_geometry
from .mujoco_bridge import MuJoCoBridge
from .twin import load_model

MAIN = Path(__file__).resolve().parents[1] / 'sources/robot_ver_13_3/robot/main'
sys.path.insert(0, str(MAIN / 'robot_main_ver_13'))
import robot_main_ver_13 as app
import robot_common_ver_13 as protocol
from vision_color_floor_ver_13 import create_vision

PERIOD = 1.0 / protocol.LOOP_HZ
# В двойнике на AIN0 сидит потенциометр основания, на AIN1…AIN3 — нижний, средний и захват.
# В комплексе 13_3 каналы руки CH4, CH8, CH6 подключены к AIN0, AIN1, AIN2.
ADS_CH = {4: 1, 5: 2, 6: 3}


def build_bridge(variant, targets, bump=False, cameras=None, parts=None, grip_kp=400.0, sonars=False):
    # Изменения локальны для этой сцены. Энкодер считает оба фронта канала А.
    model, geo = load_model(), load_geometry()
    p = model['params']
    p['wheel.d']['v'] = geo['shared']['wheel_d'] = protocol.WHEEL_D_M
    geo['shared']['wheel_d_note'] = '13_3'
    p['motor.ppr']['v'] = protocol.TICKS_PER_REV / (2 * p['motor.gear']['v'])
    if cameras or parts:                  # профиль симуляции: другое размещение камер и их корпусов
        geo = copy.deepcopy(geo)
        if cameras:
            geo['cameras'] = cameras
        for name, pos in (parts or {}).items():
            next(part for part in geo['parts'] if part['name'] == name)['pos'] = pos
    if sonars == '13_3':
        # Штатная проводка испытательной сцены Test, отдельно от полигона HC-SR04.
        for sensor, side in zip(geo['sonars'], (0, 1, -1)):
            sensor.update(pos=[.178 if side else .164, .081 * side, .044], yaw_deg=8 * side)
    bridge = MuJoCoBridge(model, variant, contacts=True, sonars=sonars, targets=targets,
                          bump=bump, geometry=geo, grip_kp=grip_kp)
    if sonars == '13_3':
        bridge.tw.battery.soc = .95
    return bridge


_clock = ContextVar('pi13_clock', default=time.monotonic)


class _PiTime:
    """Программы Pi видят время текущего стека только в пределах его вызова."""
    def monotonic(self):
        return _clock.get()()

    def __getattr__(self, name):
        return getattr(time, name)


def install_clock():
    for name, module in list(sys.modules.items()):
        if name.endswith('_ver_13') and getattr(module, 'time', None) is time:
            module.time = _PiTime()


def timed(fn):
    @wraps(fn)
    def call(self, *args, **kwargs):
        with self.clock_context():
            return fn(self, *args, **kwargs)
    return call


def _configure_grasp(grasp, pre_m, tol, tol_x):
    # Своя копия параметров у двух методов этой миссии. Исходники Pi и соседние
    # экземпляры контроллера сохраняют штатные PRE_M и TOL_X/Z.
    for method, params in [('plan', {'PRE_M': pre_m}),
                           ('_fine', {'TOL_X': tol_x if tol_x is not None else tol, 'TOL_Z': tol})]:
        overrides = {k: v for k, v in params.items() if v is not None}
        if overrides:
            original = getattr(grasp, method).__func__
            scope = dict(original.__globals__, **overrides)
            fn = FunctionType(original.__code__, scope, method, original.__defaults__, original.__closure__)
            setattr(grasp, method, MethodType(fn, grasp))


def i16(v):
    return min(32767, max(-32768, round(v)))


def counter(v):
    return (round(v) + 32768) % 65536 - 32768


class UnoPort:
    """Интерфейс pyserial в памяти. На вход Link идут кадры в формате 13_3."""
    def __init__(self, tw, battery):
        self.tw, self.battery = tw, battery
        self.ads_channels = ADS_CH.copy()
        self.rx = bytearray()
        self.stops = {protocol.PAR_STOP_C: 15, protocol.PAR_STOP_S: 10}
        self.ads_mux, self.ads_gain = 4, 1

    @property
    def in_waiting(self):
        return len(self.rx)

    def read(self, n):
        data = bytes(self.rx[:n])
        del self.rx[:n]
        return data

    def write(self, data):
        if not data or protocol.crc8(data[:-1]) != data[-1]:
            raise ValueError('13_3: неверный CRC')
        if data[0] == protocol.CMD_START:
            _, vl, vr, *angles, flags = struct.unpack('<BbbBBBBB', data[:-1])
            pi = self.tw.pi
            pi.vl, pi.vr, pi.angles, pi.flags = vl, vr, angles, flags
        elif data[0] == protocol.PAR_START:
            _, key, value = struct.unpack('>BBh', data[:-1])
            if key == protocol.PAR_ADS_MUX:
                self.ads_mux = value
            elif key == protocol.PAR_ADS_GAIN:
                self.ads_gain = value
            elif key in self.stops:
                self.stops[key] = value
            else:
                raise ValueError(f'13_3: неподдерживаемый параметр Uno {key}')
        else:
            raise ValueError('13_3: неизвестная команда')
        return len(data)

    def packet(self, fmt, *values):
        body = struct.pack('>' + fmt, *values)
        self.rx.extend(body)
        self.rx.append(protocol.crc8(body))

    def _sonars(self, status, bad):
        return (protocol.NO_SENSOR,) * 3, status, bad

    def measure(self):
        tw, u = self.tw, self.tw.uno
        # Uno двойника уже учитывает инверсию правых энкодеров. ПЛ, ПП, ЗЛ, ЗП.
        counts = u.enc_count
        mpt = math.pi * protocol.WHEEL_D_M / protocol.TICKS_PER_REV
        tps = [i16(v / mpt) for v in getattr(u, '_wheel_v', [0.] * 4)]
        sides = [counter((counts[i] + counts[i+2]) / 2) for i in (0, 1)]
        speeds = [i16(v / mpt) for v in u.v_meas]
        pwm = [round(100 * o['u'] / tw.P('pid.out_max')) for o in u.out]
        bad = sum(1 << i for i, ok in enumerate(u.enc_ok) if not ok)
        status = protocol.ST_NO_CMD if u.status() & 1 else 0
        if bad:
            status |= protocol.ST_STALL
        gyro = i16(tw.mpu.gz_dps * protocol.GYRO_LSB_PER_DPS)
        dist, status, bad = self._sonars(status, bad)
        self.packet('BHHHhhhhhbbBBB', protocol.TLM_START_V5, *dist,
                    gyro, *sides, *speeds, *pwm, status, 3, 0)
        self.packet('B8hB', protocol.WHL_START, *map(counter, counts), *tps, bad)
        adc = min(1023., max(0., tw.c.v(tw.n_vbus) / self.battery.ratio))
        self.packet('BHBB', protocol.BAT_START, round(16 * adc),
                    self.stops[protocol.PAR_STOP_C], self.stops[protocol.PAR_STOP_S])
        self._adc()

    def _adc(self):
        tw = self.tw
        if tw.adc is not None:
            # Показания ADS1115 — из модели потенциометров двойника (вариант ont), а не из углов MuJoCo.
            ch = self.ads_channels.get(self.ads_mux)
            raw = int(round(tw.adc.vin[ch] / 6.144 * 32768)) if ch is not None else 0
            self.packet('BhBBB', protocol.ADC_START, raw, 1 if ch is not None else 0, self.ads_mux, self.ads_gain)


class _Source:
    """Кадр для одного модуля зрения."""

    def __init__(self, cam, key):
        self.cam, self.key = cam, key

    def latest(self):
        return self.cam.frames.get(self.key)

    def start(self):
        pass

    def stop(self):
        pass


def _same_tube(a, b):
    """Одна и та же трубка с двух камер: у кольца перекрываются точки-кандидаты, у прямой — точки рядом."""
    ca, cb = getattr(a, 'cands', None), getattr(b, 'cands', None)
    if not ca or not cb:
        return math.hypot(a.x - b.x, a.z - b.z) < 0.08
    return any(math.hypot(p[0] - q[0], p[1] - q[1]) < 0.035 for p in ca for q in cb)


class Camera:
    """Кадры с камер комплекса. Рендер на отдельной копии позы: у контекста OpenGL один поток-владелец.

    vision — модуль зрения ближней камеры, far — дальней (None, если дальней камеры нет).
    Для обратной совместимости модуль зрения можно передать в capture().
    """

    def __init__(self, vision=None, far=None, clock=None, name='cam_near', far_name='cam_far'):
        self.vision, self.far = vision, far
        self.name, self.far_name = name, far_name
        self.clock = clock or time.monotonic
        self.error, self.fps, self.jpeg, self.count = '', 0., None, 0
        self.mocap_pos = None
        self.frames, self.renderers, self.data, self.last = {}, {}, {}, None

    def latest(self):
        return self.frames.get('near')

    @property
    def frame(self):
        return self.frames.get('near')

    def _render(self, model, qpos, name, size):
        # У каждой камеры свои данные и свой контекст OpenGL; работают в одном потоке-владельце.
        if name not in self.renderers:
            self.renderers[name] = mujoco.Renderer(model, height=size[1], width=size[0])
            self.data[name] = mujoco.MjData(model)
        data = self.data[name]
        data.qpos[:] = qpos
        if self.mocap_pos is not None:
            data.mocap_pos[:] = self.mocap_pos
        mujoco.mj_forward(model, data)
        self.renderers[name].update_scene(data, camera=name)
        return cv2.cvtColor(self.renderers[name].render(), cv2.COLOR_RGB2BGR)

    def near(self, model, qpos, vision=None):
        """Кадр ближней камеры → результат её модуля зрения (None — кадр не новее прежнего)."""
        vis = vision or self.vision
        now = self.clock()
        bgr = self._render(model, qpos, self.name, vis.size)
        if self.frame:
            self.fps = 1 / max(.001, now - self.frame[0])
        self.frames['near'] = (now, bgr, bgr)
        result = vis.process()
        if result is not None:
            overlay = vis.images().get('near', bgr)
            ok, jpg = cv2.imencode('.jpg', cv2.resize(overlay, (480, 360)))
            self.jpeg = jpg.tobytes() if ok else None
            self.count += 1
        return result

    def distant(self, model, qpos):
        """Кадр дальней камеры → результат её модуля зрения."""
        bgr = self._render(model, qpos, self.far_name, self.far.size)
        self.frames['far'] = (self.clock(), bgr, bgr)
        return self.far.process()

    def merge(self, near, far):
        """Наблюдения двух камер → восприятие для комплекса.

        Контроллер захвата работает только по списку ближней камеры, поэтому в него попадают
        трубки с обеих камер. Дальняя ведёт трубку, пока та целиком в её кадре: у ближней камеры
        в это время виден только конец трубки, и ось по нему не определить. Ближняя берёт трубки,
        которых дальняя уже не видит (ближе 8 см от переднего края).
        """
        tubes, far_obs = list(near.near), list(far.near) if far is not None else []
        if self.far is not None:
            # У дальней камеры трубка уезжает из кадра нижним краем: контактная точка при этом —
            # край кадра, а не конец трубки.
            whole = [o for o in far_obs if o.px[1] < self.far.size[1] - 4]
            near_only = []
            for n in tubes:
                twin = next((o for o in whole if o.color == n.color and _same_tube(o, n)), None)
                if twin is None:
                    near_only.append(n)
                elif getattr(n, 'curved', False):
                    # Кольцо обе камеры видят по частям: ближняя камера точнее, её точки-кандидаты главные,
                    # дальняя дополняет те части кольца, которых ближняя не видит.
                    known = list(getattr(n, 'cands', []))
                    for c in getattr(twin, 'cands', []):
                        if all(math.hypot(c[0] - k[0], c[1] - k[1]) > 0.015 for k in known):
                            known.append(c)
                    n.cands = known
                    if known:                       # точка захвата — лучшая по объединённым кандидатам
                        top = max(known, key=lambda c: c[3])
                        n.x, n.z, n.phi = top[0], top[1], top[2]
                    whole[whole.index(twin)] = n    # в списке остаётся наблюдение ближней камеры
            tubes = whole + near_only
            tubes.sort(key=lambda o: o.dist)
        self.last = protocol.Perception(near.t, tubes, None, near.image_change, False, self.fps, far_obs,
                                        near.near_ok, bool(far is not None and far.near_ok))
        return self.last

    def capture(self, model, qpos, vision=None):
        """Обе камеры подряд, в одном потоке → восприятие (для одиночного запуска и обучения)."""
        near = self.near(model, qpos, vision)
        if near is None:                                # кадр не новее прежнего — отдаём прошлое восприятие
            return self.last
        return self.merge(near, self.distant(model, qpos) if self.far is not None else None)

    def close(self, name=None):
        for key in ([name] if name else list(self.renderers)):
            self.renderers.pop(key).close()
            self.data.pop(key, None)


class Stack13:
    test = False
    profile = 'strict'

    clock_offset = 0.
    robot_type = app.Robot
    vision_type = staticmethod(create_vision)

    def __init__(self, br, folder=None, config=None, pre_m=None, far_folder=None, far_config=None,
                 sim_clock=False, frame_period=0.2, tol=None, tol_x=None, sync_frames=False):
        """far_config — конфигурация детектора дальней камеры (None — дальней камеры нет);
        sim_clock — таймеры комплекса считать по времени симуляции;
        frame_period — период кадров камер, с (у комплекса зрение работает не чаще 10 Гц);
        sync_frames — снимать и обрабатывать кадр в том же шаге (без задержки в очереди)."""
        self.br = br
        self.frame_period = frame_period
        self.sync_frames = sync_frames
        folder = folder or app.CALIB_DIR
        self.clock = (lambda: br.t + self.clock_offset) if sim_clock else time.monotonic
        if sim_clock:
            install_clock()
        self._setup(folder, config, pre_m, far_folder, far_config, sim_clock, tol, tol_x)

    @contextmanager
    def clock_context(self):
        """Сменить часы также для прямого вызова функций Pi вне команд и тиков."""
        token = _clock.set(self.clock)
        try:
            yield
        finally:
            _clock.reset(token)

    @timed
    def _setup(self, folder, config, pre_m, far_folder, far_config, sim_clock, tol, tol_x):
        br = self.br
        cfg = json.loads((Path(folder) / 'auto.json').read_text(encoding='utf-8'))
        if cfg['vision'] != 'vision_color_floor_ver_13' or cfg['grasp'] != 'taught':
            raise ValueError('Для профиля 13_3 ожидаются vision_color_floor_ver_13 и taught')
        self.vision = self.vision_type(folder, config=config)
        self.vision_far = create_vision(far_folder or folder, config=far_config) if far_config else None
        self.cam = Camera(self.vision, self.vision_far, clock=self.clock)
        self.vision.cam = self.cam
        if self.vision_far is not None:
            self.vision_far.cam = _Source(self.cam, 'far')
        auto, warnings, mission = app.build_auto(self.vision, folder, cfg['grasp'])
        if mission is None:
            raise RuntimeError(' '.join(warnings))
        self.mission = mission
        mission.clock = lambda: br.t
        if sim_clock:
            install_clock()  # авто и захват загружаются в build_auto
            if auto.nav is not None:
                auto.nav.clock = self.clock
        battery = app.Battery(folder)
        _configure_grasp(auto.grasp, pre_m, tol, tol_x)
        self.robot = self.robot_type(self.vision, auto, warnings, vmax_m_s=br.tw.P('v_max'),
                                     mission=mission, battery=battery, track_m=auto.odom.track,
                                     feedback=app.ArmFeedback(folder, clock=self.clock))
        self.port, self.link = self._make_link(battery)
        self.pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix='PiCamera')
        self.frame_job = None
        self.next_tick = self.next_frame = 0.
        self.error = ''

    def _make_link(self, battery):
        port = UnoPort(self.br.tw, battery)
        return port, protocol.Link(port)

    @property
    def manual(self):
        return self.robot.mode == 'РУЧНОЙ'

    @timed
    def command(self, name):
        r = self.robot
        r.vl = r.vr = 0
        r.rot_until = 0.
        r.set_arm(r.arm)
        if name == 'start':
            r.set_mode('АВТО')
            self.mission.command('start')
        elif name == 'manual':
            r.set_mode('РУЧНОЙ')
        elif name == 'stop' and not self.manual:
            response = self.mission.command('stop')
            if self.mission.sub == 'Ожидание':
                self.mission.msg = response
        self.br.tw.pi.vl = self.br.tw.pi.vr = 0

    @timed
    def step(self, manual):
        br, r = self.br, self.robot
        if self.error or br.tw.pi.offline:
            br.tw.pi.vl = br.tw.pi.vr = 0
            manual.update(vl=0, vr=0)
            return
        if br.t + 1e-8 < self.next_tick:
            return
        self.next_tick = br.t + PERIOD
        if self.sync_frames:
            if br.t + 1e-8 >= self.next_frame:
                self.next_frame = br.t + self.frame_period
                try:
                    r.auto.worker.perc = self.cam.capture(br.m, br.d.qpos.copy(), self.vision)
                    self.cam.error = ''
                except Exception as exc:
                    self.cam.error = str(exc)
                    self.cam.jpeg = None
                    r.auto.worker.perc = protocol.Perception(0.)
        else:
            if self.frame_job is not None and self.frame_job.done():
                try:
                    r.auto.worker.perc = self.frame_job.result()
                    self.cam.error = ''
                except Exception as exc:
                    self.cam.error = str(exc)
                    self.cam.jpeg = None
                    r.auto.worker.perc = protocol.Perception(0.)
                self.frame_job = None
            if self.frame_job is None and br.t + 1e-8 >= self.next_frame:
                self.next_frame = br.t + self.frame_period
                self.frame_job = self.pool.submit(copy_context().run, self.cam.capture, br.m, br.d.qpos.copy(), self.vision)
        try:
            if self.manual:
                r.vl, r.vr = manual['vl'], manual['vr']
                r.set_arm(manual['th'])
                direction = manual['th'][0] - r.rot_stop
                if direction:
                    r.rotate(1 if direction > 0 else -1, hold=PERIOD)
                manual['th'] = list(r.arm_target)
            self.port.measure()
            app.tick(r, self.link, PERIOD)
        except Exception as exc:
            self.error = f'{type(exc).__name__}: {exc}'
            br.tw.pi.vl = br.tw.pi.vr = 0
            br.tw.pi.angles[0] = r.rot_stop

    @timed
    def status(self):
        r, link, m = self.robot, self.link, self.mission
        perc = r.auto.perception()
        observed = [dict(color=o.color, distance_cm=round(100 * o.dist, 1)) for o in perc.tubes]
        blockers = []
        _, reason = r.feedback.pose()
        if reason:
            blockers.append(reason)
        if not r.auto.grasp.calib.ok:
            blockers.append('Не обучена точка захвата (grasp_calib.json)')
        if m.cfg['require_sonars'] and not link.sonars_on:
            blockers.append('Сонары отключены в прошивке')
        camera_error = self.cam.error or self.vision.error or (self.vision_far.error if self.vision_far else '')
        if camera_error:
            blockers.append('Камера: ' + camera_error)
        return dict(profile=self.profile, test=self.test, mode=r.mode, state='Ручное управление' if self.manual else m.sub,
                    message='' if self.manual else m.msg, pending=bool(m.pending_start and not self.manual),
                    error=self.error, blockers=blockers, warnings=r.warnings + self.vision.warnings,
                    frames=link.frames, ticks=link.wheel_cnt.copy(), tps=link.wheel_tps.copy(),
                    gyro=round(link.gz / protocol.GYRO_LSB_PER_DPS, 2), battery=r.battery.volts,
                    diameter_mm=round(protocol.WHEEL_D_M * 1000), ticks_per_rev=protocol.TICKS_PER_REV,
                    sonars=link.sonars_on if link.wheels_ok else None, ads=link.ads_ok,
                    camera=self.cam.count, targets=len(observed), observed=observed, near_ok=perc.near_ok,
                    arm=list(r.arm),
                    limits=protocol.LIMITS, home=protocol.HOME, grip=[protocol.GRIP_OPEN, protocol.GRIP_CLOSED])

    def close(self):
        if self.sync_frames:
            self.cam.close()
        else:
            self.pool.submit(self.cam.close).result()
        self.pool.shutdown()
