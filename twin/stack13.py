"""Штатная программа 13_3 поверх MuJoCo. Нет доступа к USB, GPIO или Pi Camera."""
import json
from concurrent.futures import ThreadPoolExecutor
import math
from pathlib import Path
import struct
import sys
import time

import cv2
import mujoco

from . import sonar13
from .geometry import load_geometry
from .mujoco_bridge import MuJoCoBridge
from .twin import load_model

MAIN = Path(__file__).resolve().parents[1] / 'sources/robot_ver_13_3/robot/main'
sys.path.insert(0, str(MAIN / 'robot_main_ver_13'))
import robot_main_ver_13 as app
import robot_common_ver_13 as protocol
from vision_color_floor_ver_13 import create_vision

PERIOD = 1.0 / protocol.LOOP_HZ


def build_bridge(variant, targets, bump=False, test=False):
    # Изменения локальны для этой сцены. Энкодер считает оба фронта канала А.
    model, geo = load_model(), load_geometry()
    p = model['params']
    p['wheel.d']['v'] = geo['shared']['wheel_d'] = protocol.WHEEL_D_M
    geo['shared']['wheel_d_note'] = '13_3'
    p['motor.ppr']['v'] = protocol.TICKS_PER_REV / (2 * p['motor.gear']['v'])
    if test:
        for sensor, side in zip(geo['sonars'], (0, 1, -1)):
            sensor.update(pos=[.178 if side else .164, .081*side, .044], yaw_deg=8*side)
    br = MuJoCoBridge(model, variant, contacts=True, sonars=test, targets=targets,
                        bump=bump, geometry=geo)
    if test:
        br.tw.battery.soc = .95  # charged pack at the start of the test
    return br


def i16(v):
    return min(32767, max(-32768, round(v)))


def counter(v):
    return (round(v) + 32768) % 65536 - 32768


class UnoPort:
    """Интерфейс pyserial в памяти. На вход Link идут кадры в формате 13_3."""
    def __init__(self, tw, battery, sensors=None):
        self.sensors = sensors
        self.ranges = [protocol.NO_ECHO] * 3
        self.slot = 0
        self.blocked = False
        self.tw, self.battery = tw, battery
        self.rx = bytearray()
        self.stops = {protocol.PAR_STOP_C: 15, protocol.PAR_STOP_S: 10}
        if sensors is not None:
            self.stops.update({protocol.PAR_ADS_MUX: 4, protocol.PAR_ADS_GAIN: 0})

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
            if self.blocked:
                vl, vr = min(vl,0), min(vr,0)
            pi = self.tw.pi
            pi.vl, pi.vr, pi.angles, pi.flags = vl, vr, angles, flags
        elif data[0] == protocol.PAR_START:
            _, key, value = struct.unpack('>BBh', data[:-1])
            if key not in self.stops:
                raise ValueError(f'13_3: неподдерживаемый параметр Uno {key}')
            self.stops[key] = value
        else:
            raise ValueError('13_3: неизвестная команда')
        return len(data)

    def packet(self, fmt, *values):
        body = struct.pack('>' + fmt, *values)
        self.rx.extend(body)
        self.rx.append(protocol.crc8(body))

    def ping(self, now):
        if now < self.slot * .033:
            return
        i = (0,1,0,2)[self.slot % 4]
        self.slot += 1
        mm = self.sensors.get(('sonar_c','sonar_l','sonar_r')[i], -1)
        self.ranges[i] = max(1, round(mm/10)) if 0 < mm < 4000 else protocol.NO_ECHO
        self.blocked = (self.ranges[0] < self.stops[protocol.PAR_STOP_C] or
                        min(self.ranges[1:]) < self.stops[protocol.PAR_STOP_S])
        if self.blocked:
            pi = self.tw.pi
            pi.vl, pi.vr = min(pi.vl,0), min(pi.vr,0)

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
        dist = [protocol.NO_SENSOR] * 3
        if self.sensors is not None:
            dist = self.ranges
            if self.blocked:
                status |= protocol.ST_OBSTACLE
            mux = self.stops[protocol.PAR_ADS_MUX]
            gain = self.stops[protocol.PAR_ADS_GAIN]
            volts = .6 + .02*tw.servos[mux-3].angle
            raw = i16(volts*32768/protocol.ADS_GAIN_FS[gain])
            self.packet('BhBBB', protocol.ADC_START, raw, 1, mux, gain)
            bad |= 0x60
        gyro = i16(tw.mpu.gz_dps * protocol.GYRO_LSB_PER_DPS)
        self.packet('BHHHhhhhhbbBBB', protocol.TLM_START_V5, *dist,
                    gyro, *sides, *speeds, *pwm, status, 3, 0)
        self.packet('B8hB', protocol.WHL_START, *map(counter, counts), *tps, bad)
        adc = min(1023., max(0., tw.c.v(tw.n_vbus) / self.battery.ratio))
        self.packet('BHBB', protocol.BAT_START, round(16 * adc),
                    self.stops[protocol.PAR_STOP_C], self.stops[protocol.PAR_STOP_S])


class LoadedArm(app.Robot):
    """Feed-forward only. Compare the measured shoulder with the original goal."""
    loaded = False
    correction = 0

    def step_arm(self, dt):
        goal = self.arm_target
        self.correction = 0
        if (self.loaded and self.mode == 'АВТО' and goal[1:3] == [90,90]
                and goal[3] == protocol.GRIP_CLOSED and self.mission.sub != 'Аварийный останов'):
            self.correction = -5
            self.arm_target = [goal[0],goal[1]+self.correction,*goal[2:]]
        try:
            super().step_arm(dt)
        finally:
            self.arm_target = goal


class ContactLink(protocol.Link):
    """Only for the separate MuJoCo experiment. Raw feedback remains unchanged."""
    def __init__(self, port, br, robot):
        super().__init__(port)
        self.br, self.robot = br, robot
        self.pads = {br.m.geom('jaw_'+side+'_geom').id for side in ('l','r')}
        self.bilateral = False
        self.since = None

    def state(self, arm, arrived):
        state = super().state(arm,arrived)
        br,robot = self.br,self.robot
        contacts = {}
        for c in br.d.contact:
            a,b = map(int,c.geom)
            if b in self.pads:
                a,b = b,a
            if a in self.pads and c.efc_address >= 0 and br.d.efc_force[c.efc_address] > 0:
                body = int(br.m.geom_bodyid[b])
                if body and br.m.body_dofnum[body] == 6:
                    contacts.setdefault(body,set()).add(a)
        self.bilateral = any(touched == self.pads for touched in contacts.values())
        robot.loaded = self.bilateral
        if not self.bilateral:
            self.since = None
        elif self.since is None:
            self.since = br.t
        normal = state.at_pose

        def at_pose(goal):
            from arm_feedback_ver_13 import TOLERANCE, CHANNELS
            if robot.auto.state != 'ЗАХВАТ' or goal[2] != robot.auto.grasp.calib.grip_closed:
                return normal(goal)
            return (len(arm)==4 and self.since is not None and br.t-self.since >= .15
                    and robot.arm[3] <= goal[2]+TOLERANCE
                    and arm[3] > goal[2] + TOLERANCE
                    and all(robot.feedback.samples[ch][0] >= robot.target_since for ch in CHANNELS)
                    and all(abs(v-g) <= TOLERANCE for v,g in zip(arm[1:3],goal[:2])))
        state.at_pose = at_pose
        return state


class Camera:
    """Рендер на отдельной копии позы. У контекста OpenGL один поток-владелец."""
    error = ''
    fps = 0.
    frame = None
    renderer = None
    jpeg = None
    count = 0

    def latest(self):
        return self.frame

    def capture(self, model, qpos, vision):
        if self.renderer is None:
            w, h = vision.size
            self.data = mujoco.MjData(model)
            self.renderer = mujoco.Renderer(model, height=h, width=w)
        self.data.qpos[:] = qpos
        mujoco.mj_forward(model, self.data)
        self.renderer.update_scene(self.data, camera='cam_near')
        bgr = cv2.cvtColor(self.renderer.render(), cv2.COLOR_RGB2BGR)
        now = time.monotonic()
        if self.frame:
            self.fps = 1 / max(.001, now - self.frame[0])
        self.frame = (now, bgr, bgr)
        result = vision.process()
        overlay = vision.images().get('near', bgr)
        ok, jpg = cv2.imencode('.jpg', cv2.resize(overlay, (480, 360)))
        self.jpeg = jpg.tobytes() if ok else None
        self.count += 1
        return protocol.Perception(result.t, result.near, None, result.image_change,
                                   False, self.fps, result.far, result.near_ok, result.far_ok)

    def close(self):
        if self.renderer is not None:
            self.renderer.close()
            self.renderer = None


class Stack13:
    def __init__(self, br, pre_m=.05, contact=False, compensate=False):
        if compensate and not contact:
            raise ValueError("Shoulder correction requires the contact test")
        self.compensate = compensate
        self.contact = contact
        if contact and not br.sonar_adr:
            raise ValueError("Contact test requires virtual sonars")
        self.profile = "sonar" if br.sonar_adr else "strict"
        self.pre_m = pre_m
        self.br = br
        self.test = bool(br.sonar_adr)
        if self.test:
            sonar13.install_clock()
        self.setup()

    @sonar13.timed
    def setup(self):
        br = self.br
        folder = str(sonar13.CALIB) if self.test else app.CALIB_DIR
        cfg = json.loads((Path(folder) / 'auto.json').read_text(encoding='utf-8'))
        if cfg['vision'] != 'vision_color_floor_ver_13' or cfg['grasp'] != 'taught':
            raise ValueError('Для профиля 13_3 ожидаются vision_color_floor_ver_13 и taught')
        self.vision = create_vision(folder)
        if self.test:
            sonar13.configure_camera(self.vision,br)
        self.cam = self.vision.cam = Camera()
        auto, warnings, mission = app.build_auto(self.vision, folder, cfg['grasp'])
        if mission is None:
            raise RuntimeError(' '.join(warnings))
        if self.test:
            sonar13.install_clock()  # auto and grasp are loaded lazily
            sonar13.approach(auto.grasp, self.pre_m)
            if self.contact:
                auto.grasp.calib.grip_closed = protocol.GRIP_CLOSED
        self.mission = mission
        mission.clock = lambda: br.t
        feedback = app.ArmFeedback(folder, clock=sonar13.clock.monotonic) if self.test else app.ArmFeedback(folder)
        battery = app.Battery(folder)
        robot_type = LoadedArm if self.compensate else app.Robot
        self.robot = robot_type(self.vision, auto, warnings, vmax_m_s=br.tw.P('v_max'),
                               mission=mission, battery=battery, track_m=auto.odom.track,
                               feedback=feedback)
        self.port = UnoPort(br.tw, battery, br.sonar_mm if self.test else None)
        self.link = ContactLink(self.port,br,self.robot) if self.contact else protocol.Link(self.port)
        self.pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix='PiCamera')
        self.frame_job = None
        self.next_tick = self.next_frame = 0.
        self.error = ''

    @property
    def manual(self):
        return self.robot.mode == 'РУЧНОЙ'

    @sonar13.timed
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

    def step(self, manual):
        br, r = self.br, self.robot
        if self.test:
            self.port.ping(br.t)
        if self.error or br.tw.pi.offline:
            br.tw.pi.vl = br.tw.pi.vr = 0
            manual.update(vl=0, vr=0)
            return
        if br.t + 1e-8 < self.next_tick:
            return
        self.tick(manual)

    @sonar13.timed
    def tick(self, manual):
        br, r = self.br, self.robot
        self.next_tick = br.t + PERIOD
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
            self.next_frame = br.t + .2
            self.frame_job = self.pool.submit(self.cam.capture, br.m, br.d.qpos.copy(), self.vision)
            if self.test:
                try:
                    perc = self.frame_job.result()
                    perc.t = sonar13.clock.monotonic()
                    for obj in perc.tubes:
                        obj.t = perc.t
                    r.auto.worker.perc = perc
                    self.cam.error = ''
                except Exception as exc:
                    self.cam.error = str(exc)
                    r.auto.worker.perc = protocol.Perception(0.)
                self.frame_job = None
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

    @sonar13.timed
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
        camera_error = self.cam.error or self.vision.error
        if camera_error:
            blockers.append('Камера: ' + camera_error)
        return dict(profile=self.profile, test=self.test, contact=self.contact, compensate=self.compensate,
                    correction=getattr(r,"correction",0), pre_mm=round(self.pre_m*1000), bilateral=getattr(link,"bilateral",False),
                    stage=r.auto.state, collected=m.collected(), distances=[link.dist, link.dist_l, link.dist_r], measured=r.feedback.pose()[0],
                    mode=r.mode, state='Ручное управление' if self.manual else m.sub,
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
        self.pool.submit(self.cam.close).result()
        self.pool.shutdown()
