# -*- coding: utf-8 -*-
"""Совместная симуляция: MuJoCo (механика) ↔ двойник (электрика и логика плат).

MuJoCo интегрирует движение шасси, колёс и манипулятора; двойник считает токи,
напряжения и логику плат. Обмен на каждом шаге MuJoCo:
  MuJoCo → двойник: угловые скорости колёс (противо-ЭДС), углы и скорости суставов
                    (положение сервоприводов и потенциометров), гироскоп, акселерометр;
  двойник → MuJoCo: моменты моторов k_t · i · передаточное число, целевые углы
                    сервоприводов по импульсам PCA9685.
"""
import math

from .geometry import angles_to_joints, joints_to_angles, load_geometry
from .mjcf import build_mjcf
from .twin import Twin, load_model

SERVO_ACT = ('servo_base', 'servo_lower', 'servo_middle', 'servo_gripper')


class MuJoCoBridge:
    def __init__(self, model=None, variant='v6', dt=0.0005, mj_dt=0.002, sonars=None, contacts=False, targets=(), bump=False,
                 geometry=None, grip_kp=400.0, stand=None, tyres='rigid', partitions=None, board_config=None):
        import mujoco
        self.mujoco = mujoco
        self.model = model if model is not None else load_model()
        self.geo = geometry if geometry is not None else load_geometry()
        self.variant = variant
        self.tw = Twin(self.model, variant, dt=dt, board_config=board_config)
        self.tw.external_mech = True
        self.contacts = contacts
        self.rangefinders = sonars == '13_3'
        self.n_targets = len(targets)
        self.m = mujoco.MjModel.from_xml_string(build_mjcf(
            self.geo, self.model, variant, sonars, contacts=contacts, targets=targets, bump=bump, grip_kp=grip_kp,
            stand=stand, tyres=tyres, partitions=partitions))
        self.d = mujoco.MjData(self.m)
        self.m.opt.timestep = mj_dt
        self.mj_dt = mj_dt
        self.sub = max(1, int(round(mj_dt / dt)))
        mujoco.mj_resetDataKeyframe(self.m, self.d, 0)
        mujoco.mj_forward(self.m, self.d)
        self._index()
        self.tyres = tyres
        self._tyre_sensors = None
        self.t = 0.0
        self.k = 0
        self.rec = {}
        self.rec_every = 1
        self.sonar_mm = {}
        self._servo_target = {}
        self.bus_min_step = None        # минимум напряжения первой линии 5 В за подшаги последнего шага
        self.servo_i_sum_step = 0.0     # максимум суммарного тока сервоприводов за подшаги последнего шага
        self.servo_i_peak_step = 0.0    # максимум тока одного сервопривода за подшаги последнего шага
        self._sync()

    def _index(self):
        mujoco, m = self.mujoco, self.m
        obj = mujoco.mjtObj
        jid = lambda n: mujoco.mj_name2id(m, obj.mjOBJ_JOINT, n)
        aid = lambda n: mujoco.mj_name2id(m, obj.mjOBJ_ACTUATOR, n)
        sid = lambda n: mujoco.mj_name2id(m, obj.mjOBJ_SENSOR, n)
        self.wheels = [{'motor': w['motor'], 'sigma': w['sigma'], 'dof': int(m.jnt_dofadr[jid(w['joint'])]),
                        'qpos': int(m.jnt_qposadr[jid(w['joint'])]), 'name': w['name']} for w in self.geo['wheels']]
        names = ('base_yaw', 'lower_joint', 'middle_joint', 'jaw_l', 'jaw_r')
        self.dof = {n: int(m.jnt_dofadr[jid(n)]) for n in names}
        self.qpos = {n: int(m.jnt_qposadr[jid(n)]) for n in names}
        self.suspension = {}
        for w in self.geo['wheels']:
            tag = w['motor'][1:]
            self.suspension[tag] = (int(m.joint('swing_' + tag).qposadr[0]),
                                    int(m.joint('shock_' + tag).qposadr[0]),
                                    m.body(w['name']).pos.copy())
        self.act = {n: aid(n) for n in SERVO_ACT}
        self.tendon = mujoco.mj_name2id(m, obj.mjOBJ_TENDON, 'grip')
        self.sens = {n: int(m.sensor_adr[sid(n)]) for n in ('gyro', 'accel', 'tip')}
        self.sonar_adr = {s['name']: int(m.sensor_adr[sid(s['name'])]) for s in self.geo['sonars'] if sid(s['name']) >= 0}
        a = self.geo['arm']
        self.stall = [a['base']['stall_nm'], a['link1']['stall_nm'], a['link2']['stall_nm'],
                      a['gripper']['stall_nm'] / a['gripper'].get('lever_m', 0.015)]
        self.targets = [mujoco.mj_name2id(m, obj.mjOBJ_BODY, 'target_%d' % i) for i in range(self.n_targets)]

    def jaw_gap(self):
        """Actual distance between the distal inner edges, independent of servo scaling."""
        g = self.geo['arm']['gripper']
        return max(0.0, sum(g['pivot_y'] * (1-math.cos(a)) + g['jaw_len'] * math.sin(a)
                            for a in (self.d.qpos[self.qpos[n]] for n in ('jaw_l', 'jaw_r'))))

    def tyre_state(self):
        if self._tyre_sensors is None:
            from .tyres import TyreSensors
            self._tyre_sensors = TyreSensors(self.m, self.geo['wheels'], self.tyres)
        return self._tyre_sensors.read(self)

    def suspension_state(self):
        """Перемещения относительно позы CAD. Плюс означает сжатие."""
        state = {}
        for tag, (i, j, offset) in self.suspension.items():
            angle = float(self.d.qpos[i])
            dz = abs(offset[1]) * math.sin(angle) + offset[2] * (math.cos(angle) - 1)
            state[tag] = dict(angle_deg=round(math.degrees(angle), 3),
                              travel_mm=round(float(dz) * 1000, 3),
                              compression_mm=round(-float(self.d.qpos[j]) * 1000, 3))
        return state

    def body_pos(self, name):
        """Положение тела (например, целевого объекта) в мировых координатах."""
        bid = self.mujoco.mj_name2id(self.m, self.mujoco.mjtObj.mjOBJ_BODY, name)
        return [float(v) for v in self.d.xpos[bid]]

    def body_vel(self, name):
        bid = self.mujoco.mj_name2id(self.m, self.mujoco.mjtObj.mjOBJ_BODY, name)
        return [float(v) for v in self.d.qvel[self.m.body_dofadr[bid]:self.m.body_dofadr[bid] + 3]]

    def _sync(self):
        """MuJoCo → двойник."""
        tw, d = self.tw, self.d
        gear = self.geo['shared']['gear']
        for w in self.wheels:
            tw.motors[w['motor']].omega = w['sigma'] * gear * d.qvel[w['dof']]
        yaw, q1, q2 = (d.qpos[self.qpos[n]] for n in ('base_yaw', 'lower_joint', 'middle_joint'))
        opening = d.ten_length[self.tendon]
        ang = joints_to_angles(self.geo, yaw, q1, q2, opening)
        speeds = [math.degrees(d.qvel[self.dof['base_yaw']]), math.degrees(d.qvel[self.dof['lower_joint']]),
                  math.degrees(d.qvel[self.dof['middle_joint']]), math.degrees(d.ten_velocity[self.tendon])]
        for k, s in enumerate(tw.servos):
            s.set_external(ang[k], speeds[k], abs(d.actuator_force[self.act[SERVO_ACT[k]]]) / self.stall[k])
        g = self.sens['gyro']
        tw.mpu.gz_dps = math.degrees(d.sensordata[g + 2])
        if getattr(self, 'motion', None):
            tw.mpu.gyro_dps = tuple(math.degrees(v) for v in d.sensordata[g:g+3])
        a = self.sens['accel']
        tw.mpu.accel_mg = tuple(d.sensordata[a + i] / 9.81 * 1000.0 for i in range(3))
        if getattr(self, 'motion', None):
            counts = [(-w.counts if inv else w.counts) for w, inv in zip(tw.wheels, tw.uno.enc_invert)]
            self.motion.sample(self.t, tw.mpu.accel_mg, tw.mpu.gyro_dps, counts)
        if self.rangefinders:
            # Луч может видеть руку. Период опроса и пороги задаёт виртуальный Uno 13_3.
            for name, adr in self.sonar_adr.items():
                self.sonar_mm[name] = d.sensordata[adr] * 1000.0
        elif self.sonar_adr:
            from .sonars import measure
            measure(self)
        tw.x, tw.y = float(d.qpos[0]), float(d.qpos[1])
        tw.psi = math.atan2(2.0 * (d.qpos[3] * d.qpos[6] + d.qpos[4] * d.qpos[5]),
                            1.0 - 2.0 * (d.qpos[5] ** 2 + d.qpos[6] ** 2))

    def _apply(self):
        """Двойник → MuJoCo."""
        tw, d = self.tw, self.d
        gear = self.geo['shared']['gear']
        ke = tw.P('motor.k_e')
        for w in self.wheels:
            d.qfrc_applied[w['dof']] = w['sigma'] * ke * tw.motors[w['motor']].i * gear
        target = [(s.pulse_ms - 0.5) / 2.0 * 180.0 for s in tw.servos]
        j = angles_to_joints(self.geo, target, tw.P('servo360.max_deg_s'))
        # Ограничиваем цель до расчёта скорости, чтобы привод не бил в механический упор.
        for key, link in (('q1', 'link1'), ('q2', 'link2')):
            lo, hi = self.geo['arm'][link]['range']
            j[key] = max(lo, min(hi, j[key]))
        # У серво 360° есть мёртвая зона вокруг «стопа» (≈ ±1,5°): без неё квантование ШИМ даёт ползучесть.
        yaw = 0.0 if abs(target[0] - self.geo['shared']['stop_deg']) < 1.5 else j['yaw_rate']
        d.ctrl[self.act['servo_base']] = math.radians(yaw)
        # целевые углы сервоприводов движутся к команде со скоростью не выше паспортной (600 °/с)
        slew = math.radians(tw.P('servo.slew_deg_s'))
        dt = self.mj_dt

        def approach(name, cur, tgt, vmax):
            # цель ведёт собственное состояние: оно движется к команде со скоростью не выше vmax,
            # даже если сам сустав удерживается трением или контактом
            s = self._servo_target.get(name, cur)
            s += max(-vmax * dt, min(vmax * dt, 10.0 * (tgt - s) * dt))
            self._servo_target[name] = s
            return s

        d.ctrl[self.act['servo_lower']] = approach('lower', float(d.qpos[self.qpos['lower_joint']]), j['q1'], slew)
        d.ctrl[self.act['servo_middle']] = approach('middle', float(d.qpos[self.qpos['middle_joint']]), j['q2'], slew)
        d.ctrl[self.act['servo_gripper']] = approach('gripper', float(d.ten_length[self.tendon]), j['opening'],
                                                    slew * self.geo['arm']['gripper']['open_max'] / math.pi)

    def step(self):
        self._sync()
        vmin, isum, ipeak = None, 0.0, 0.0
        for _ in range(self.sub):
            self.tw.step()
            v = self.tw.c.v(self.tw.lines[0])
            cur = [s.current for s in self.tw.servos]
            vmin = v if vmin is None else min(vmin, v)
            isum = max(isum, sum(cur))
            ipeak = max(ipeak, max(cur))
        self.bus_min_step, self.servo_i_sum_step, self.servo_i_peak_step = vmin, isum, ipeak
        self._apply()
        self.mujoco.mj_step(self.m, self.d)
        self.k += 1
        self.t = self.k * self.mj_dt

    def run(self, t_end, scenario=None, rec_every=1):
        self.rec_every = rec_every
        self.rec = {}
        while self.t < t_end - 1e-12:
            if scenario is not None:
                scenario(self, self.t)
            self.step()
            if self.k % rec_every == 0:
                self.record()
        return self.summary()

    def record(self):
        tw, d = self.tw, self.d
        tw.rec_every = 1
        tw.record()
        self.rec = tw.rec

        def put(key, val):
            self.rec.setdefault(key, []).append(val)

        put('mj_x', float(d.qpos[0]))
        put('mj_y', float(d.qpos[1]))
        put('mj_yaw', math.degrees(tw.psi))
        put('mj_ncon', int(d.ncon))
        put('mj_yaw_joint', math.degrees(d.qpos[self.qpos['base_yaw']]))
        put('mj_q1', math.degrees(d.qpos[self.qpos['lower_joint']]))
        put('mj_q2', math.degrees(d.qpos[self.qpos['middle_joint']]))
        put('mj_opening', self.jaw_gap())
        for tag, fields in self.suspension_state().items():
            for name, value in fields.items():
                put('mj_' + tag + '_' + name, value)
        for w in self.wheels:
            put('mj_wheel_' + w['name'], float(d.qvel[w['dof']]))

    def summary(self):
        s = self.tw.summary()
        d = self.d
        s['mujoco'] = {
            'x': round(float(d.qpos[0]), 4), 'y': round(float(d.qpos[1]), 4), 'yaw_deg': round(math.degrees(self.tw.psi), 2),
            'z': round(float(d.qpos[2]), 5), 'contacts': int(d.ncon),
            'suspension': self.suspension_state(),
            'wheel_qvel': [round(float(d.qvel[w['dof']]), 3) for w in self.wheels],
            'arm_deg': [round(math.degrees(d.qpos[self.qpos[n]]), 2) for n in ('base_yaw', 'lower_joint', 'middle_joint')],
            'opening_m': round(self.jaw_gap(), 4),
            'tip': [round(float(v), 4) for v in d.sensordata[self.sens['tip']:self.sens['tip'] + 3]],
        }
        if self.sonar_mm:
            s['sonar_mm'] = {k: round(float(v), 1) for k, v in self.sonar_mm.items()}
        return s
