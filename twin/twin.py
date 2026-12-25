# -*- coding: utf-8 -*-
"""Сборка цифрового двойника из модели и совместное моделирование цепи и логики плат."""
import json
import math
import os
from dataclasses import replace
from .circuit import Circuit, Resistor, ISource, Capacitor
from .devices import Battery, Bms, Fuse, Switch, BuckAvg, HBridgeAvg, DCMotor, Servo, Thermal
from .logic import SerialLink, I2CBus, PCA9685, MPU6050, ADS1115, Uno, Pi
from .boards import Boards, WallSupply

DEFAULT_MODEL = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'model', 'robot_model.json')


def load_model(path=DEFAULT_MODEL):
    with open(path, encoding='utf-8') as f:
        return json.load(f)


class Twin:
    """Электрическая цепь, платы и приводы одного варианта модели (v6 или ont)."""

    def __init__(self, model, variant='v6', dt=0.0005, soc0=0.5, *, board_config=None):
        self.model, self.variant, self.dt = model, variant, dt
        # Opt in explicitly so archived mechanical trials keep their load profile.
        self.boards = Boards(model, board_config) if board_config is not None else None
        self.mains = bool(self.boards and board_config.mains)
        if self.mains and variant != 'ont':
            raise ValueError('Separate adapters require the split ont wiring')
        P = self.P = lambda name: model['params'][name]['v']
        nets = model['nets'][variant]
        devs = set(model['variants'][variant]['devices'])
        idx = {pin: net for net, pins in nets.items() for pin in pins}

        def net(pin):
            if pin not in idx:
                raise KeyError('вывод не подключён в варианте %s: %s' % (variant, pin))
            return idx[pin]
        self.net = net
        c = self.c = Circuit()
        amb = P('ambient.c')

        # --- батарея и плата защиты
        self.n_vbus = c.node(net('bms|b|P+'))
        n_vbatn = c.node(net('bat|b|−'))
        self.battery = c.add(Battery('bat', self.n_vbus, n_vbatn, P('battery.cells'), P('battery.capacity_ah'),
                                     P('battery.r_int'), soc0))
        self.bms = c.add(Bms('bms', n_vbatn, 0, P('bms.r_on'), P('battery.v_min'), self.battery))

        # --- линия двигателей: предохранитель и выключатель (только ont)
        n_vmot = self.n_vbus
        self.fuse = self.switch = None
        if 'fuse_mot' in devs:
            n_f = c.node(net('fuse_mot|x|B'))
            self.fuse = c.add(Fuse('fuse_mot', self.n_vbus, n_f, P('fuse.r'), P('fuse.i_nom'), P('fuse.i2t')))
            n_s = c.node(net('sw_mot|x|B'))
            self.switch = c.add(Switch('sw_mot', n_f, n_s, P('switch.r_on')))
            if self.mains:
                self.switch.set(False)
            n_vmot = n_s

        # --- понижающие преобразователи
        spec = [('buck', 'buck|r|OUT+')]
        if 'buck_servo' in devs:
            spec += [('buck_servo', 'buck_servo|x|OUT+'), ('buck_sens', 'buck_sens|x|OUT+')]
        self.bucks = []
        for name, pin in spec:
            if self.mains:
                if name == 'buck_sens':
                    # Assumption for the unsurveyed sensor rail. Keep its current
                    # off the computer adapter and do not invent a third supply.
                    c.add(Resistor('sensor_feed', c.node(net('buck_servo|x|OUT+')), c.node(net(pin)), .05))
                    continue
                cfg = board_config
                args = ((cfg.adapter_v, cfg.adapter_r, cfg.adapter_limit_a) if name == 'buck'
                        else (cfg.arm_v, cfg.arm_r, cfg.arm_limit_a))
                b = c.add(WallSupply(name, c.node(net(pin)), *args))
            else:
                b = c.add(BuckAvg(name, self.n_vbus, c.node(net(pin)), P('buck.v_out'), P('buck.r_out'), P('buck.eta'),
                                  P('buck.i_q'), P('buck.i_limit')))
            b.thermal = Thermal(P('buck.r_th'), P('buck.c_th'), amb)
            b.line = net(pin)
            self.bucks.append(b)
        self.lines = sorted({b.line for b in self.bucks})
        if self.mains:
            self.arm_extra = c.add(ISource('arm_extra', self.bucks[1].vout, 0, 0.))

        # --- Pi, USB-кабель, Uno, энкодеры
        n_pi_in = c.node(net('pi|t|µUSB 5V'))
        self.inlet = c.add(Resistor('pi_in', n_pi_in, c.node('PI_5V'), P('pi.r_in')))
        self.pi_current = P('pi.i_typ')
        self.brownout_v = 4.5
        self.pi_brownout = False
        self.pi_brownout_ever = False
        self.pi_off_until = -1.0
        self.pi_load = c.add(ISource('pi', c.node('PI_5V'), 0, self.pi_current))
        self.camera_load = c.add(ISource('webcam', c.node('PI_5V'), 0, P('webcam.i')))
        self.aux_load = c.add(ISource('rx', c.node('PI_5V'), 0, P('rx.i')))
        self.n_5vu = c.node(net('uno|l|5V'))
        n_usb = c.node('UNO_USB')
        self.usb_cable = c.add(Resistor('usb_cable', c.node('PI_5V'), n_usb, P('usb.cable_r')))
        c.add(Resistor('uno_polyfuse', n_usb, self.n_5vu, P('uno.polyfuse_r')))
        self.uno_load = c.add(ISource('uno', self.n_5vu, 0, P('uno.i')))
        n_enc = c.node(net('mlf|t|VCC'))
        for m in ('mlf', 'mrf', 'mlr', 'mrr'):
            c.add(ISource('enc_' + m, n_enc, 0, P('encoder.i')))

        # --- логика 5 В: PCA9685, MPU-6050
        c.add(ISource('pca_logic', c.node(net('pca|l|VCC')), 0, P('pca9685.i_logic')))
        c.add(ISource('mpu', c.node(net('mpu|r|VCC')), 0, P('mpu6050.i')))

        # --- сервоприводы и конденсатор на V+
        self.servos = []
        for k, (sid, ch) in enumerate((('sv0', 11), ('sv1', 4), ('sv2', 8), ('sv3', 6))):
            s = Servo(sid, P, continuous=(k == 0))
            s.load = c.add(ISource('servo_' + sid, c.node(net('pca|b|V+·%d' % ch)), 0, s.current))
            self.servos.append(s)
        self.cap = c.add(Capacitor('c_vplus', c.node(net('pca|l|V+ клемма +')), 0, P('cap.pca_vplus'), P('cap.esr')))

        # --- драйвер и моторы
        self.bridges = [
            c.add(HBridgeAvg('m1', n_vmot, c.node(net('drv|r|M1+')), c.node(net('drv|r|M1−')),
                             P('hbridge.v_ce0'), P('hbridge.r_ce'), P('hbridge.v_f'), P('hbridge.i_k'))),
            c.add(HBridgeAvg('m2', n_vmot, c.node(net('drv|r|M2+')), c.node(net('drv|r|M2−')),
                             P('hbridge.v_ce0'), P('hbridge.r_ce'), P('hbridge.v_f'), P('hbridge.i_k'))),
        ]
        self.driver_thermal = Thermal(P('hbridge.r_th'), P('hbridge.c_th'), amb)
        # Мостовая часть не имеет связи с землёй по общему режиму: привязка через 1 МОм (на токи не влияет)
        for k in (1, 2):
            c.add(Resistor('bleed_m%d' % k, c.node(net('drv|r|M%d−' % k)), 0, 1e6))
        mass, d, g = P('chassis.mass'), P('wheel.d'), P('motor.gear')
        j_extra = (mass / 4.0) * (d / 2.0) ** 2 / g ** 2
        tau_roll = P('chassis.mu_roll') * (mass * 9.81 / 4.0) * (d / 2.0) / g
        self.motors = {}
        for name, pp, pn, sigma in (('mlf', 'drv|r|M1+', 'drv|r|M1−', 1.0), ('mlr', 'drv|r|M1+', 'drv|r|M1−', 1.0),
                                    ('mrf', 'drv|r|M2+', 'drv|r|M2−', -1.0), ('mrr', 'drv|r|M2+', 'drv|r|M2−', -1.0)):
            self.motors[name] = DCMotor(name, c, c.node(net(pp)), c.node(net(pn)), P, j_extra, tau_roll, sigma)
        self.wheels = [self.motors['mlf'], self.motors['mrf'], self.motors['mlr'], self.motors['mrr']]
        self.track = P('chassis.track')

        # --- обратная связь манипулятора (только ont)
        self.adc = None
        self.pots = {}
        if 'ads1115' in devs:
            c.add(ISource('ads1115', c.node(net('ads1115|x|VDD')), 0, P('ads1115.i')))
            for pot in ('pot_base', 'pot_lower', 'pot_middle', 'pot_gripper'):
                c.add(Resistor(pot, c.node(net(pot + '|x|VDD')), 0, P('pot.r')))
            half = P('pot.base_half_range_deg')
            self.pots = {'base': dict(lo=90.0 - half, hi=90.0 + half, unit='deg'), 'lower': dict(lo=0.0, hi=180.0, unit='deg'),
                         'middle': dict(lo=0.0, hi=180.0, unit='deg'), 'gripper': dict(lo=0.0, hi=5.0, unit='cm')}

        # --- платы
        delay = P('protocol.link_delay_ms') / 1000.0
        self.link_down, self.link_up = SerialLink(delay), SerialLink(delay)
        if self.boards:
            self.link_up.baud = self.link_down.baud = 115200
        self.i2c = I2CBus()
        self.pca = PCA9685(int(P('pca9685.prescale')))
        self.i2c.attach(int(P('pca9685.addr')), self.pca)
        self.mpu = MPU6050()
        self.i2c.attach(int(P('mpu6050.addr')), self.mpu)
        if 'ads1115' in devs:
            self.adc = ADS1115()
            self.i2c.attach(int(P('ads1115.addr')), self.adc)
        self.uno = Uno(P, self.wheels, self.i2c, self.pca, self.mpu, self.adc, self.pots, self.link_up)
        self.pi = Pi(P, self.link_down, self.link_up)

        # --- состояние
        self.t = 0.0
        self.k = 0
        self.x = self.y = self.psi = 0.0
        self.v = self.w = 0.0
        self.rec = {}
        self.peak = {}
        self.force_bridge = None      # [(скважность, вперёд), ...] — принудительный режим мостов
        self.hill_hold = 0.          # доля периода для удержания на спуске
        self.dynamic_brake = False    # пассивный тормоз при остановке обоих бортов на стендах вождения
        self.external_mech = False     # механику считает MuJoCo (см. twin/mujoco_bridge.py)
        self.rec_every = 10
        self.energy_j = 0.0
        for _ in range(6):
            c.solve(None)
        self.cap.v_prev = c.v(self.cap.na)
        self.cap.first = True
        if self.adc is not None:
            self._update_adc()

    # ------------------------------------------------------------------ шаг
    def step(self):
        t, dt = self.t, self.dt
        if self.boards:
            self.pi.offline = not self.boards.pi_up
            self.link_up.delay = self.P('protocol.link_delay_ms') / 1000 + self.boards.schedule_s
        if not self.boards or self.boards.pi_up:
            self.pi.step(t)
        for data in self.link_down.poll(t):
            if not self.boards or self.boards.uno_up:
                self.uno.feed(data)
        if not self.boards or self.boards.uno_up:
            self.uno.step(t, brake_on_zero=self.dynamic_brake and self.force_bridge is None)
        for s in (0, 1):
            if self.force_bridge is not None:
                self.bridges[s].set(*self.force_bridge[s])
            else:
                hold = self.hill_hold if s == 0 else -self.hill_hold
                self.bridges[s].set(self.uno.out[s]['duty'], self.uno.out[s]['fwd'],
                                    brake=self.uno.braking, hold=hold)
        self.pca.step(t)
        for k, s in enumerate(self.servos):
            s.set_pulse(self.pca.pulse_ms(self.uno.SERVO_CH[k]))
            s.step(dt)
        if self.boards:
            self._set_board_loads(dt)
        else:
            v_pi = self.c.v('PI_5V')
            if v_pi < self.brownout_v:
                self.pi_brownout = True
                self.pi_brownout_ever = True
            elif v_pi > self.brownout_v + 0.4:
                self.pi_brownout = False
            self.pi_load.i0 = 0.1 if self.pi_brownout else self.pi_current
            if self.pi_brownout:
                self.pi_off_until = t + 2.0
            self.pi.offline = t < self.pi_off_until
        self.c.solve(dt)
        if self.boards:
            self._update_boards(dt)
        for m in self.motors.values():
            if self.external_mech:
                m.step_external(dt)
            else:
                m.step(dt)
        vl = (self.motors['mlf'].wheel_speed + self.motors['mlr'].wheel_speed) / 2.0
        vr = (self.motors['mrf'].wheel_speed + self.motors['mrr'].wheel_speed) / 2.0
        self.v, self.w = (vl + vr) / 2.0, (vr - vl) / self.track
        if not self.external_mech:              # иначе механику и гироскоп считает MuJoCo (см. mujoco_bridge)
            self.x += self.v * math.cos(self.psi) * dt
            self.y += self.v * math.sin(self.psi) * dt
            self.psi += self.w * dt
            self.mpu.gz_dps = math.degrees(self.w)
        self.driver_thermal.step(sum(b.p_loss for b in self.bridges) + 0.4, dt)
        for b in self.bucks:
            b.thermal.step(b.p_loss, dt)
        if self.adc is not None:
            self._update_adc()
        if self.mains:
            self.energy_j = sum(b.energy_j for b in self.bucks)
        else:
            self.energy_j += self.battery.v_term * self.battery.i_dis * dt
        self._track('i_bat', self.battery.i_dis)
        self._track('v_bus', self.c.v(self.n_vbus))
        self._track('v_pi', self.c.v('PI_5V'))
        self._track('v_5vu', self.c.v(self.n_5vu))
        for name in self.lines:
            self._track('v_' + name, self.c.v(name))
        for k, b in enumerate(self.bucks):
            self._track('i_buck%d' % k, b.i_out)
        for k, b in enumerate(self.bridges):
            self._track('i_m%d' % (k + 1), b.i_out)
        self.k += 1
        self.t = self.k * dt

    def _set_board_loads(self, dt):
        buck = self.bucks[0]
        buck.v_set, self.inlet.r, self.usb_cable.r = self.boards.wiring()
        buck.v_th = buck.v_set - buck.i_limit * buck.r_out
        busy = self.link_down.until > self.t or self.link_up.until > self.t
        loads = self.boards.draw(dt, busy)
        self.pi_load.i0, self.camera_load.i0 = loads.pi, loads.camera
        self.uno_load.i0, self.aux_load.i0 = loads.usb, loads.aux
        if self.mains:
            self.arm_extra.i0 = self.boards.load.arm_a
        # On v6 encoders have separate current sources on the Uno rail.
        if self.net('mlf|t|VCC') == self.net('uno|l|5V'):
            self.boards.current = replace(loads, usb=loads.usb + 4*self.P('encoder.i'))

    def _update_boards(self, dt):
        b = self.boards
        before = b.pi_resets, b.uno_resets
        b.finish(dt, self.c.v(self.inlet.n1), self.c.v('PI_5V'), self.c.v(self.n_5vu))
        if self.mains:
            arm = self.bucks[1]
            b.arm_step(dt, self.c.v(arm.vout), arm.i_out)
        self.pi_brownout = b.pi_low
        self.pi_brownout_ever |= b.pi_low
        self.pi.offline = not b.pi_up
        if not b.pi_up or not b.uno_up:
            self.link_down.clear()
            self.link_up.clear()
            self.pi.next_tx = self.t + dt
        if before != (b.pi_resets, b.uno_resets):
            # Never resume an old motion after a simulated power reset.
            self.pi.mute = True
            self.pi.rx.clear()
            self.pi.last.clear()
        if before[1] != b.uno_resets:
            self.uno = Uno(self.P, self.wheels, self.i2c, self.pca, self.mpu,
                           self.adc, self.pots, self.link_up)
            self.uno.next_ctrl = self.t + dt
            self.uno.next_tel = [self.t + dt] * 3
        if not b.uno_up:
            self.uno.next_ctrl = self.t + dt
            self.uno.next_tel = [self.t + dt] * 3

    def _update_adc(self):
        """Напряжения движков потенциометров по фактическим положениям сервоприводов."""
        vdd = self.c.v(self.net('ads1115|x|VDD')) if self.mains else self.P('buck.v_out')
        for ch, (joint, spec) in enumerate(self.pots.items()):
            val = self._joint_value(joint, spec)
            frac = min(1.0, max(0.0, (val - spec['lo']) / (spec['hi'] - spec['lo'])))
            self.adc.vin[ch] = vdd * frac

    def _track(self, key, value):
        """Истинные минимум и максимум величины по всем шагам (не только по записям)."""
        lo, hi = self.peak.get(key, (value, value))
        self.peak[key] = (min(lo, value), max(hi, value))

    def _joint_value(self, joint, spec):
        k = self.uno.JOINTS.index(joint)
        ang = self.servos[k].angle
        if spec['unit'] == 'cm':
            return ang / 180.0 * spec['hi']
        return ang

    # ------------------------------------------------------------------ прогон
    def run(self, t_end, scenario=None, rec_every=10):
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
        r, c = self.rec, self.c

        def put(key, val):
            r.setdefault(key, []).append(val)

        put('t', self.t)
        put('v_bus', c.v(self.n_vbus))
        put('v_bat', self.battery.v_term)
        put('i_bat', self.battery.i_dis)
        put('soc', self.battery.soc)
        for name in self.lines:
            put('v_' + name, c.v(name))
        for k, b in enumerate(self.bucks):
            put('i_buck%d' % k, b.i_out)
            put('t_buck%d' % k, b.thermal.t)
        put('v_pi', c.v('PI_5V'))
        put('v_5vu', c.v(self.n_5vu))
        if self.boards and self.boards.current:
            b = self.boards
            put('pi_cpu', b.cpu)
            put('pi_flags', b.flags)
            put('i_pi', b.current.pi)
            put('i_usb', b.current.usb)
            put('uno_up', int(b.uno_up))
        for k, b in enumerate(self.bridges):
            put('i_m%d' % (k + 1), b.i_out)
            put('v_m%d' % (k + 1), b.v_motor())
        for name, m in self.motors.items():
            put('w_' + name, m.wheel_speed)
            put('i_' + name, m.i)
            put('t_' + name, m.thermal.t)
        put('sp_l', self.uno.setpoint[0])
        put('sp_r', self.uno.setpoint[1])
        put('v_l', self.uno.v_meas[0])
        put('v_r', self.uno.v_meas[1])
        put('u_l', self.uno.out[0]['u'])
        put('u_r', self.uno.out[1]['u'])
        for k, s in enumerate(self.servos):
            put('servo%d' % k, s.angle)
            put('iservo%d' % k, s.current)
        put('t_drv', self.driver_thermal.t)
        put('pi_on', int(self.boards.pi_up) if self.boards else int(not self.pi_brownout))
        put('v', self.v)
        put('w', self.w)
        put('psi', self.psi)

    def summary(self):
        r = self.rec
        mm = lambda key: (round(self.peak[key][0], 4), round(self.peak[key][1], 4)) if key in self.peak else None
        out = {
            'variant': self.variant, 't_end': round(self.t, 3), 'steps': self.k,
            'v_bus': mm('v_bus'), 'i_bat': mm('i_bat'), 'soc_end': round(self.battery.soc, 5),
            'energy_wh': round(self.energy_j / 3600.0, 5),
            'v_pi': mm('v_pi'), 'v_5vu': mm('v_5vu'),
            'i_buck': [mm('i_buck%d' % k) for k in range(len(self.bucks))],
            'i_m': [mm('i_m%d' % k) for k in (1, 2)],
            't_buck': [round(self.bucks[k].thermal.t, 2) for k in range(len(self.bucks))],
            't_drv': round(self.driver_thermal.t, 2),
            't_motor': {n: round(m.thermal.t, 2) for n, m in self.motors.items()},
            'pi_brownout': self.pi_brownout, 'pi_brownout_ever': self.pi_brownout_ever,
            'frames_pi_to_uno': self.uno.frames_ok, 'crc_errors_uno': self.uno.crc_errors,
            'telemetry': {'0x%02X' % k: v for k, v in self.pi.frames.items()}, 'watchdog_trips': self.uno.wd_trips,
            'fuse_blown': bool(self.fuse and self.fuse.blown), 'bms_tripped': self.bms.tripped,
            'diag': sorted(self.uno.diag),
            'pose': (round(self.x, 3), round(self.y, 3), round(math.degrees(self.psi), 1)),
        }
        for name in self.lines:
            out['v_' + name] = mm('v_' + name)
        if self.boards:
            out['boards'] = self.boards.summary()
        return out
