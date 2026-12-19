# -*- coding: utf-8 -*-
"""Тесты цифрового двойника: движок цепи, устройства, логика плат, модель.

Запуск: python -m unittest discover -s tests -v
"""
import json
import math
import os
import struct
import sys
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

from twin.circuit import Circuit, Resistor, VSource, ISource, Capacitor, RLBackEMF
from twin.devices import Battery, Bms, Fuse, Switch, BuckAvg, HBridgeAvg, DCMotor, Servo, Thermal
from twin.logic import crc8, cmd_frame, tel_5b, tel_5c, tel_5d, parse_telemetry, SerialLink, I2CBus, PCA9685, MPU6050, ADS1115, Uno, Pi
from twin.twin import Twin, load_model

MODEL = load_model()


def params():
    return lambda n: MODEL['params'][n]['v']


class TestCircuit(unittest.TestCase):
    def test_voltage_divider(self):
        c = Circuit()
        n1, n2 = c.node('in'), c.node('out')
        c.add(VSource('v', n1, 0, 5.0))
        c.add(Resistor('r1', n1, n2, 1000.0))
        c.add(Resistor('r2', n2, 0, 2000.0))
        c.solve(None)
        self.assertAlmostEqual(c.v('out'), 5.0 * 2.0 / 3.0, places=9)

    def test_current_source_and_kcl(self):
        c = Circuit()
        n1 = c.node('a')
        c.add(ISource('i', 0, n1, 0.01))
        c.add(Resistor('r', n1, 0, 100.0))
        c.solve(None)
        self.assertAlmostEqual(c.v('a'), 1.0, places=9)

    def test_rc_step_matches_analytic(self):
        c = Circuit()
        n1, n2 = c.node('in'), c.node('out')
        c.add(VSource('v', n1, 0, 5.0))
        c.add(Resistor('r', n1, n2, 1000.0))
        c.add(Capacitor('c', n2, 0, 1e-6))
        dt, tau = 1e-5, 1e-3
        for _ in range(500):
            c.solve(dt)
        exact = 5.0 * (1.0 - math.exp(-(500 * dt) / tau))
        self.assertLess(abs(c.v('out') - exact), 1e-3)

    def test_rc_with_esr(self):
        c = Circuit()
        n1, n2 = c.node('in'), c.node('out')
        c.add(VSource('v', n1, 0, 5.0))
        c.add(Resistor('r', n1, n2, 1000.0))
        c.add(Capacitor('c', n2, 0, 1e-6, esr=10.0))
        for _ in range(2000):
            c.solve(1e-5)
        self.assertAlmostEqual(c.v('out'), 5.0, places=3)

    def test_rl_branch_matches_analytic(self):
        c = Circuit()
        n1 = c.node('in')
        c.add(VSource('v', n1, 0, 1.0))
        br = c.add(RLBackEMF('rl', n1, 0, 10.0, 0.1, lambda: 0.0))
        dt, tau = 1e-4, 0.01
        for _ in range(500):
            c.solve(dt)
        exact = 0.1 * (1.0 - math.exp(-(500 * dt) / tau))
        self.assertLess(abs(br.current - exact), 1e-5)

    def test_motor_startup_matches_ode(self):
        """Независимая проверка: экспоненциальный интегратор + механика против solve_ivp."""
        from scipy.integrate import solve_ivp
        P = params()
        r, l, k = 6.0, 0.002, P('motor.k_e')
        j, b = P('motor.j'), P('motor.b')
        v = 8.0
        c = Circuit()
        n1 = c.node('in')
        c.add(VSource('v', n1, 0, v))
        m = DCMotor('m', c, n1, 0, P)
        m.r, m.l, m.j, m.b = r, l, j, b
        m.branch.r, m.branch.l = r, l
        dt = 5e-4
        for _ in range(400):
            c.solve(dt)
            m.step(dt)
        t = 400 * dt
        sol = solve_ivp(lambda tt, y: [(v - r * y[0] - k * y[1]) / l, (k * y[0] - b * y[1]) / j], [0, t], [0.0, 0.0],
                        rtol=1e-9, atol=1e-12)
        self.assertLess(abs(m.i - sol.y[0, -1]) / sol.y[0, -1], 0.01)
        self.assertLess(abs(m.omega - sol.y[1, -1]) / sol.y[1, -1], 0.01)


class TestDevices(unittest.TestCase):
    def test_battery_and_bms(self):
        P = params()
        c = Circuit()
        nb, nn = c.node('bus'), c.node('bneg')
        bat = c.add(Battery('bat', nb, nn, 3, 3.4, 0.18, soc0=0.5))
        c.add(Bms('bms', nn, 0, 0.02, 9.0, bat))
        c.add(Resistor('load', nb, 0, 10.0))
        c.solve(None)
        ocv = bat.ocv()
        i = ocv / 10.2
        self.assertAlmostEqual(c.v('bus'), ocv - i * 0.2, places=6)
        self.assertAlmostEqual(bat.i_dis, i, places=6)
        self.assertAlmostEqual(ocv, 3 * 3.72, places=6)

    def test_bms_cutoff(self):
        c = Circuit()
        nb, nn = c.node('bus'), c.node('bneg')
        bat = c.add(Battery('bat', nb, nn, 3, 3.4, 0.18, soc0=0.0))
        bms = c.add(Bms('bms', nn, 0, 0.02, 9.0, bat))
        c.add(Resistor('load', nb, 0, 10.0))
        c.solve(None)
        c.solve(None)
        self.assertTrue(bms.tripped)
        self.assertLess(abs(c.v('bus')), 1e-3)

    def test_buck_efficiency(self):
        c = Circuit()
        vin, vout = c.node('vin'), c.node('vout')
        vs = c.add(VSource('vs', vin, 0, 11.0))
        b = c.add(BuckAvg('buck', vin, vout, 5.1, 0.03, 0.85, 0.005, 3.0))
        c.add(Resistor('load', vout, 0, 2.55))
        for _ in range(5):
            c.solve(None)
        i_out = 5.1 / 2.58
        self.assertAlmostEqual(b.i_out, i_out, places=3)
        i_in = 0.005 + 5.1 * i_out / (0.85 * 11.0)
        self.assertAlmostEqual(-c.x[b.j[0]], i_out, places=6)
        self.assertAlmostEqual(-c.x[vs.j[0]], i_in, places=6)

    def test_buck_current_limit(self):
        c = Circuit()
        vin, vout = c.node('vin'), c.node('vout')
        c.add(VSource('vs', vin, 0, 11.0))
        b = c.add(BuckAvg('buck', vin, vout, 5.1, 0.03, 0.85, 0.005, 3.0, r_cc=1.0))
        c.add(Resistor('load', vout, 0, 1.0))
        for _ in range(50):
            c.solve(None)
        self.assertTrue(b.limiting)
        self.assertAlmostEqual(b.i_out, 3.0 + (b.v_th - c.v('vout')) / 1.0, places=6)
        self.assertGreater(b.i_out, 3.0)
        self.assertLess(c.v('vout'), 4.1)

    def test_bridge_average_voltage(self):
        P = params()
        for duty, fwd in ((0.5, True), (1.0, True), (0.8, False), (0.0, True)):
            c = Circuit()
            bus, op, on = c.node('bus'), c.node('op'), c.node('on')
            vs = c.add(VSource('vs', bus, 0, 12.0))
            br = c.add(HBridgeAvg('m', bus, op, on, P('hbridge.v_ce0'), P('hbridge.r_ce'), P('hbridge.v_f'), P('hbridge.i_k')))
            c.add(Resistor('load', op, on, 12.0))
            c.add(Resistor('bleed', on, 0, 1e6))
            br.set(duty, fwd)
            for _ in range(40):
                c.solve(None)
            s = 1.0 if fwd else -1.0
            i = br.i_out
            v_th = s * (duty * 12.0 - 2.0 * duty * P('hbridge.v_ce0')) - 2.0 * (1.0 - duty) * P('hbridge.v_f') * math.tanh(i / P('hbridge.i_k'))
            r_th = 2.0 * duty * P('hbridge.r_ce') + (1.0 - duty) * 0.05
            self.assertAlmostEqual(br.v_motor(), v_th - r_th * i, places=3)
            self.assertAlmostEqual(i, br.v_motor() / 12.0, places=4)
            self.assertAlmostEqual(-c.x[br.j[0]], i, places=6)
            self.assertAlmostEqual(-c.x[vs.j[0]], abs(i), places=6)

    def test_motor_steady_state(self):
        P = params()
        c = Circuit()
        n1 = c.node('in')
        c.add(VSource('v', n1, 0, 8.0))
        m = DCMotor('m', c, n1, 0, P, j_extra=0.0, tau_roll=0.0)
        for _ in range(4000):
            c.solve(5e-4)
            m.step(5e-4)
        self.assertLess(abs(m.k * m.i - m.b * m.omega), 1e-7)
        self.assertLess(abs(8.0 - m.k * m.omega - m.i * m.r), 1e-3)

    def test_encoder_counts_per_wheel_revolution(self):
        P = params()
        c = Circuit()
        n1 = c.node('in')
        m = DCMotor('m', c, n1, 0, P)
        m.theta = 2.0 * math.pi * P('motor.gear')
        self.assertEqual(m.counts, int(2 * P('motor.ppr') * P('motor.gear')))
        self.assertEqual(m.counts, 468)

    def test_fuse_blows_on_short(self):
        c = Circuit()
        na, nb = c.node('a'), c.node('b')
        c.add(VSource('vs', na, 0, 12.0))
        f = c.add(Fuse('f', na, nb, 0.03, 5.0, 40.0))
        c.add(Resistor('short', nb, 0, 0.2))
        for _ in range(200):
            c.solve(1e-4)
        self.assertTrue(f.blown)
        self.assertLess(abs(c.v('b')), 1e-3)

    def test_fuse_holds_below_rating(self):
        c = Circuit()
        na, nb = c.node('a'), c.node('b')
        c.add(VSource('vs', na, 0, 12.0))
        f = c.add(Fuse('f', na, nb, 0.03, 5.0, 40.0))
        c.add(Resistor('load', nb, 0, 4.0))
        for _ in range(2000):
            c.solve(1e-4)
        self.assertFalse(f.blown)

    def test_switch(self):
        c = Circuit()
        na, nb = c.node('a'), c.node('b')
        c.add(VSource('vs', na, 0, 12.0))
        sw = c.add(Switch('sw', na, nb, 0.01))
        c.add(Resistor('load', nb, 0, 10.0))
        c.solve(None)
        self.assertAlmostEqual(c.v('b'), 12.0 * 10.0 / 10.01, places=4)
        sw.set(False)
        c.solve(None)
        self.assertLess(abs(c.v('b')), 1e-3)

    def test_thermal(self):
        th = Thermal(10.0, 2.0, 25.0)
        for _ in range(20000):
            th.step(5.0, 1e-3)
        self.assertAlmostEqual(th.t, 25.0 + 50.0 * (1.0 - math.exp(-1.0)), places=6)

    def test_servo_pulse_to_angle(self):
        P = params()
        s = Servo('s', P)
        for pulse, ang in ((0.5, 0.0), (1.5, 90.0), (2.5, 180.0)):
            s.angle, s.set_pulse(pulse)
            for _ in range(2000):
                s.step(1e-3)
            self.assertAlmostEqual(s.angle, ang, delta=1.5)
        self.assertAlmostEqual(s.current, P('servo.i_idle'), places=6)
        self.assertEqual(s.speed, 0.0)


class TestLogic(unittest.TestCase):
    def test_crc8_known_vector(self):
        self.assertEqual(crc8(b'123456789'), 0xF4)
        self.assertEqual(crc8(b''), 0x00)

    def test_frame_sizes(self):
        self.assertEqual(len(cmd_frame(50, -30, [115, 30, 150, 20])), 9)
        self.assertEqual(len(tel_5b((0, 0, 0), 0, (0, 0, 1000), (100, 200), 0, 0)), 23)
        self.assertEqual(len(tel_5c((1, 2, 3, 4), (1, 2, 3, 4), 0)), 19)
        self.assertEqual(len(tel_5d(bytes(28))), 30)

    def test_telemetry_parse_and_resync(self):
        a = tel_5b((100, 200, 300), -12, (-150, 20, 1000), (480, 490), 1, 111)
        b = tel_5c((10, 20, 30, 40), (1, 2, 3, 4), 0)
        rx = bytearray(b'\x00\x11' + a + b'\x5B\x00')
        rx += bytearray(b[:-1] + bytes([b[-1] ^ 0xFF]))
        rx += b
        out = parse_telemetry(rx)
        self.assertEqual([k for k, _ in out], [0x5B, 0x5C])
        u = struct.unpack('<HHHhhhhhhBBB', out[0][1])
        self.assertEqual(u[0:3], (100, 200, 300))
        self.assertEqual(u[3], -12)
        self.assertEqual(u[4:7], (-150, 20, 1000))
        self.assertEqual(u[7:9], (480, 490))

    def test_uno_accepts_and_rejects_frames(self):
        P = params()
        uno = Uno(P, [type('W', (), {'counts': 0})() for _ in range(4)], I2CBus(), PCA9685(), MPU6050())
        uno.t = 1.0
        good = cmd_frame(50, -30, [115, 30, 150, 20])
        bad = bytearray(good)
        bad[3] ^= 0xFF
        uno.feed(bytes(bad) + good)
        uno._parse()
        self.assertEqual(uno.crc_errors, 1)
        self.assertEqual(uno.frames_ok, 1)
        self.assertEqual(uno.setpoint, [50.0, -30.0])
        self.assertEqual(uno.servo_cmd, [115, 30, 150, 20])

    def test_uno_resync_after_garbage(self):
        P = params()
        uno = Uno(P, [type('W', (), {'counts': 0})() for _ in range(4)], I2CBus(), PCA9685(), MPU6050())
        uno.t = 1.0
        good = cmd_frame(10, 20, [90, 90, 90, 90])
        uno.feed(b'\xA5\x01\x02' + good)
        uno._parse()
        self.assertEqual(uno.frames_ok, 1)
        self.assertEqual(uno.setpoint, [10.0, 20.0])

    def test_pca9685_pulse(self):
        pca = PCA9685(121)
        pca.set_pulse(11, 1.5)
        self.assertEqual(pca.regs[0x06 + 4 * 11 + 2] | (pca.regs[0x06 + 4 * 11 + 3] << 8), 307)
        pca.step(0.0)
        self.assertAlmostEqual(pca.pulse_ms(11), 307 / 4096.0 * pca.period * 1000.0, places=6)
        self.assertAlmostEqual(pca.period * 1000.0, 19.9885, places=3)

    def test_pca9685_latches_at_period(self):
        pca = PCA9685(121)
        pca.set_pulse(4, 1.0)
        pca.step(0.0)
        pca.set_pulse(4, 2.0)
        self.assertAlmostEqual(pca.pulse_ms(4), 1.0, places=1)
        pca.step(0.021)
        self.assertAlmostEqual(pca.pulse_ms(4), 2.0, places=1)

    def test_i2c_bus(self):
        bus = I2CBus()
        mpu = MPU6050()
        bus.attach(0x68, mpu)
        self.assertEqual(bus.scan(), [0x68])
        self.assertEqual(bus.read(0x68, 0x75, 1), b'\x68')
        self.assertFalse(bus.write(0x40, b'\x00'))

    def test_mpu_gyro_scaling(self):
        mpu = MPU6050()
        mpu.gz_dps = 90.0
        raw = struct.unpack('>h', mpu.i2c_read(0x47, 2))[0]
        self.assertEqual(raw, int(90.0 * 131.0))

    def test_ads1115_conversion(self):
        adc = ADS1115()
        adc.vin = [1.0, 2.0, 3.0, 4.0]
        for ch, v in enumerate(adc.vin):
            cfg = ((4 + ch) << 12) | (1 << 9) | (1 << 7) | (7 << 5) | 3
            adc.i2c_write(bytes([0x01, cfg >> 8, cfg & 0xFF]))
            raw = struct.unpack('>h', adc.i2c_read(0x00, 2))[0]
            self.assertAlmostEqual(raw / 32768.0 * 6.144, v, delta=2e-4)

    def test_serial_link_delay(self):
        link = SerialLink(0.002)
        link.send(1.0, b'abc')
        self.assertEqual(link.poll(1.001), [])
        self.assertEqual(link.poll(1.0021), [b'abc'])
        self.assertEqual(link.poll(1.003), [])


class TestModel(unittest.TestCase):
    def test_model_matches_scheme(self):
        self.assertEqual(MODEL['validation']['problems'], [])
        self.assertEqual(MODEL['meta']['wires'], 54)
        self.assertEqual(MODEL['meta']['net_flags'], 24)

    def test_variant_differences(self):
        v6, ont = MODEL['nets']['v6'], MODEL['nets']['ont']
        self.assertIn('5V1', v6)
        self.assertNotIn('5V1', ont)
        for line in ('5V1_CTRL', '5V1_SERVO', '5V1_SENS'):
            self.assertIn(line, ont)
        self.assertIn('mlf|t|VCC', v6['5VU'])
        self.assertIn('mlf|t|VCC', ont['5V1_SENS'])
        self.assertIn('drv|r|Vin+', v6['VBUS'])
        self.assertIn('drv|r|Vin+', ont['VMOT_SW'])
        self.assertNotIn('fuse_mot', MODEL['variants']['v6']['devices'])
        self.assertIn('fuse_mot', MODEL['variants']['ont']['devices'])

    def test_every_wire_is_on_one_net(self):
        for variant in ('v6', 'ont'):
            idx = {p: n for n, pins in MODEL['nets'][variant].items() for p in pins}
            self.assertGreater(len(idx), 50)


class TestTwin(unittest.TestCase):
    def _run(self, variant, t_end, scen=None, dt=0.001):
        tw = Twin(MODEL, variant, dt=dt)
        return tw, tw.run(t_end, scen)

    def test_idle_power(self):
        tw, s = self._run('v6', 0.5)
        self.assertGreater(s['v_bus'][1], 11.0)
        self.assertGreater(s['i_bat'][1], 0.5)
        self.assertLess(s['i_bat'][1], 0.9)
        self.assertAlmostEqual(tw.uno.frames_ok, 25, delta=1)

    def test_straight_drive(self):
        def scen(tw, t):
            tw.pi.vl = tw.pi.vr = 50 if t >= 0.2 else 0
        tw, s = self._run('v6', 2.0, scen)
        self.assertLess(abs(tw.uno.v_meas[0] - 0.484), 0.03)
        self.assertLess(abs(tw.uno.v_meas[1] - 0.484), 0.03)
        self.assertLess(abs(math.degrees(tw.psi)), 3.0)
        self.assertGreater(s['i_bat'][1], 2.5)
        self.assertLess(s['i_m'][0][1], 2.0)

    def test_watchdog_stops_motors(self):
        def scen(tw, t):
            tw.pi.vl = tw.pi.vr = 40 if t < 0.6 else 0
            tw.pi.mute = t >= 0.6
        tw, s = self._run('v6', 2.4, scen)
        self.assertEqual(s['watchdog_trips'], 1)
        self.assertLess(abs(tw.motors['mlf'].wheel_speed), 0.01)
        self.assertEqual(tw.uno.out[0]['duty'], 0.0)

    def test_servo_follows_command(self):
        def scen(tw, t):
            tw.pi.angles = [115, 30, 150, 20] if t >= 0.2 else [115, 90, 90, 90]
        tw, s = self._run('v6', 1.5, scen)
        self.assertAlmostEqual(tw.servos[1].angle, 30.0, delta=2.0)
        self.assertAlmostEqual(tw.servos[2].angle, 150.0, delta=2.0)
        self.assertAlmostEqual(tw.servos[3].angle, 20.0, delta=2.0)
        self.assertGreater(tw.servos[0].current, 0.0)

    def test_telemetry_streams(self):
        tw, s = self._run('v6', 1.0)
        self.assertEqual(s['telemetry']['0x5B'], 50)
        self.assertEqual(s['telemetry']['0x5C'], 20)
        self.assertEqual(s['telemetry']['0x5D'], 1)
        self.assertEqual(s['crc_errors_uno'], 0)

    def test_variant_ont_feedback(self):
        def scen(tw, t):
            tw.pi.angles = [115, 60, 120, 90] if t >= 0.2 else [115, 90, 90, 90]
        tw, s = self._run('ont', 2.0, scen)
        self.assertIsNotNone(tw.adc)
        self.assertTrue(tw.uno.reached)
        self.assertLess(abs(tw.uno.meas[1] - 60.0), 3.0)
        self.assertLess(abs(tw.uno.meas[2] - 120.0), 3.0)
        self.assertEqual(tw.i2c.scan(), [0x40, 0x48, 0x68])

    def test_variant_v6_has_no_feedback(self):
        tw, s = self._run('v6', 0.3)
        self.assertIsNone(tw.adc)
        self.assertEqual(tw.i2c.scan(), [0x40, 0x68])

    def test_servo_stall_sags_single_converter(self):
        """В v6 один LM2596: одновременный упор четырёх серво просаживает шину."""
        def scen(tw, t):
            for s in tw.servos:
                s.load_frac = 1.0 if 0.3 <= t < 0.8 else 0.0
        tw, s = self._run('v6', 1.0, scen)
        self.assertLess(s['v_5V1'][0], 4.6)
        self.assertTrue(s['pi_brownout_ever'])
        tw, s = self._run('ont', 1.0, scen)
        self.assertGreater(s['v_5V1_CTRL'][0], 5.0)
        self.assertFalse(s['pi_brownout_ever'])

    def test_energy_is_positive_and_small(self):
        tw, s = self._run('v6', 2.0)
        self.assertGreater(s['energy_wh'], 0.0)
        self.assertLess(s['energy_wh'], 0.05)

class TestSpiceExport(unittest.TestCase):
    def test_netlist_is_consistent(self):
        from twin.spice import build_netlist, expected_values
        for variant in ('v6', 'ont'):
            rows = expected_values(MODEL, variant)
            net = build_netlist(MODEL, variant, vbus_op=rows[-1]['V(vbus)'])
            nodes, sources, controlled = set(), {}, []
            for line in net.splitlines():
                if not line or line[0] in '*.':
                    continue
                p = line.split()
                nodes.update(p[1:3])
                if p[0][0] in 'VIEFGH' and p[0][0] != 'R':
                    sources[p[0]] = p
                if p[0][0] in 'EFGH':
                    controlled.append(p)
            self.assertIn('.op', net)
            self.assertIn('.tran', net)
            self.assertIn('Eemf_mlf', sources)
            self.assertIn('Vsense_m1', sources)
            for p in sources.values():
                if p[0][0] == 'F':
                    self.assertTrue(p[3].startswith('V'), p[0])
            self.assertEqual(len([n for n in sources if n.startswith('Vs_')]), 4)
            for p in controlled:
                if p[0][0] == 'E':
                    self.assertIn(p[3], nodes, p[0])
                    self.assertIn(p[4], nodes, p[0])
                else:
                    self.assertIn(p[3], sources, p[0])
            for p in sources.values():
                if p[0][0] == 'F':
                    self.assertIn(p[3], sources, p[0])
            self.assertGreater(rows[-1]['V(vbus)'], 10.5)
            self.assertLess(rows[-1]['V(vbus)'], 11.3)
            self.assertGreater(rows[-1]['V(w_mlf)'], 300.0)
            self.assertLess(rows[0]['I(Em1)'], -0.5)

    def test_steady_state_matches_hand_calculation(self):
        """Двигатель на полном ШИМ: ток и скорость из закона Ома и баланса моментов."""
        from twin.spice import expected_values
        P = params()
        rows = expected_values(MODEL, 'v6')
        tw = Twin(MODEL, 'v6')
        for m in tw.motors.values():
            m.tau_roll = 0.0
        tw.force_bridge = [(1.0, True), (1.0, True)]
        tw.run(3.0)
        m = tw.motors['mlf']
        v_m = tw.bridges[0].v_motor()
        self.assertLess(abs(v_m - (m.k * m.omega + m.i * m.r)), 1e-6)
        self.assertLess(abs(m.k * m.i - m.b * m.omega), 1e-7)
        self.assertLess(abs(rows[-1]['V(w_mlf)'] - m.omega), 1e-6)
        self.assertAlmostEqual(rows[-1]['v_mlf'], m.omega * P('wheel.d') / 2.0 / P('motor.gear'), places=9)


if __name__ == '__main__':
    unittest.main()
