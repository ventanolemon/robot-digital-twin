# -*- coding: utf-8 -*-
"""Силовые и исполнительные устройства: батарея, BMS, преобразователь, мост,
двигатель с энкодером, сервопривод, предохранитель, выключатель, тепловая модель."""
import math
from .circuit import Element, VarResistor, RLBackEMF, stamp_g, stamp_i, stamp_v, stamp_vcvs, stamp_cccs

# Разрядная характеристика ячейки Li-ion 18650 (SOC -> OCV, В). Типовая, уточнить по даташиту.
OCV_CELL = [(0.00, 3.00), (0.05, 3.35), (0.10, 3.45), (0.20, 3.55), (0.30, 3.62), (0.40, 3.68),
            (0.50, 3.72), (0.60, 3.78), (0.70, 3.85), (0.80, 3.93), (0.90, 4.02), (1.00, 4.20)]


class Thermal:
    """Тепловое сопротивление и теплоёмкость: C*dT/dt = P - (T - T_amb)/R."""

    def __init__(self, r_th, c_th, t_amb, t0=None):
        self.r_th, self.c_th, self.t_amb = r_th, c_th, t_amb
        self.t = t_amb if t0 is None else t0

    def step(self, p_loss, dt):
        t_inf = self.t_amb + p_loss * self.r_th
        a = math.exp(-dt / (self.r_th * self.c_th))
        self.t = t_inf + (self.t - t_inf) * a


class Battery(Element):
    """Аккумуляторная батарея: OCV(SOC) с внутренним сопротивлением."""

    n_branches = 1

    def __init__(self, name, npos, nneg, cells, cap_ah, r_int, soc0=1.0):
        super().__init__(name)
        self.npos, self.nneg, self.cells, self.cap_ah, self.r_int = npos, nneg, cells, cap_ah, r_int
        self.soc = soc0
        self.i_dis = 0.0
        self.v_term = 0.0

    def bind(self, circuit):
        super().bind(circuit)
        self.nx = circuit.node(self.name + '.x')

    def ocv(self):
        s = min(1.0, max(0.0, self.soc))
        for (s0, v0), (s1, v1) in zip(OCV_CELL, OCV_CELL[1:]):
            if s <= s1:
                return self.cells * (v0 + (v1 - v0) * (s - s0) / (s1 - s0))
        return self.cells * OCV_CELL[-1][1]

    def stamp(self, A, b, x, dt):
        stamp_v(A, b, self.npos, self.nx, self.j[0], self.ocv())
        stamp_g(A, self.nx, self.nneg, 1.0 / self.r_int)

    def update(self, x, dt):
        self.i_dis = -float(x[self.j[0]])
        self.v_term = self.c.v(self.npos, x) - self.c.v(self.nneg, x)
        if dt:
            self.soc = min(1.0, max(0.0, self.soc - self.i_dis * dt / (3600.0 * self.cap_ah)))


class Bms(VarResistor):
    """Плата защиты: ключ в цепи отрицательного полюса; отключение при OCV батареи ниже порога."""

    def __init__(self, name, n1, n2, r_on, v_cutoff, battery):
        super().__init__(name, n1, n2, r_on)
        self.r_on, self.v_cutoff, self.battery, self.tripped = r_on, v_cutoff, battery, False

    def update(self, x, dt):
        if self.tripped:
            if self.battery.ocv() > self.v_cutoff + 0.6:
                self.tripped, self.r = False, self.r_on
        elif self.battery.ocv() <= self.v_cutoff:
            self.tripped, self.r = True, 1e9


class Fuse(VarResistor):
    """Плавкий предохранитель: накопление I²t сверх номинала, после чего цепь размыкается."""

    def __init__(self, name, n1, n2, r, i_nom, i2t):
        super().__init__(name, n1, n2, r)
        self.r_cold, self.i_nom, self.i2t, self.acc, self.blown = r, i_nom, i2t, 0.0, False

    def update(self, x, dt):
        if self.blown or not dt:
            return
        i = (self.c.v(self.n1, x) - self.c.v(self.n2, x)) / self.r_cold
        if i * i > self.i_nom * self.i_nom:
            self.acc += (i * i - self.i_nom * self.i_nom) * dt
        if self.acc >= self.i2t:
            self.blown, self.r = True, 1e9


class Switch(VarResistor):
    """Выключатель оператора."""

    def __init__(self, name, n1, n2, r_on):
        super().__init__(name, n1, n2, r_on)
        self.r_on, self.closed = r_on, True

    def set(self, closed):
        self.closed = closed
        self.r = self.r_on if closed else 1e9


class BuckAvg(Element):
    """Усреднённая модель понижающего преобразователя LM2596.
    Выход: источник напряжения с последовательным сопротивлением и мягким
    ограничением тока. Вход: ток i_in = i_q + V_out * i_out / (eta * V_in)."""

    n_branches = 1

    def __init__(self, name, vin, vout, v_set, r_out, eta, i_q, i_limit, r_cc=1.0):
        super().__init__(name)
        self.vin, self.vout = vin, vout
        self.v_set, self.r_out, self.eta, self.i_q, self.i_limit, self.r_cc = v_set, r_out, eta, i_q, i_limit, r_cc
        self.i_prev = 0.0
        self.v_in_prev = 11.0
        self.p_loss = 0.0
        self.v_th = v_set - i_limit * r_out      # напряжение узла, при котором ток достигает предела
        self.limiting = False

    def bind(self, circuit):
        super().bind(circuit)
        self.nx = circuit.node(self.name + '.x')

    def stamp(self, A, b, x, dt):
        # Кусочно-линейная характеристика: ниже порога — источник с r_cc (ограничение тока),
        # выше — обычный источник с r_out. Область выбирается по решению предыдущего шага.
        v_node = self.c.v(self.vout, x)
        v_in = self.c.v(self.vin, x)
        if v_node < self.v_th:
            v0, r = self.v_th + self.i_limit * self.r_cc, self.r_cc
        else:
            v0, r = self.v_set, self.r_out
        stamp_v(A, b, self.nx, 0, self.j[0], v0)
        stamp_g(A, self.nx, self.vout, 1.0 / r)
        g = self.v_set / (self.eta * max(v_in, 1.0))
        stamp_cccs(A, self.vin, 0, self.j[0], -g)
        stamp_i(b, self.vin, 0, self.i_q)

    def update(self, x, dt):
        self.i_prev = -float(x[self.j[0]])
        self.v_in_prev = self.c.v(self.vin, x)
        self.limiting = self.c.v(self.vout, x) < self.v_th
        self.p_loss = self.v_set * max(0.0, self.i_prev) * (1.0 / self.eta - 1.0) + self.v_in_prev * self.i_q

    @property
    def i_out(self):
        return self.i_prev


class HBridgeAvg(Element):
    """Усреднённая модель канала L298P: ШИМ по входу разрешения, направление — по входу H.
    Выход: V_th = s*(D*V_bus - 2*D*V_ce0) - 2*(1-D)*V_f*tanh(i/I_k), последовательно R_th.
    Шина: ток i_bus = i_out (непрерывный режим).
    При brake=True выходы замкнуты через эквивалентное сопротивление пары
    ключей, ток от шины равен нулю. Сопротивление оценочное. При удержании
    на уклоне часть периода отводится под тягу против скатывания."""

    n_branches = 1

    def __init__(self, name, bus, out_p, out_n, v_ce0, r_ce, v_f, i_k, r_d=0.05):
        super().__init__(name)
        self.bus, self.out_p, self.out_n = bus, out_p, out_n
        self.v_ce0, self.r_ce, self.v_f, self.i_k, self.r_d = v_ce0, r_ce, v_f, i_k, r_d
        self.duty, self.sign, self.i_prev = 0.0, 1.0, 0.0
        self.braking = False
        self.hold = 0.
        self.r_brake = 2 * r_ce  # эквивалент пары проводящих ключей, Ом
        self.p_loss = 0.0

    def bind(self, circuit):
        super().bind(circuit)
        self.nx = circuit.node(self.name + '.x')

    def set(self, duty, forward, *, brake=False, hold=0.):
        self.braking = brake
        self.hold = hold if brake else 0.
        self.duty = 0.0 if brake else min(1.0, max(0.0, duty))
        self.sign = 1.0 if forward else -1.0

    def stamp(self, A, b, x, dt):
        if self.braking:
            # Два параллельных якоря. При пассивном торможении напряжение
            # источника и ток питания равны нулю. При активном удержании
            # учитываем долю периода, когда мотор подключён к питанию.
            k = self.hold
            stamp_vcvs(A, b, self.nx, self.out_n, self.j[0], self.bus, 0, k, -2*k*self.v_ce0)
            stamp_cccs(A, self.bus, 0, self.j[0], -k)
            stamp_g(A, self.nx, self.out_p, 1.0 / self.r_brake)
            return
        d, s = self.duty, self.sign
        i_cur = -float(x[self.j[0]])
        th = math.tanh(i_cur / self.i_k)
        r_d = 2.0 * (1.0 - d) * self.v_f * (1.0 - th * th) / self.i_k      # производная диода по току
        off = -s * 2.0 * d * self.v_ce0 - 2.0 * (1.0 - d) * self.v_f * th + r_d * i_cur
        r_th = 2.0 * d * self.r_ce + (1.0 - d) * self.r_d + r_d
        stamp_vcvs(A, b, self.nx, self.out_n, self.j[0], self.bus, 0, s * d, off)
        stamp_g(A, self.nx, self.out_p, 1.0 / r_th)
        stamp_cccs(A, self.bus, 0, self.j[0], -s)   # ток шины = модуль тока канала

    def update(self, x, dt):
        self.i_prev = -float(x[self.j[0]])
        if self.braking:
            self.p_loss = self.i_prev**2 * self.r_brake + 2*self.v_ce0*abs(self.hold*self.i_prev)
            return
        d, i = self.duty, abs(self.i_prev)
        self.p_loss = d * (2.0 * self.v_ce0 + 2.0 * self.r_ce * i) * i + (1.0 - d) * 2.0 * self.v_f * i

    @property
    def i_out(self):
        return self.i_prev

    def v_motor(self):
        """Напряжение на клеммах двигателей (out_p - out_n)."""
        return self.c.v(self.out_p) - self.c.v(self.out_n)


class DCMotor:
    """Мотор-редуктор JGA25-370B: электрическая ветвь (R, L, противо-ЭДС) и механика.
    sigma = +1 для левого борта и -1 для правого (зеркальная установка моторов)."""

    def __init__(self, name, circuit, n_pos, n_neg, P, j_extra=0.0, tau_roll=0.0, sigma=1.0):
        self.name = name
        self.r, self.l, self.k = P('motor.r'), P('motor.l'), P('motor.k_e')
        self.j = P('motor.j') + j_extra
        self.b = P('motor.b')
        self.gear, self.ppr, self.wheel_r = P('motor.gear'), P('motor.ppr'), P('wheel.d') / 2.0
        self.tau_roll, self.sigma = tau_roll, sigma
        self.omega, self.theta, self.i = 0.0, 0.0, 0.0
        self.branch = circuit.add(RLBackEMF(name, n_pos, n_neg, self.r, self.l, lambda: self.k * self.omega))
        self.thermal = Thermal(P('motor.r_th'), P('motor.c_th'), P('ambient.c'))

    def step(self, dt):
        self.i = self.branch.current
        tau = self.k * self.i - self.tau_roll * math.tanh(self.omega)
        self.omega = (self.omega + dt * tau / self.j) / (1.0 + dt * self.b / self.j)
        self.theta += self.omega * dt
        self.thermal.step(self.i * self.i * self.r, dt)

    def step_external(self, dt):
        """Механика интегрируется снаружи (MuJoCo): обновляем только ток, угол и температуру."""
        self.i = self.branch.current
        self.theta += self.omega * dt
        self.thermal.step(self.i * self.i * self.r, dt)

    @property
    def wheel_speed(self):
        """Скорость колеса, м/с; положительно — вперёд по ходу робота."""
        return self.sigma * self.omega * self.wheel_r / self.gear

    @property
    def counts(self):
        """Число фронтов канала A энкодера от начала отсчёта (оба фронта)."""
        return int(math.floor(self.ppr * self.theta / math.pi))


class Servo:
    """Сервопривод: позиционный (MG90S) или непрерывного вращения (SG90 360)."""

    def __init__(self, name, P, continuous=False):
        self.name, self.continuous = name, continuous
        self.angle, self.speed, self.pulse_ms = 90.0, 0.0, 1.5
        self.i_idle, self.i_run, self.i_stall = P('servo.i_idle'), P('servo.i_run'), P('servo.i_stall')
        self.slew, self.tau, self.db = P('servo.slew_deg_s'), P('servo.tau_s'), P('servo.deadband_deg')
        self.stop, self.max_w = P('servo360.stop_deg'), P('servo360.max_deg_s')
        self.load_frac = 0.0
        self.current = self.i_idle
        self.load = None
        self.external = False

    def set_pulse(self, ms):
        self.pulse_ms = ms

    def set_external(self, angle, speed, load_frac):
        """Положение и скорость задаются внешней моделью механики (MuJoCo)."""
        self.external = True
        self.angle, self.speed = angle, speed
        self.load_frac = min(1.0, max(0.0, load_frac))

    def step(self, dt):
        if self.external:
            frac = min(1.0, abs(self.speed) / (self.max_w if self.continuous else self.slew))
        else:
            target = (self.pulse_ms - 0.5) / 2.0 * 180.0
            if self.continuous:
                self.speed = (target - self.stop) * self.max_w / 90.0
                self.angle += self.speed * dt
                frac = min(1.0, abs(self.speed) / self.max_w)
            else:
                err = target - self.angle
                if abs(err) <= self.db:
                    self.speed = 0.0
                else:
                    self.speed = max(-self.slew, min(self.slew, err / self.tau))
                self.angle += self.speed * dt
                frac = min(1.0, abs(self.speed) / self.slew)
        running = self.i_idle + (self.i_run - self.i_idle) * frac
        self.current = (1.0 - self.load_frac) * running + self.load_frac * self.i_stall
        if self.load is not None:
            self.load.i0 = self.current
