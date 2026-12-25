"""Electrical and service model of the Pi 3B+ and USB-powered Uno.

The same loads and state machine serve Twin's full MNA circuit and the
quiescent ont control rail. Parameters not measured on the robot are inputs,
not inferences from the kernel flags. All times are seconds, currents amperes.
"""
from dataclasses import dataclass
import math

from .devices import Thermal
from .circuit import Element, stamp_g, stamp_v


class WallSupply(Element):
    """Isolated DC output of a wall adapter. No battery input or AC simulation."""
    n_branches = 1
    r_cc = 1.

    def __init__(self, name, vout, volts, r_out, limit):
        super().__init__(name)
        self.vout, self.v_set, self.r_out, self.i_limit = vout, volts, r_out, limit
        self.v_th = volts - r_out * limit
        self.i_out = self.p_loss = self.energy_j = 0.

    def bind(self, circuit):
        super().bind(circuit)
        self.nx = circuit.node(self.name + '.x')

    def stamp(self, A, b, x, dt):
        limited = self.c.v(self.vout, x) < self.v_th
        volts = self.v_th + self.i_limit * self.r_cc if limited else self.v_set
        stamp_v(A, b, self.nx, 0, self.j[0], volts)
        stamp_g(A, self.nx, self.vout, 1. / (self.r_cc if limited else self.r_out))

    def update(self, x, dt):
        self.i_out = -float(x[self.j[0]])
        v = self.c.v(self.vout, x)
        self.limiting = v < self.v_th
        self.p_loss = max(0., (self.v_set - v) * self.i_out)
        self.energy_j += (dt or 0.) * v * self.i_out


@dataclass(frozen=True)
class BoardConfig:
    mains: bool = False
    adapter_v: float = 5.
    adapter_r: float = .06
    adapter_limit_a: float = 2.5
    cable_r: float = .15
    arm_v: float = 5.
    arm_r: float = .18
    arm_limit_a: float = 2.
    pi_cores: int = 4
    pi_mhz: float = 1400
    pi_ram_mib: float = 1024
    os_mib: float = 265
    vision_mib: float = 170
    fps: float = 20
    frame_core_s: float = .05
    queue_frames: int = 3
    pi_idle_a: float = .50
    core_a: float = .25
    pi_boot_a: float = .65
    uv_v: float = 4.63
    recover_v: float = 4.68
    uv_ratio: float = .6
    reset_v: float = 4.15
    pi_boot_s: float = 2
    uno_bod_v: float = 2.7
    uno_recover_v: float = 2.85
    uno_boot_s: float = .6
    uno_clock_hz: float = 16e6
    uno_static_b: int = 821
    uno_sram_b: int = 2048
    usb_extra_a: float = .012
    pi_r_thermal: float = 12.
    pi_c_thermal: float = 12.

    def __post_init__(self):
        if type(self.mains) is not bool or not all(math.isfinite(v) and v > 0
                for name, v in vars(self).items() if name != 'mains'):
            raise ValueError('board parameters must be positive and finite')
        if not (self.reset_v < self.uv_v < self.recover_v and
                self.uno_bod_v < self.uno_recover_v and self.uv_ratio <= 1
                and self.uno_static_b < self.uno_sram_b):
            raise ValueError('invalid board thresholds or memory budget')


BENCH = BoardConfig(mains=True)


@dataclass(frozen=True)
class Demand:
    camera: bool = False
    cores: float = .20       # non-camera demand in equivalent nominal cores
    mem_mib: float = 0
    extra_a: float = 0       # peripheral on Pi rail
    uno_extra_a: float = 0   # downstream of USB and fuse
    arm_a: float = 0         # separate arm adapter in the static experiment
    source_drop_v: float = 0 # disturbance at regulator setpoint
    inlet_ohm: float | None = None
    usb_ohm: float | None = None

    def __post_init__(self):
        if not all(v is None or (math.isfinite(v) and v >= 0) for v in vars(self).values()):
            raise ValueError('negative or non-finite load')
        if self.inlet_ohm == 0 or self.usb_ohm == 0:
            raise ValueError('circuit resistances must be positive')


@dataclass(frozen=True)
class Currents:
    pi: float
    camera: float
    usb: float
    aux: float

    @property
    def total(self):
        return self.pi + self.camera + self.usb + self.aux


class Boards:
    """A fluid CPU queue with a bounded camera backlog, DC loads and reset logic.

    draw -> circuit solve -> finish advances by dt. Frequency and reset changes
    affect the next interval. Never assume that a kernel warning resets USB.
    """
    def __init__(self, model, config=BoardConfig()):
        self.cfg = config
        self.p = {k: v['v'] for k, v in model['params'].items()}
        self.load = Demand()
        self.clock = self.pi_down = self.uno_down = self.uv_time = 0.
        self.pi_resets = self.uno_resets = self.flags = 0
        self.uv = self.pi_low = self.uno_low = False
        self.temp = Thermal(config.pi_r_thermal, config.pi_c_thermal, self.p['ambient.c'])
        self.backlog = self.dropped = self.processed = self.cpu_work = 0.
        self.peak_ram = self.ram = self.cpu = self.mhz = self.uno_cycles = 0.
        self.j = {name: 0. for name in ('pi', 'camera', 'usb', 'aux', 'inlet', 'cable', 'source')}
        self.events = []
        self.v_pi = self.v_uno = self.v_out = self.p['buck.v_out']
        self.v_arm = self.arm_j = 0.
        self.min_arm_v = None
        self.minimum = [math.inf] * 3
        self.peak_a = self.max_queue = 0.
        self.current = None

    @property
    def pi_up(self):
        return not self.pi_low and self.pi_down <= 0

    @property
    def uno_up(self):
        return not self.uno_low and self.uno_down <= 0

    @property
    def schedule_s(self):
        """Additional wait for a runnable host thread, not a lost USB packet."""
        return .0002 * (1 + 4 * self.cpu**2) + self.backlog / self.cfg.pi_cores

    def draw(self, dt, busy=False):
        if not math.isfinite(dt) or dt <= 0:
            raise ValueError('dt')
        cfg, d = self.cfg, self.load
        camera = self.pi_up and d.camera
        self.ram = (cfg.os_mib + cfg.vision_mib * camera + d.mem_mib) if self.pi_up else 0.
        self.peak_ram = max(self.peak_ram, self.ram)
        pressure = max(0., self.ram / cfg.pi_ram_mib - .90)
        ratio = min(cfg.uv_ratio if self.uv else 1.,
                    .6 if self.temp.t >= 85 else 1200/1400 if self.temp.t >= 60 else 1.)
        self.mhz = cfg.pi_mhz * ratio if self.pi_up else 0.
        capacity = cfg.pi_cores * ratio
        # Demand in CPU-seconds at nominal frequency. Reclaim under memory
        # pressure costs CPU. Excess camera work beyond the queue is discarded.
        base = d.cores + 4 * pressure + .12 * busy
        vision = self.backlog + dt * cfg.fps * cfg.frame_core_s * camera
        done = min(vision, max(0., capacity - base) * dt) if self.pi_up else 0.
        limit = cfg.queue_frames * cfg.frame_core_s if camera else 0.
        self.dropped += max(0., vision - done - limit) / cfg.frame_core_s
        self.backlog = min(limit, vision - done)
        self.processed += done / cfg.frame_core_s
        self.max_queue = max(self.max_queue, self.backlog)
        used = min(capacity, base + done / dt) if self.pi_up else 0.
        self.cpu = used / capacity
        self.cpu_work += used * dt
        pi = min(self.p['pi.i_peak'], cfg.pi_idle_a + cfg.core_a * used)
        if not self.pi_up:
            pi = .10 if self.pi_low else cfg.pi_boot_a
        uno = self.p['uno.i'] + (cfg.usb_extra_a if busy else 0.)
        if not self.uno_up:
            uno = .04 if self.uno_low else .075
        self.current = Currents(pi, self.p['webcam.i'] * camera,
                                uno + d.uno_extra_a, self.p['rx.i'] + d.extra_a)
        return self.current

    def wiring(self):
        d, p = self.load, self.p
        v, r = (self.cfg.adapter_v, self.cfg.cable_r) if self.cfg.mains else (p['buck.v_out'], p['pi.r_in'])
        return (v - d.source_drop_v, d.inlet_ohm or r,
                d.usb_ohm or p['usb.cable_r'])

    def arm_step(self, dt, volts, amperes):
        if not math.isfinite(volts) or not 0 <= volts <= 7:
            raise ArithmeticError('outside arm supply domain')
        self.v_arm = volts
        self.min_arm_v = volts if self.min_arm_v is None else min(self.min_arm_v, volts)
        self.arm_j += volts * amperes * dt

    def passive_step(self, dt, busy=False):
        """Closed-form solution of the isolated ont control branch in IDLE.

        Same piecewise I/V curve as BuckAvg, no motors or shared servo rail.
        Do not use for v6, a depleted battery or a moving robot.
        """
        i = self.draw(dt, busy)
        p = self.p
        v0, rin, rusb = self.wiring()
        cfg = self.cfg
        limit, resistance = p['buck.i_limit'], p['buck.r_out']
        if cfg.mains:
            limit, resistance = cfg.adapter_limit_a, cfg.adapter_r
            arm = self.load.arm_a
            arm_v = cfg.arm_v - cfg.arm_r * min(arm, cfg.arm_limit_a)
            arm_v -= max(0., arm - cfg.arm_limit_a) * WallSupply.r_cc
            self.arm_step(dt, arm_v, arm)
        v = v0 - min(i.total, limit) * resistance
        v -= max(0., i.total - limit) * WallSupply.r_cc
        pi = v - i.total * rin
        self.finish(dt, v, pi, pi - i.usb * (rusb + p['uno.polyfuse_r']))

    def finish(self, dt, v_out, v_pi, v_uno):
        if not all(math.isfinite(v) and 0 <= v <= 6 for v in (v_out, v_pi, v_uno)):
            raise ArithmeticError('outside domain of the constant-current model')
        self.v_out, self.v_pi, self.v_uno = v_out, v_pi, v_uno
        self.minimum = list(map(min, self.minimum, (v_out, v_pi, v_uno)))
        i, cfg = self.current, self.cfg
        self.peak_a = max(self.peak_a, i.total)
        self.temp.step(i.pi * v_pi, dt)
        for name, power in (('pi', i.pi * v_pi), ('camera', i.camera * v_pi),
                            ('usb', i.usb * v_uno), ('aux', i.aux * v_pi),
                            ('inlet', i.total * (v_out - v_pi)),
                            ('cable', i.usb * (v_pi - v_uno)), ('source', i.total * v_out)):
            self.j[name] += power * dt
        if self.uno_up:
            self.uno_cycles += cfg.uno_clock_hz * dt
        self.clock += dt
        old = self.flags
        self.uv = v_pi < (cfg.recover_v if self.uv else cfg.uv_v)
        self.uv_time += dt * self.uv
        # Only voltage and performance bits of get_throttled are modeled.
        now = int(self.uv) | (4 if self.uv or self.temp.t >= 85 else 0)
        self.flags = (self.flags & 0xffff0000) | now | (now << 16)
        if old != self.flags:
            self.event('pi_flags', hex(self.flags))
        if v_pi < cfg.reset_v:
            if not self.pi_low:
                self.pi_resets += 1
                self.event('pi_reset', v_pi)
            self.pi_low, self.pi_down = True, cfg.pi_boot_s
        else:
            self.pi_low = False
            if self.pi_down > 0:
                self.pi_down = max(0., self.pi_down - dt)
                if not self.pi_down:
                    self.flags = now | (now << 16)
                    self.event('pi_boot', v_pi)
        if v_uno < (cfg.uno_recover_v if self.uno_low else cfg.uno_bod_v):
            if not self.uno_low:
                self.uno_resets += 1
                self.event('uno_reset', v_uno)
            self.uno_low, self.uno_down = True, cfg.uno_boot_s
        else:
            self.uno_low = False
            if self.uno_down > 0:
                self.uno_down = max(0., self.uno_down - dt)
                if not self.uno_down:
                    self.event('uno_boot', v_uno)

    def event(self, kind, value):
        self.events.append(dict(t=round(self.clock, 6), kind=kind, value=value))

    def summary(self):
        return dict(min_v=dict(zip(('source', 'pi', 'uno'), self.minimum)),
                    supply='dual_adapters' if self.cfg.mains else 'battery',
                    arm_j=self.arm_j, min_arm_v=self.min_arm_v,
                    peak_a=self.peak_a, joules=dict(self.j), flags=hex(self.flags),
                    peak_ram_mib=self.peak_ram, max_queue_s=self.max_queue,
                    cpu_work_s=self.cpu_work, frames=self.processed, drops=self.dropped,
                    pi_temp_c=self.temp.t, uv_s=self.uv_time, pi_resets=self.pi_resets,
                    uno_resets=self.uno_resets, uno_clock_cycles=round(self.uno_cycles),
                    pi_up=self.pi_up, uno_up=self.uno_up)
