"""Run the real DEMO18 monitor against a virtual Pi clock, Uno and USB bridge.

Only sensor observations are allowed in these experiments. No serial port
is constructed, no network input is used and no host motion can be submitted.
"""
import csv
import json
import math
from dataclasses import asdict, replace
from pathlib import Path
from statistics import median

from demo18.host.control import Controller, load_profile
from .boards import Boards, BENCH, Demand
from .twin import load_model
from .usb_cdc import UsbCdc, UsbFault

ROOT = Path(__file__).resolve().parents[1]
INPUT = ROOT / 'model/demo18_2512.json'
PROFILE = ROOT / 'demo18/host/wheels.json'
LONG = ('control', 'warnings', 'delay', 'split', 'replay')
CASES = {
    'control': ('Контроль', 'Два окна наблюдения. Исправное питание и обмен.'),
    'warnings': ('Только просадки', 'В интервалы из журнала снижена уставка источника. Обмен без искусственных ошибок.'),
    'delay': ('Только задержка USB', 'Первый байт каждого проблемного ответа задержан. Источник штатный.'),
    'split': ('Только пауза в строке', 'Пауза после части ответа. Напряжения без внешних возмущений.'),
    'replay': ('Повтор условий 25 декабря', 'Заданы интервалы предупреждений, задержка первого ответа и пауза во втором. Время нарушений взято из отчёта. Это проверка совместимости гипотезы с наблюдениями.'),
    'cpu': ('Очередь камеры', 'Нагрузка на CPU и память при обработке кадров. Сопротивление кабеля 0,1 Ом для отдельной проверки ресурсов Pi.'),
    'inlet': ('Потери в проводке Pi', 'Повышено сопротивление входа и включена камера. Напряжения и предупреждения вычислены.'),
    'charger': ('Телефонный БП 1 А', 'Пример ограничения тока 1 А и кабеля 0,25 Ом. Нагрузка растёт при включении камеры.'),
    'arm': ('Отдельный БП руки', 'Ступень тока 1,8 А на независимом выходе манипулятора. Параметры заданы для сравнения.'),
    'uno_reset': ('Просадка только Uno', 'Короткая дополнительная нагрузка за резистивной линией USB. Сброс определяет модель питания.'),
    'pi_reset': ('Провал питания Pi', 'Короткий рост нагрузки на слабой линии Pi. Срабатывание сброса зависит от расчётного напряжения.'),
    'host_delay': ('Пауза на Pi', 'Чтение на Pi отложено на 120 мс, передача не остановлена. Проверяется накопление байтов.'),
    'avr': ('Проверка HEX', 'Короткая проверка машинного кода в AVR на виртуальном UART и USB.'),
}


def load_archive(path=INPUT):
    values = json.loads(Path(path).read_text(encoding='utf-8'))
    if values['schema'] != 1 or len(values['panels']) != 2:
        raise ValueError('expected two dated panel windows')
    for p in values['panels']:
        if not 0 < p['start_s'] < p['fault_s'] < 2000:
            raise ValueError('panel interval')
    return values


def schedule(case, archive):
    """Piecewise constant input changes. No direct assignment of failure states."""
    a = archive['assumed']
    base = Demand()
    if case in LONG:
        panels = [dict(row, expected_s=row['fault_s'] - row['start_s'],
                       end_s=row['fault_s'] + a['extra_monitor_s'])
                  for row in archive['panels']]
        camera = a['camera_windows_s']
        periods = archive['kernel_intervals_s'] if case in ('warnings', 'replay') else []
        times = {0., *(v for interval in periods + camera for v in interval)}
        steps = [(t, Demand(camera=any(lo <= t < hi for lo, hi in camera),
                            source_drop_v=a['source_drop_v'] * any(lo <= t < hi for lo, hi in periods)))
                 for t in sorted(times)]
        return steps, panels, archive['history_only']['last_s']
    cam = case in ('cpu', 'inlet', 'charger')
    steps = [(0., base)]
    end = .48 if case == 'avr' else 1.5
    if case == 'inlet':
        steps = [(0., Demand(inlet_ohm=.35)), (.30, Demand(inlet_ohm=.35, camera=True))]
    elif case == 'charger':
        steps += [(.30, Demand(camera=True, cores=.40))]
    elif case == 'arm':
        steps += [(.3, Demand(arm_a=1.8)), (1., base)]
    elif case == 'cpu':
        steps = [(0., Demand(inlet_ohm=.1)), (.3, Demand(camera=True, cores=3.5, mem_mib=580, inlet_ohm=.1)),
                 (1., Demand(camera=True, inlet_ohm=.1))]
    elif case == 'uno_reset':
        steps += [(.32, Demand(usb_ohm=2.8, uno_extra_a=.75)), (.38, base)]
    elif case == 'pi_reset':
        steps += [(.32, Demand(extra_a=1.45, inlet_ohm=.55)), (.38, base)]
        end = 3.
    panels = [dict(camera=cam, start_s=.05, end_s=end - .10, expected_s=None,
                   last_mv=[459, 3282, 2265])]
    return steps, panels, end


class MonitorPort(UsbCdc):
    def __init__(self, lab):
        super().__init__(lambda: lab.boards.clock, lab.advance, lab.exchange, fault=lab.impairment)
        self.lab = lab
        self.rtt = []

    def write(self, data):
        if data not in (b'HELLO\n', b'STATUS\n', b'WHY\n'):
            raise ValueError('observation only')
        return super().write(data)

    def readline(self):
        try:
            return super().readline()
        finally:
            t = self.last
            now = self.lab.boards.clock
            if t.request == b'STATUS\n':
                self.rtt.append((now - t.sent_s) * 1e3)
            if self.lab.trace is not None:
                self.lab.trace.writerow([self.lab.case, self.lab.panel_index, self.stats.writes,
                                         t.sent_s, t.delivered_s, t.first_s, t.last_s, now,
                                         t.request.strip().decode(), len(t.response), t.response.hex(),
                                         int(t.timed_out), t.stale_bytes, self.lab.boards.v_pi,
                                         self.lab.boards.v_uno, hex(self.lab.boards.flags)])


class Experience:
    def __init__(self, case, archive, backend, config=BENCH, trace=None):
        self.case, self.archive, self.backend = case, archive, backend
        if case == 'charger':
            config = replace(config, mains=True, adapter_limit_a=1., cable_r=.25)
        self.boards = Boards(load_model(), config)
        self.steps, self.panels, self.end = schedule(case, archive)
        self.settings = archive['assumed']
        self.max_step = self.settings['max_step_s']
        if not .0001 <= self.max_step <= .05 or not 0 < self.end < 2100:
            raise ValueError('invalid integration limits')
        self.trace = trace
        self.instruction_level = hasattr(backend, 'last')
        self.period = 1. if case in LONG else .010
        self.samples, self.frames = [], []
        self.next_sample = 0.
        self.step_index = self.panel_index = -1
        self.port = None
        self.usb_fault = False
        self.fraction_ms = 0.
        self.modelled_history = []

    def sample(self):
        b = self.boards
        self.samples.append(dict(t=b.clock, v_pi=b.v_pi, v_uno=b.v_uno, v_out=b.v_out,
                                 cpu=b.cpu, temp_c=b.temp.t, load_a=b.current.total,
                                 usb_a=b.current.usb, ram_mib=b.ram, mhz=b.mhz, v_arm=b.v_arm,
                                 flags=hex(b.flags), pi_up=b.pi_up, uno_up=b.uno_up))

    def advance(self, dt):
        b = self.boards
        target = b.clock + dt
        if not math.isfinite(target) or dt < 0 or target > self.end + 1:
            raise ValueError('simulation clock outside bounds')
        while target - b.clock > 1e-11:
            while self.step_index + 1 < len(self.steps) and self.steps[self.step_index+1][0] <= b.clock + 1e-11:
                self.step_index += 1
                b.load = self.steps[self.step_index][1]
            edge = self.steps[self.step_index+1][0] if self.step_index+1 < len(self.steps) else target
            chunk = min(self.max_step, edge - b.clock, target - b.clock)
            pi, uno, events = b.pi_up, b.uno_up, len(b.events)
            # The CPU and bridge do not keep sending bytes throughout a
            # blocking read. Integrate actual active UART windows separately.
            busy = False
            if self.port is not None:
                busy, transition = self.port.activity()
                chunk = min(chunk, transition - b.clock)
            b.passive_step(chunk, busy)
            if self.port is not None:
                if uno and not b.uno_up:
                    self.backend.reset()
                    self.port.reset()
                    self.fraction_ms = 0.
                if pi and not b.pi_up:
                    self.port.disconnect()
                if uno and b.uno_up:
                    self.fraction_ms += chunk * 1000
                    ms = int(self.fraction_ms + 1e-10)
                    if ms:
                        self.backend.step(ms, self.mv)
                        self.fraction_ms -= ms
            if b.clock >= self.next_sample - 1e-10 or len(b.events) != events:
                self.sample()
                if b.clock >= self.next_sample - 1e-10:
                    self.next_sample += self.period

    def exchange(self, request):
        if not self.boards.uno_up:
            return b''
        reply = self.backend.exchange(request)
        if self.instruction_level:
            timing = self.backend.last
            self.frames.append(dict(t=round(self.boards.clock, 6), **timing))
            duration = timing['processing_s']
        else:
            duration = self.settings['native_uart_processing_cycles'] / self.boards.cfg.uno_clock_hz
        self.advance(duration)
        # Arduino Serial.println emits CRLF, the native test harness uses LF.
        return reply.removesuffix(b'\n').removesuffix(b'\r') + b'\r\n'

    def impairment(self, sent, data):
        wait = self.boards.schedule_s
        fault = UsbFault(host_delay_s=wait)
        if data != b'STATUS\n' or self.usb_fault:
            return fault
        a = self.settings
        if self.case == 'host_delay' and sent >= .32:
            fault = replace(fault, host_delay_s=.120)
        elif self.case in ('delay', 'split', 'replay') and sent >= (
                self.panel['fault_s'] - a['replay_lead_s']):
            if self.case == 'delay' or self.case == 'replay' and self.panel_index == 0:
                fault = replace(fault, delay_s=a['delay_s'])
            else:
                fault = replace(fault, pause_after=a['pause_after'], pause_s=a['gap_s'])
        else:
            return fault
        self.usb_fault = True
        self.boards.event('injected', asdict(fault))
        return fault

    def run_panel(self, index, panel):
        b = self.boards
        self.panel, self.panel_index, self.mv = panel, index, tuple(panel['last_mv'])
        self.advance(panel['start_s'] - b.clock)
        if index:
            self.backend.reset()
        self.usb_fault = False
        self.fraction_ms = 0.
        self.port = port = MonitorPort(self)
        self.sample()
        b.event('start', index)
        def sleep(dt):
            self.advance(dt + b.schedule_s)
            if b.clock >= panel['end_s']:
                controller._shutdown.set()

        def camera():
            if not b.load.camera or not b.processed:
                return None
            # No synthetic detections. Only timing and camera load are used.
            return {'t': b.clock - b.backlog, 'aligned': False, 'near': False}

        controller = Controller(port, load_profile(PROFILE), camera=camera if panel['camera'] else None,
                                clock=lambda: b.clock, sleep=sleep)
        # Run the real worker synchronously on virtual time. No wall-clock thread.
        controller._service()
        state = controller.snapshot()
        fault = state['phase'] == 'fault'
        if fault and state['error'] not in ('Нет полного ответа Uno на STATUS',
                                            'virtual USB CDC disconnected'):
            raise RuntimeError('unexpected error in simulated host: ' + state['error'])
        if not fault and (state['phase'] != 'monitor' or b.clock < panel['end_s']):
            raise RuntimeError('unexpected monitor exit')
        if state['active'] or state['drive'] or state['turn'] or any(state['us']):
            raise RuntimeError('non-idle DEMO18 state')
        end = b.clock
        b.event('fault' if fault else 'end', state['error'])
        self.sample()
        self.port = None
        rtt = sorted(port.rtt)
        last = port.last
        result = dict(camera=panel['camera'], start_s=panel['start_s'],
                      fault_s=end if fault else None, duration_s=end - panel['start_s'],
                      phase=state['phase'], error=state['error'], last_scan_ms=state['scan_ms'],
                      expected_s=panel['expected_s'], status_count=len(rtt),
                      last_bytes=len(last.response) if port.is_open else 0, flags=hex(b.flags),
                      last_mv=state['mv'], last_age_ms=state['age_ms'],
                      first_ms=None if last.first_s is None or not port.is_open else 1000 * (last.first_s - last.sent_s),
                      elapsed_ms=1000 * (last.read_s - last.sent_s) if port.is_open and last.read_s is not None else 0.,
                      p50_ms=median(rtt) if rtt else 0.,
                      p95_ms=rtt[math.ceil(len(rtt) * .95)-1] if rtt else 0.,
                      max_ms=max(rtt, default=0.), timeouts=port.stats.timeouts, usb=asdict(port.stats))
        port.close()
        # Snapshot after a fault stays stale while the web process can still reply.
        if fault and b.pi_up:
            self.advance(.25)
            result['age_after_250ms'] = controller.snapshot()['age_ms']
        return result

    def run(self):
        results = [self.run_panel(i, panel) for i, panel in enumerate(self.panels)]
        if self.case in LONG:
            h = self.archive['history_only']
            for k in range(h['samples']):
                t = h['first_s'] + k * (h['last_s'] - h['first_s']) / (h['samples'] - 1)
                self.advance(t - self.boards.clock)
                self.modelled_history.append(hex(self.boards.flags))
        if self.boards.clock < self.end:
            self.advance(self.end - self.boards.clock)
        self.sample()
        title, description = CASES[self.case]
        return dict(case=self.case, firmware='hex' if self.instruction_level else 'native',
                    title=title, description=description, panels=results,
                    samples=self.samples, power=self.boards.summary(), events=self.boards.events,
                    config=asdict(self.boards.cfg),
                    loads=[dict(t=t, **asdict(d)) for t, d in self.steps],
                    history_count=len(self.modelled_history),
                    history_matches=self.modelled_history.count(self.archive['history_only']['flags']),
                    avr=self.frames)


def simulate(case, *, archive=None, config=BENCH, log_path=None, firmware='native'):
    if case not in CASES:
        raise ValueError(case)
    if firmware not in ('native', 'hex'):
        raise ValueError(firmware)
    if case == 'avr' or firmware == 'hex':
        from .avr_demo18 import AvrUno as Firmware
    else:
        from .uno_native import NativeUno as Firmware
    with Firmware() as backend:
        exp = Experience(case, archive or load_archive(), backend, config)
        if log_path is None:
            return exp.run()
        with Path(log_path).open('w', encoding='utf8', newline='') as log:
            exp.trace = csv.writer(log)
            exp.trace.writerow(('case', 'panel', 'seq', 'sent_s', 'uno_s', 'first_s', 'last_s',
                                'read_s', 'command', 'bytes', 'hex', 'timeout', 'stale_bytes',
                                'v_pi', 'v_uno', 'flags'))
            return exp.run()
