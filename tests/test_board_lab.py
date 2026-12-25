"""Offline tests of the energy, firmware, and monitor boundary."""
from dataclasses import replace
import json
import tempfile
import unittest
from pathlib import Path

from run_board_lab import export
from twin.boards import BENCH, BoardConfig, Boards, Demand
from twin.demo18_lab import Experience, load_archive, simulate
from twin.twin import Twin, load_model
from twin.uno_native import NativeUno


class Loads(unittest.TestCase):
    def setUp(self):
        self.model = load_model()
        self.b = Boards(self.model)

    def test_equivalent_to_control_branch_of_mna(self):
        for load in [Demand(), Demand(camera=True), Demand(cores=3.2, usb_ohm=.5),
                     Demand(cores=1., extra_a=.5, source_drop_v=.3)]:
            t = Twin(self.model, 'ont', board_config=BoardConfig())
            t.pi.mute = True
            t.uno.next_tel = [1.] * 3
            b = Boards(self.model)
            t.boards.load = b.load = load
            for _ in range(12):
                t.step()
                b.passive_step(t.dt)
                for key in ('v_pi', 'v_uno', 'v_out'):
                    self.assertAlmostEqual(getattr(b, key), getattr(t.boards, key), places=8)
            self.assertAlmostEqual(t.boards.j['source'], b.j['source'])

    def test_isolated_supplies_match_idle_rail(self):
        for cfg in (BENCH, replace(BENCH, adapter_limit_a=1., cable_r=.25)):
            t = Twin(self.model, 'ont', board_config=cfg)
            b = Boards(self.model, cfg)
            t.pi.mute = True
            t.uno.next_tel = [1.] * 3
            b.load = t.boards.load = Demand(camera=True)
            for step in range(30):
                if step == 5:
                    b.load = t.boards.load = Demand(camera=True, arm_a=1.25)
                t.step()
                b.passive_step(t.dt)
                self.assertAlmostEqual(b.v_pi, t.boards.v_pi, places=8)
                self.assertAlmostEqual(b.v_uno, t.boards.v_uno, places=8)
                self.assertAlmostEqual(t.battery.i_dis, 0., places=7)
            self.assertGreater(t.boards.arm_j, 0.)
            self.assertLess(t.boards.min_arm_v, 4.9)
            self.assertAlmostEqual(t.energy_j, t.boards.j['source'] + t.boards.arm_j)

    def test_phone_adapter_and_independent_arm(self):
        a, b = Boards(self.model, BENCH), Boards(self.model, BENCH)
        a.load = Demand(arm_a=1.8)
        a.passive_step(.2)
        b.passive_step(.2)
        self.assertEqual(a.v_pi, b.v_pi)
        self.assertLess(a.v_arm, b.v_arm)
        c = simulate('charger')
        self.assertEqual(c['power']['flags'], '0x50005')
        self.assertEqual(c['panels'][0]['phase'], 'monitor')

    def test_usb_energy_includes_encoders_if_wired(self):
        for variant in ('v6', 'ont'):
            tw = Twin(self.model, variant, board_config=BoardConfig())
            tw.step()
            b = tw.boards
            self.assertAlmostEqual(b.current.usb, (b.v_pi - b.v_uno) /
                                   (tw.usb_cable.r + tw.P('uno.polyfuse_r')))
            self.assertAlmostEqual(b.current.total, (b.v_out - b.v_pi) / tw.inlet.r)

    def test_energy_and_memory_pressure(self):
        b = self.b
        b.load = Demand(camera=True, cores=3.2, mem_mib=560)
        for _ in range(100):
            b.passive_step(.01)
        self.assertGreater(b.dropped, 0)
        self.assertGreater(b.max_queue, .10)
        self.assertLessEqual(b.cpu, 1)
        self.assertAlmostEqual(b.processed + b.dropped + b.backlog / b.cfg.frame_core_s,
                               b.cfg.fps)
        self.assertAlmostEqual(sum(x for k, x in b.j.items() if k != 'source'), b.j['source'])
        self.assertGreater(b.j['cable'], 0.)
        self.assertGreater(b.j['camera'], 0.)
        self.assertGreater(b.temp.t, b.p['ambient.c'])

    def test_hysteresis_without_reset(self):
        for v, flags in [(4.75, 0), (4.62, 0x50005), (4.65, 0x50005), (4.69, 0x50000)]:
            b = self.b
            b.draw(.01)
            b.finish(.01, 5., v, v-.05)
            self.assertEqual(b.flags, flags)
            self.assertTrue(b.uno_up and b.pi_up)
        self.assertAlmostEqual(self.b.uv_time, .02)

    def test_isolated_uno_reset_in_twin(self):
        t = Twin(self.model, 'ont', board_config=BoardConfig(uno_boot_s=.008))
        t.run(t.t + .030)
        t.boards.load = Demand(usb_ohm=2.8, uno_extra_a=.75)
        t.run(t.t + .020)
        self.assertFalse(t.boards.uno_up)
        self.assertTrue(t.boards.pi_up)
        self.assertEqual(t.boards.uno_resets, 1)
        t.boards.load = Demand()
        t.run(t.t + .030)
        self.assertTrue(t.boards.uno_up)
        self.assertEqual(t.uno.frames_ok, 0)
        self.assertTrue(t.pi.mute)
        self.assertEqual(t.summary()['boards']['uno_resets'], 1)

    def test_check_domain(self):
        with self.assertRaises(ValueError):
            BoardConfig(uv_v=3.)
        with self.assertRaises(ValueError):
            Demand(cores=float('nan'))
        self.b.load = Demand(source_drop_v=6)
        with self.assertRaises(ArithmeticError):
            self.b.passive_step(.01)


class Monitor(unittest.TestCase):
    def test_compute_delay_is_not_line_loss(self):
        for case in ('cpu', 'inlet', 'host_delay'):
            result = simulate(case)
            p = result['panels'][0]
            self.assertEqual(p['phase'], 'monitor')
            self.assertEqual(p['timeouts'], 0)
            self.assertGreater(p['status_count'], 10)
            self.assertGreater(p['last_bytes'], 0)
            self.assertGreater(p['first_ms'], 0.)
            self.assertLessEqual(p['elapsed_ms'], p['max_ms'] + 1e-8)
            if case == 'inlet':
                self.assertEqual(p['flags'], '0x50005')
            elif case == 'cpu':
                self.assertGreater(result['power']['drops'], 0)
            else:
                self.assertGreaterEqual(p['max_ms'], 120 - 1e-7)

    def test_different_reset_paths(self):
        uno = simulate('uno_reset')
        pi = simulate('pi_reset')
        for r in (uno, pi):
            self.assertEqual(r['panels'][0]['phase'], 'fault')
            self.assertTrue(r['power']['pi_up'] and r['power']['uno_up'])
        self.assertEqual(uno['power']['pi_resets'], 0)
        self.assertEqual(uno['power']['uno_resets'], 1)
        self.assertEqual(uno['panels'][0]['flags'], '0x0')
        self.assertEqual(uno['panels'][0]['timeouts'], 1)
        self.assertEqual(pi['power']['pi_resets'], 1)
        self.assertEqual(pi['panels'][0]['usb']['disconnects'], 1)

    def test_observation_only(self):
        with NativeUno() as device:
            exp = Experience('cpu', load_archive(), device)
            from twin.demo18_lab import MonitorPort
            with self.assertRaises(ValueError):
                MonitorPort(exp).write(b'ARM\n')

    def test_archived_windows_and_causal_controls(self):
        archive = load_archive()
        runs = [simulate(case, archive=archive) for case in ('control', 'warnings', 'replay')]
        for run in runs:
            self.assertEqual(len(run['panels']), 2)
            self.assertEqual(run['power']['pi_resets'] + run['power']['uno_resets'], 0)
            for i, p in enumerate(run['panels']):
                self.assertGreater(p['status_count'], 1000)
                if run['case'] != 'replay':
                    self.assertEqual(p['phase'], 'monitor')
                    self.assertGreater(p['duration_s'], p['expected_s'])
                else:
                    self.assertEqual(p['error'], 'Нет полного ответа Uno на STATUS')
                    self.assertEqual(p['timeouts'], 1)
                    self.assertEqual(p['last_bytes'], (0, 12)[i])
                    self.assertEqual(p['age_after_250ms'] - p['last_age_ms'], 250)
                    self.assertLess(abs(p['duration_s'] - p['expected_s']), .05)
                    self.assertEqual(p['flags'], ('0x50005', '0x50000')[i])
            if run['case'] != 'control':
                self.assertEqual(run['history_matches'], 520)
                self.assertAlmostEqual(run['power']['uv_s'], 203.619892, places=5)
        with tempfile.TemporaryDirectory() as tmp:
            export(Path(tmp), runs, archive, BENCH)
            self.assertIn('DEMO18', (Path(tmp)/'report.html').read_text(encoding='utf8'))
            self.assertEqual(len(json.loads((Path(tmp)/'summary.json').read_text(encoding='utf8'))), 3)


if __name__ == '__main__':
    unittest.main()
