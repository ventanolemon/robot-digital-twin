"""Isolated tests against the original native DEMO18 bench. No hardware."""

import subprocess
import unittest

from twin.uno_native import NativeUno, build_bench

ADC = (378, 3285, 2277)
EMPTY = b"S IDLE 0 -1 -1 -1 0 0 0 0\n"
OFF = (0,) * 6


class NativeUnoTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        try:
            cls.bench = build_bench()
        except FileNotFoundError as exc:
            raise unittest.SkipTest(str(exc)) from exc

    def setUp(self):
        self.board = NativeUno()
        self.addCleanup(self.board.close)

    def test_same_lines_as_unbatched_firmware(self):
        # Compare the adapter with one @STEP for every segment, especially
        # around ADC samples and encoders changing after a steady interval.
        raw = ["HELLO"]
        expected = [0]
        observed = [self.board.exchange(b"HELLO\n").strip()]
        for sequence in [
            [(1, ADC, (0, 0))] * 80,
            [(25, ADC, (5, 3)), (16, ADC, (5, 3)), (0, ADC, (6, 4))],
            [(12, ADC, (6, 4)), (26, (459, 3282, 2265), (6, 4))],
            [(19, ADC, (6, 4)), (5, ADC, (-4, 6)), (80, ADC, (0, 0))],
        ]:
            for dt, values, counts in sequence:
                raw.append("@STEP %d %d %d %d %d %d" % (dt, *values, *counts))
                self.board.step(dt, values, counts)
            expected.append(len(raw))
            raw.append("STATUS")
            observed.append(self.board.exchange(b"STATUS\n").strip())
        bench = subprocess.run([str(self.bench)], input=("\n".join(raw) + "\n").encode(),
                               capture_output=True, timeout=5, check=True)
        replies = bench.stdout.splitlines()
        self.assertEqual(observed, [replies[i] for i in expected])
        self.assertEqual(observed[1].split()[3:6], [b"378", b"3285", b"2277"])

    def test_restart_isolated_and_disarmed(self):
        u = self.board
        self.assertEqual(u.exchange(b"HELLO\r\n"), b"DEMO18 1\n")
        u.step(80, (162, 1560, 2415))
        self.assertEqual(u.exchange(b"ARM\n"), b"OK\n")
        self.assertEqual(u.exchange(b"POSE 455 1500 1117\n"), b"OK\n")
        with NativeUno() as other:
            self.assertEqual(other.exchange(b"STATUS\n"), EMPTY)
            self.assertEqual(u.outputs(), (0, 0, 93, 307, 229, 0))
        u.step(120, ADC, (100, 101))
        u.reset()
        self.assertEqual(u.outputs(), OFF)
        self.assertEqual(u.exchange(b"STATUS\n"), EMPTY)
        self.assertEqual(u.exchange(b"ARM\n"), b"ERR STATE\n")

    def test_watchdog_and_missing_adc(self):
        u = self.board
        u.exchange(b"HELLO\n")
        u.step(80, ADC)
        self.assertEqual(u.exchange(b"ARM\n"), b"OK\n")
        u.step(350, ADC)
        self.assertEqual(u.exchange(b"WHY\n"), b"WATCHDOG\n")
        self.assertEqual(u.outputs(), OFF)
        u.reset()
        u.step(80, ADC)
        u.missing(adc=True)
        u.step(250, ADC)
        self.assertEqual(u.exchange(b"STATUS\n").split()[3:6], [b"-1"] * 3)
        u.missing()
        u.step(80, ADC)
        self.assertEqual(u.exchange(b"STATUS\n").split()[3:6], [b"378", b"3285", b"2277"])

    def test_pending_and_invalid_frames(self):
        u = self.board
        for line in (b"@OUTPUT\n", b"STATUS\nARM\n", b"\n", b"HELLO"):
            with self.assertRaises(ValueError):
                u.exchange(line)
        for args in [(-1, ADC), (60001, ADC), (2, (1, 2)), (1, (0, 1, 6144)),
                     (50000, ADC, (2**30, 0))]:
            with self.assertRaises(ValueError):
                u.step(*args)
        self.assertEqual(u.exchange(b"STATUS\n"), EMPTY)
        # Invalid firmware frames are still passed to the sketch's parser.
        self.assertEqual(u.exchange(b"POSE\x00\n"), b"ERR LINE\n")
        u.close()
        with self.assertRaises(RuntimeError):
            u.exchange(b"STATUS\n")

    def test_child_failure_is_explicit(self):
        u = self.board
        child = u._child
        child.kill()
        child.wait(timeout=3)
        with self.assertRaises((RuntimeError, OSError)):
            u.exchange(b"HELLO\n")
        self.assertTrue(child.stdin.closed and child.stdout.closed)
        u.reset()
        self.assertEqual(u.exchange(b"STATUS\n"), EMPTY)
