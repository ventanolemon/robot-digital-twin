"""Exercise the Pi logger without opening a port or importing pyserial."""

import csv
import io
import sys
import unittest
from contextlib import redirect_stderr
from types import SimpleNamespace
from unittest.mock import patch

from lab_near.direct_arm import measure


class SerialDouble:
    def __init__(self):
        self.at = 0
        self.queue = [b"READY ALL OFF\r\n"]
        self.commands = []
        self.ch, self.value = "CH4", "OFF"
        self.missing_adc = self.bad_readback = self.no_ack = False
        self.until = None
        self.end_fault = None
        self.events = []

    def write(self, data):
        command = data.decode("ascii").strip()
        self.commands.append(command)
        self.events.append((self.at, command))
        if command == "OFF":
            self.value = "OFF"
            self.until = None
            self.queue.append(b"OK ALL OFF\r\n")
        elif command == "MASK":
            self.queue.append(b"OFFMASK 15\r\n")
        elif command == "MASK9":
            mask = 31 if self.value == "OFF" else 15
            self.queue.append(f"OFFMASK9 {mask}\r\n".encode())
        elif command == "ADC ON":
            self.queue.append(b"OK ADC ON\r\n")
        elif command == "?":
            text = f"PCA mode1=32 pre=121 {self.ch}={self.value}\r\n"
            self.queue.extend([text[:7].encode(), text[7:].encode()])
        else:
            self.ch, us, *duration = command.split()
            if duration:
                self.until = self.at + int(duration[0])
            ticks = round(int(us) / 4.88)
            self.value = f"{ticks + int(self.bad_readback)} ticks"
            if not self.no_ack:
                self.queue.append(f"OK {self.ch} {us} us ticks={ticks} ms={self.at}\r\n".encode())
        return len(data)

    def readline(self):
        self.at += 10
        if self.queue:
            return self.queue.pop(0)
        if self.until is not None and self.at >= self.until:
            self.until = None
            self.events.append((self.at, "END"))
            if self.end_fault == "error":
                return b"ERR PCA END\r\n"
            self.value = "OFF"
            if self.end_fault != "missing":
                return f"END {self.ch} ms={self.at}\r\n".encode()
        if self.missing_adc:
            return b"ADC unavailable\r\n"
        return f"T {self.at} A0=2144/402 A1=-16/-3 A2=8352/1566\r\n".encode()


class MeasurementTest(unittest.TestCase):
    def setUp(self):
        self.port = SerialDouble()
        self.raw = io.StringIO()
        self.csv = io.StringIO()
        self.args = SimpleNamespace(channel=8, pulses=[1500, 1530], hold_ms=80, timed=False,
                                    baseline_ms=60, tail_ms=50)

    def session(self):
        with patch.object(measure.time, "monotonic", lambda: self.port.at / 1000):
            measure.Session(self.port, self.raw, self.csv).run(self.args)

    def test_session(self):
        self.session()
        self.assertEqual(self.port.commands, ["OFF", "?", "MASK", "ADC ON", "CH8 1500", "?",
                                              "CH8 1530", "?", "OFF", "?", "MASK"])
        rows = list(csv.DictReader(io.StringIO(self.csv.getvalue())))
        self.assertEqual(rows[0]["phase"], "baseline")
        self.assertEqual(rows[-1]["phase"], "tail")
        self.assertEqual(rows[-1]["pulse_us"], "")
        holds = [r for r in rows if r["phase"] == "hold"]
        self.assertEqual({r["pulse_us"] for r in holds}, {"1500", "1530"})
        self.assertTrue(all(r["A1_mV"] == "-3" and r["channel"] == "8" for r in holds))
        self.assertIn("PCA mode1=32 pre=121 CH8=OFF", self.raw.getvalue())

    def test_timed_ch9(self):
        self.args.channel = 9
        self.args.pulses = [815]
        self.args.hold_ms = 140
        self.args.timed = True
        self.session()
        self.assertIn("CH9 815 140", self.port.commands)
        self.assertIn("OFFMASK9 15", self.raw.getvalue())
        self.assertEqual(self.port.commands[-3:], ["OFF", "?", "MASK9"])

    def test_no_adc(self):
        self.port.missing_adc = True
        self.session()
        self.assertIn("CH8 1530", self.port.commands)
        self.assertEqual(self.port.commands[-3:], ["OFF", "?", "MASK"])
        self.assertIn("ADC unavailable", self.raw.getvalue())

    def test_no_reset_passive(self):
        self.port.queue.clear()
        self.args.pulses = []
        self.session()
        self.assertEqual(self.port.commands, ["OFF", "?", "MASK", "ADC ON", "OFF", "?", "MASK"])
        self.assertNotIn(",boot,", self.csv.getvalue())

    def test_boot_ignores_old_lines_and_accepts_glued_ready(self):
        self.port.queue = [b"T 99999 A0=1/1 A1=2/2 A2=3/3\n", b"ERR PCA END\r\n",
                           b"\xff123READY ALL OFF\r\n"]
        self.session()
        self.assertIn("T 99999", self.raw.getvalue())
        self.assertNotIn("99999", self.csv.getvalue())
        self.assertEqual(self.port.events[0], (30, "OFF"))

    def test_timed_steps(self):
        self.args.timed = True
        self.args.hold_ms = 120
        self.session()
        events = self.port.events
        self.assertEqual([cmd for _, cmd in events], [
            "OFF", "?", "MASK", "ADC ON", "CH8 1500 120", "?", "END",
            "CH8 1530 120", "?", "END", "OFF", "?", "MASK"])
        self.assertGreaterEqual(events[6][0] - events[5][0], 100)
        rows = list(csv.DictReader(io.StringIO(self.csv.getvalue())))
        gaps = [r for r in rows if r["phase"] == "gap"]
        self.assertTrue(gaps)
        self.assertTrue(all(not r["pulse_us"] and not r["cmd_uno_ms"] for r in gaps))
        self.assertIn("END CH8 ms=", self.raw.getvalue())

    def test_short_timed_queries_only_after_end(self):
        self.args.timed = True
        self.args.hold_ms = 30
        self.args.pulses = [1500]
        self.session()
        self.assertEqual([cmd for _, cmd in self.port.events], [
            "OFF", "?", "MASK", "ADC ON", "CH8 1500 30", "END", "?", "OFF", "?", "MASK"])

    def test_missing_end(self):
        self.args.timed = True
        self.port.end_fault = "missing"
        with self.assertRaisesRegex(RuntimeError, "No reply matching END"):
            self.session()
        self.assertEqual(self.port.commands[-3:], ["OFF", "?", "MASK"])
        self.assertEqual(len([cmd for cmd in self.port.commands if cmd.startswith("CH")]), 1)

    def test_pca_end_error(self):
        self.args.timed = True
        self.port.end_fault = "error"
        with self.assertRaisesRegex(RuntimeError, "ERR PCA END"):
            self.session()
        self.assertEqual(self.port.commands[-3:], ["OFF", "?", "MASK"])

    def test_timed_duration_limits(self):
        for hold in (29, 30, 5000, 5001):
            argv = ["measure.py", "--port", "fake", "--out", "fake", "--timed",
                    "--hold-ms", str(hold), "--channel", "8", "--pulses", "1500"]
            with patch.object(sys, "argv", argv), redirect_stderr(io.StringIO()):
                if hold in (30, 5000):
                    self.assertEqual(measure.parse_args().hold_ms, hold)
                else:
                    with self.assertRaises(SystemExit):
                        measure.parse_args()

    def test_low_end_is_only_for_timed_shoulder_trials(self):
        for ch, pulse, hold, accept in [
            (4, 449, 300, True), (4, 448, 150, False), (4, 480, 301, False),
            (4, 480, None, False), (6, 499, 100, False), (8, 449, 80, False),
            (9, 760, 30, True), (9, 1980, 300, True), (9, 1981, 150, False),
            (9, 1000, None, False), (9, 1000, 301, False), (9, 759, 100, False),
            (11, 480, 150, False), (6, 500, None, True),
        ]:
            argv = ["measure.py", "--port", "fake", "--out", "fake",
                    "--channel", str(ch), "--pulses", str(pulse)]
            if hold:
                argv.extend(["--timed", "--hold-ms", str(hold)])
            with patch.object(sys, "argv", argv), redirect_stderr(io.StringIO()):
                if accept:
                    self.assertEqual(measure.parse_args().pulses, [pulse])
                else:
                    with self.assertRaises(SystemExit):
                        measure.parse_args()

    def test_wrong_register(self):
        self.port.bad_readback = True
        with self.assertRaisesRegex(RuntimeError, "Unexpected PCA state"):
            self.session()
        self.assertNotIn("CH8 1530", self.port.commands)
        self.assertEqual(self.port.commands[-3:], ["OFF", "?", "MASK"])

    def test_timeout(self):
        self.port.no_ack = True
        with self.assertRaisesRegex(RuntimeError, "No reply"):
            self.session()
        self.assertEqual(self.port.commands[-3:], ["OFF", "?", "MASK"])
