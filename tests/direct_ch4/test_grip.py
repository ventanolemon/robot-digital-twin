"""Check CH6 decisions and serial traffic against a clocked, in-memory Uno."""

import csv
import io
import unittest
from contextlib import redirect_stdout
from unittest.mock import patch

from lab_near.direct_arm import grip, measure


class GripPort:
    """Supply a new settled position only after the Uno's timed END."""

    def __init__(self):
        self.at = 0
        self.queue = [b"READY ALL OFF\r\n"]
        self.commands = []
        self.pulses = []
        self.positions = [1869, 1920, 1920]
        self.completed = 0
        self.channel = "CH4"
        self.until = None
        self.ticks = None
        self.fault = None

    def write(self, data):
        command = data.decode("ascii").strip()
        self.commands.append(command)
        if command == "OFF":
            self.until = None
            reply = "OK ALL OFF"
        elif command == "MASK":
            failed = self.fault == "bad_mask" or (self.fault == "bad_end_mask" and self.completed)
            mask = 13 if self.until is not None or failed else 15
            reply = f"OFFMASK {mask}"
        elif command == "ADC ON":
            reply = "OK ADC ON"
        elif command == "?":
            ticks = self.ticks
            if self.until is not None and self.fault == "readback":
                ticks += 1
            value = "OFF" if self.until is None else f"{ticks} ticks"
            reply = f"PCA mode1=32 pre=121 {self.channel}={value}"
        else:
            if self.until is not None:
                raise AssertionError("New pulse while the previous command is active")
            channel, pulse, duration = command.split()
            us, ms = int(pulse), int(duration)
            if channel != "CH6" or not 500 <= us <= 2500 or not 30 <= ms <= 5000:
                raise AssertionError(f"Unexpected movement command: {command}")
            self.pulses.append(us)
            self.channel = channel
            self.until = self.at + ms
            self.ticks = (us * 25 + 61) // 122
            reply = f"OK {channel} {us} us ticks={self.ticks} ms={self.at}"
        self.queue.append((reply + "\r\n").encode("ascii"))
        return len(data)

    def readline(self):
        self.at += 5
        if self.at > 30000:
            raise AssertionError("Session did not finish within 30 simulated seconds")
        if self.queue:
            return self.queue.pop(0)
        if self.until is not None and self.at >= self.until:
            self.until = None
            self.completed += 1
            if self.fault == "missing_end":
                return b""
            return f"END CH6 ms={self.at}\r\n".encode("ascii")
        if self.at % 50:
            return b""
        if self.fault == "missing_baseline" or (self.completed and self.fault == "lost_adc"):
            return b"ADC unavailable\r\n"
        mv = self.positions[min(self.completed, len(self.positions) - 1)]
        if self.completed and self.fault == "unstable":
            mv += (self.at // 50 % 5) * 45
        raw = mv * 16 // 3
        if self.completed and self.fault == "bad_conversion":
            raw += 1600
        return f"T {self.at} A0=832/156 A1=3760/705 A2={raw}/{mv}\r\n".encode("ascii")


class GripTest(unittest.TestCase):
    def setUp(self):
        self.port = GripPort()
        self.raw = io.StringIO()
        self.samples = io.StringIO()

    def close_grip(self, max_steps=4):
        with patch.object(measure.time, "monotonic", lambda: self.port.at / 1000), \
                redirect_stdout(io.StringIO()):
            session = grip.GripSession(self.port, self.raw, self.samples)
            return session.close_until_stop(max_steps=max_steps)

    def assert_stopped(self, count):
        self.assertIsNone(self.port.until)
        self.assertEqual(len(self.port.pulses), count)
        self.assertEqual(self.port.commands[-3:], ["OFF", "?", "MASK"])
        self.assertIn("OFFMASK 15", self.raw.getvalue())
        if count:
            first = next(i for i, cmd in enumerate(self.port.commands) if cmd.startswith("CH"))
            self.assertIn("MASK", self.port.commands[:first])
            self.assertIn("ADC ON", self.port.commands[:first])

    def test_first_plateau_stops_without_another_command(self):
        self.assertEqual(self.close_grip(), "NO_PROGRESS")
        self.assert_stopped(2)
        self.assertEqual(self.port.completed, 2)
        self.assertLess(self.port.pulses[1], self.port.pulses[0])
        self.assertEqual(self.raw.getvalue().count("OFFMASK 15"), 4)
        rows = list(csv.DictReader(io.StringIO(self.samples.getvalue())))
        self.assertEqual({row["A2_mV"] for row in rows}, {"1869", "1920"})
        self.assertEqual({row["A2_raw"] for row in rows}, {"9968", "10240"})

    def test_stationary_from_start(self):
        self.port.positions = [1869]
        self.assertEqual(self.close_grip(), "NO_START")
        self.assert_stopped(1)

    def test_ring_sequence_from_g08_g09(self):
        # Replay the actual settled A2 values. The bench used two sessions.
        self.port.positions = [2589, 2625, 2664, 2685, 2718, 2754, 2754]
        self.assertEqual(self.close_grip(max_steps=10), "NO_PROGRESS")
        self.assertEqual(self.port.pulses, [937, 907, 877, 847, 820, 800])
        self.assert_stopped(6)

    def test_last_contact_probe_does_not_repeat(self):
        self.port.positions = [2754, 2754]
        self.assertEqual(self.close_grip(), "NO_START")
        self.assertEqual(self.port.pulses, [800])
        self.assert_stopped(1)

    def test_reopening_from_g04_is_not_a_new_approach(self):
        self.port.positions = [2349, 1437]
        self.assertEqual(self.close_grip(), "REVERSED")
        self.assert_stopped(1)

    def test_implausible_forward_jump(self):
        self.port.positions = [1869, 2400]
        self.assertEqual(self.close_grip(), "JUMP")
        self.assert_stopped(1)

    def test_a_single_adc_increment_is_not_enough_for_another_step(self):
        self.port.positions = [1869, 1920, 1923]
        self.assertEqual(self.close_grip(), "NO_PROGRESS")
        self.assert_stopped(2)

    def test_feedback_in_wrong_direction(self):
        self.port.positions = [1869, 1818]
        self.assertEqual(self.close_grip(), "REVERSED")
        self.assert_stopped(1)

    def test_step_limit_even_with_progress(self):
        self.port.positions = [1869, 1920, 1971, 2022]
        self.assertEqual(self.close_grip(max_steps=2), "STEP_LIMIT")
        self.assert_stopped(2)

    def test_position_at_limit_never_moves(self):
        self.port.positions = [grip.POSITION[-1][0]]
        self.assertEqual(self.close_grip(), "TRAVEL_LIMIT")
        self.assert_stopped(0)

    def test_reaching_limit_with_progress_stops_immediately(self):
        limit = grip.POSITION[-1][0]
        self.port.positions = [limit - 51, limit]
        self.assertEqual(self.close_grip(), "TRAVEL_LIMIT")
        self.assert_stopped(1)

    def test_missing_baseline_never_moves(self):
        self.port.fault = "missing_baseline"
        with self.assertRaises(RuntimeError):
            self.close_grip()
        self.assert_stopped(0)

    def test_invalid_feedback_or_link_failure_aborts_after_one_step(self):
        for fault in ("unstable", "lost_adc", "readback", "missing_end", "bad_conversion"):
            with self.subTest(fault=fault):
                self.port = GripPort()
                self.port.fault = fault
                self.raw = io.StringIO()
                self.samples = io.StringIO()
                with self.assertRaises(RuntimeError):
                    self.close_grip()
                self.assert_stopped(1)

    def test_bad_offmask_prevents_any_movement(self):
        self.port.fault = "bad_mask"
        with self.assertRaises(RuntimeError):
            self.close_grip()
        self.assertEqual(self.port.pulses, [])
        self.assertEqual(self.port.commands[-3:], ["OFF", "?", "MASK"])
        self.assertIn("OFFMASK 13", self.raw.getvalue())

    def test_bad_offmask_after_end_prevents_another_step(self):
        self.port.fault = "bad_end_mask"
        with self.assertRaisesRegex(RuntimeError, "OFF NOT CONFIRMED"):
            self.close_grip()
        self.assertEqual(len(self.port.pulses), 1)
        self.assertEqual(self.port.commands[-3:], ["OFF", "?", "MASK"])
        self.assertIn("OFFMASK 13", self.raw.getvalue())

    def test_progress_window_cannot_span_a_gap_or_reused_samples(self):
        readings = [1869, 1869, 1872, 1872, 1869]
        self.assertEqual(grip.settled(list(zip([50, 100, 150, 200, 250], readings))), 1869)
        self.assertIsNone(grip.settled(list(zip([50, 100, 150, 700, 750], readings))))
        self.assertIsNone(grip.settled(list(zip([50, 100, 150, 150, 200], readings))))
