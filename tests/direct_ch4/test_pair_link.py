"""Exercise the paired protocol using an in-memory Uno, without pyserial."""

import io
import unittest
from unittest.mock import patch

from lab_near.direct_arm import measure, pair_link


class PairPort:
    elbow = "CH8"
    def __init__(self):
        self.at = 0
        self.commands = []
        self.replies = [b"READY ALL OFF\r\n"]
        self.ticks = {}
        self.fault = None

    def fields(self, operation):
        if not self.ticks:
            return f"CH4=OFF {self.elbow}=OFF"
        values = self.ticks.copy()
        for channel in values:
            if self.fault == f"{operation}_{channel}":
                values[channel] += 1
        return " ".join(f"{ch}={ticks}" for ch, ticks in values.items())

    def write(self, data):
        command = data.decode("ascii").strip()
        self.commands.append(command)
        if command == "OFF":
            self.ticks.clear()
            reply = "OK ALL OFF"
        elif command == "?":
            value = f"{self.ticks['CH4']} ticks" if self.ticks else "OFF"
            reply = f"PCA mode1=32 pre=121 CH4={value}"
        elif command == "MASK":
            mask = 15 if not self.ticks else (8 if "CH6" in self.ticks else 10)
            if self.ticks.get("CH8") == "OFF":
                mask = 12 if "CH6" in self.ticks else 14
            if self.fault == "mask" and self.ticks:
                mask ^= 2
            reply = f"OFFMASK {mask}"
        elif command == "MASK9":
            mask = 31
            if self.ticks:
                mask = 12 if "CH6" in self.ticks else 14
                if self.ticks.get("CH9") == "OFF":
                    mask = 28 if "CH6" in self.ticks else 30
                if self.fault == "also_CH8":
                    mask &= ~4
            reply = f"OFFMASK9 {mask}"
        elif command == "ADC ON":
            reply = "OK ADC ON"
        elif command == "PAIR?":
            if self.fault == "legacy":
                reply = "ERR 500..2500 us or CH4 449..499 30..300 ms"
            elif self.fault == "end" and self.ticks:
                reply = f"END PAIR ms={self.at}"
            else:
                reply = "PAIR " + self.fields("readback")
        elif command == "PINCH?":
            reply = "PINCH CH4 CH6"
        elif command.startswith("PINCH "):
            _, shoulder, duration, jaw = command.split()
            assert duration == "250"
            self.ticks = {"CH4": (int(shoulder)*25+61)//122, self.elbow: "OFF",
                          "CH6": (int(jaw)*25+61)//122}
            reply = f"OK PAIR {self.fields('ack')} ms={self.at}"
        elif command.startswith("SENSE "):
            _, shoulder, duration = command.split()
            assert duration == "250"
            self.ticks = {"CH4": (int(shoulder)*25+61)//122, self.elbow: "OFF"}
            reply = f"OK PAIR {self.fields('ack')} ms={self.at}"
        elif command.startswith("PAIR "):
            _, shoulder, elbow, duration, *jaw = command.split()
            if duration != "250" or len(jaw) > 1:
                raise AssertionError(f"Malformed frame {command}")
            self.ticks = {
                ch: (int(us) * 25 + 61) // 122
                for ch, us in zip(("CH4", self.elbow, "CH6"), (shoulder, elbow, *jaw))
            }
            reply = f"OK PAIR {self.fields('ack')} ms={self.at}"
        else:
            raise AssertionError(f"Unexpected command {command}")
        self.replies.append((reply + "\r\n").encode("ascii"))
        return len(data)

    def readline(self):
        self.at += 5
        if self.replies:
            return self.replies.pop(0)
        if self.at % 50 == 0:
            return f"T {self.at} A0=832/156 A1=3760/705 A2=9952/1866\r\n".encode("ascii")
        return b""


class PairLinkTest(unittest.TestCase):
    def setUp(self):
        self.port = PairPort()
        clock = patch.object(measure.time, "monotonic", lambda: self.port.at / 1000)
        clock.start()
        self.addCleanup(clock.stop)
        self.raw = io.StringIO()
        self.session = pair_link.PairSession(self.port, self.raw, io.StringIO())

    def test_mounted_ch9_uses_real_readback_masks_and_carry(self):
        self.port.elbow = "CH9"
        link = self.session
        link.begin()
        self.assertEqual(link.elbow_channel, 9)
        link.issue(510, 790)
        self.assertEqual(link.setting[1], "4/9")
        link.issue(510, 790, sense=True)
        link.issue(510, 790, 875, pinch=True)
        link.keep_jaws()
        link.issue(510, 805)
        self.assertEqual(link.setting[1], "4/9/6")
        link.issue(510, 805, sense=True)
        link.off()
        masks = [line.split()[-1] for line in self.raw.getvalue().splitlines()
                 if "\tRX\tOFFMASK9 " in line]
        self.assertEqual(masks, ["31", "14", "30", "28", "12", "28", "31"])

    def test_ch9_detects_wrong_register_or_simultaneous_ch8(self):
        for fault in ("ack_CH9", "readback_CH9", "also_CH8"):
            with self.subTest(fault=fault):
                self.port = PairPort()
                self.port.elbow = "CH9"
                link = pair_link.PairSession(self.port, io.StringIO(), io.StringIO())
                link.begin()
                self.port.fault = fault
                with self.assertRaises(RuntimeError):
                    link.issue(510, 1030)
                self.assertFalse(link.enabled)
                link.off()

    def test_legacy_firmware_rejected_before_motion(self):
        self.port.fault = "legacy"
        with self.assertRaises(RuntimeError):
            self.session.begin()
        self.assertIn("PAIR?", self.port.commands)
        self.assertFalse(any(cmd.startswith("PAIR ") for cmd in self.port.commands))

    def test_issue_requires_handshake_and_off_invalidates_it(self):
        with self.assertRaises(RuntimeError):
            self.session.issue(510, 1030)
        self.session.begin()
        self.session.off()
        with self.assertRaises(RuntimeError):
            self.session.issue(510, 1030)
        self.assertFalse(any(cmd.startswith("PAIR ") for cmd in self.port.commands))

    def test_arm_remains_paired_while_grip_starts_and_stops(self):
        self.session.begin()
        self.assertIn("PAIR CH4=OFF CH8=OFF", self.raw.getvalue())
        self.assertIn("ADC ON", self.port.commands)
        first = len(self.port.commands)
        self.session.issue(449, 976)
        self.session.issue(510, 1030)
        self.session.issue(510, 1030, 1610)
        self.session.issue(510, 1030)
        self.session.off()
        commands = self.port.commands[first:]
        self.assertEqual([cmd for cmd in commands if cmd.startswith("PAIR ")], [
            "PAIR 449 976 250", "PAIR 510 1030 250", "PAIR 510 1030 250 1610",
            "PAIR 510 1030 250",
        ])
        self.assertEqual(commands[-3:], ["OFF", "?", "MASK"])
        self.assertNotIn("OFF", commands[:-3])
        self.assertEqual(commands.count("PAIR?"), 4)
        masks = [line.split()[-1] for line in self.raw.getvalue().splitlines()
                 if "\tRX\tOFFMASK " in line]
        self.assertEqual(masks[-5:], ["10", "10", "8", "10", "15"])
        self.assertIn("PAIR CH4=92 CH8=200", self.raw.getvalue())
        self.assertIn("PAIR CH4=105 CH8=211 CH6=330", self.raw.getvalue())

    def test_reject_invalid_widths_before_transmission(self):
        self.session.begin()
        for i, values in enumerate(((448, 1751), (975, 1981), (799, 1932))):
            for invalid in values:
                args = [510, 1030, 1610]
                args[i] = invalid
                with self.subTest(args=args), self.assertRaises(ValueError):
                    self.session.issue(*args)
        self.assertFalse(any(cmd.startswith("PAIR ") for cmd in self.port.commands))

    def test_inclusive_width_limits(self):
        self.session.begin()
        self.session.issue(449, 976, 800)
        self.session.issue(1750, 1980, 1931)
        self.session.off()
        self.assertIn("PAIR 449 976 250 800", self.port.commands)
        self.assertIn("PAIR 1750 1980 250 1931", self.port.commands)

    def test_sense_works_only_during_the_same_hold(self):
        link = self.session
        link.begin()
        with self.assertRaises(ValueError):
            link.issue(510, 1030, sense=True)
        link.issue(510, 1030, 1600)
        with self.assertRaises(ValueError):
            link.issue(520, 1030, sense=True)
        with self.assertRaises(ValueError):
            link.issue(510, 1030, 1500, sense=True)
        for _ in range(2):
            link.issue(510, 1030, sense=True)
            self.assertEqual(self.port.ticks, {"CH4":105,"CH8":"OFF"})
        link.issue(510, 1030)
        self.assertEqual(self.port.ticks, {"CH4":105,"CH8":211})
        link.off()

    def test_pinch_keeps_elbow_off(self):
        link = self.session
        link.begin()
        link.check_pinch()
        link.issue(1677,1830)
        with self.assertRaises(ValueError):
            link.issue(1677,1830,1053,pinch=True)
        link.issue(1677,1830,sense=True)
        with self.assertRaises(ValueError):
            link.issue(1680,1830,1053,pinch=True)
        for _ in range(2):
            link.issue(1677,1830,1053,pinch=True)
            self.assertEqual(self.port.ticks, {"CH4":344,"CH8":"OFF","CH6":216})
            self.assertEqual(link.setting[1],"4/6")
        link.issue(1677,1830,sense=True)
        self.assertNotIn("CH6",self.port.ticks)
        self.assertIn("OFFMASK 12", self.raw.getvalue())
        link.off()

    def test_transport_latches_live_width_through_elbow_reading(self):
        s=self.session
        s.begin()
        with self.assertRaises(RuntimeError):
            s.keep_jaws()
        s.issue(1720,1905)
        s.issue(1720,1905,sense=True)
        s.issue(1720,1905,875,pinch=True)
        self.assertEqual(s.keep_jaws(),875)
        start=len(self.port.commands)
        for a,b in [(1705,1905),(1220,1905),(449,1905),(449,1470),(449,981)]:
            s.issue(a,b)
            for _ in range(4):
                s.issue(a,b,sense=True)
                self.assertEqual(self.port.ticks["CH6"],pair_link.ticks(875))
        with self.assertRaises(ValueError):
            s.issue(449,981,845)
        self.assertEqual(s.carry_frames,25)
        commands=[c for c in self.port.commands[start:] if c not in ("PAIR?","MASK")]
        self.assertEqual(len(commands),25)
        self.assertTrue(all(c.startswith(("PAIR ","PINCH ")) and c.endswith(" 875")
                            for c in commands))
        s.off()
        self.assertIsNone(s.carry_us)
        self.assertEqual(self.port.ticks,{})

    def test_carry_cannot_restart_after_late_renewal(self):
        s=self.session
        s.begin()
        s.issue(1720,1905)
        s.issue(1720,1905,sense=True)
        s.issue(1720,1905,875,pinch=True)
        s.keep_jaws()
        self.port.at+=275
        with self.assertRaises(RuntimeError):
            s.issue(1700,1905)
        self.assertFalse(s.enabled)
        s.off()

    def test_retry_suppresses_feedback_until_complete_valid_scan(self):
        link = self.session
        link.begin()
        def push(t):
            link.log("RX", f"T {t} A0=832/156 A1=3760/705 A2=9952/1866")
        for t in [100,150,200]:
            push(t)
        link.log("RX","ADC unavailable")
        self.assertIsNone(link.feedback())
        push(259)
        self.assertEqual(link.feedback(), (156,705,1866))
        push(355)
        self.assertIsNone(link.feedback())
        link.log("RX","T 405 A0=832/156 A1=3760/1705 A2=9952/1866")
        self.assertIsNone(link.feedback(1))

    def test_faults_reject_frame_without_retry(self):
        for fault in ("end", "mask", "ack_CH4", "ack_CH8", "ack_CH6",
                      "readback_CH4", "readback_CH8", "readback_CH6"):
            with self.subTest(fault=fault):
                self.port = PairPort()
                session = pair_link.PairSession(self.port, io.StringIO(), io.StringIO())
                session.begin()
                self.port.fault = fault
                with self.assertRaises(RuntimeError):
                    session.issue(510, 1030, 1610)
                self.port.fault = None
                with self.assertRaises(RuntimeError):
                    session.issue(510, 1030)
                self.assertEqual(sum(c.startswith("PAIR ") for c in self.port.commands), 1)
