"""Regression tests for the real firmware loop using the software bench."""
import subprocess
import sys
import unittest
from pathlib import Path

BENCH = Path(sys.argv.pop(1)).resolve() if len(sys.argv) > 1 else Path("bench").resolve()
POSE = "POSE 455 1500 1117"
OFF = "OUT 0 0 0 0 0 0"
HOLD = "OUT 0 0 93 307 229 0"


class Firmware(unittest.TestCase):
    def run_lines(self, *lines):
        result = subprocess.run([str(BENCH)], input="\n".join(lines) + "\n",
                                text=True, capture_output=True, check=True, timeout=5)
        replies = result.stdout.splitlines()
        self.assertEqual(len(replies), len(lines), (lines, replies))
        return replies

    def arm(self, *lines):
        replies = self.run_lines("HELLO", "@STEP 80 162 1560 2415 100 101", "ARM", *lines)
        self.assertEqual(replies[:3], ["DEMO18 1", "OK", "OK"])
        return replies[3:]

    def test_no_startup_no_rearm(self):
        r = self.run_lines("@OUTPUT", "ARM", POSE, "HELLO", "ARM", "@OUTPUT",
                           "STOP", "STOP", "ARM", "STATUS", "@OUTPUT")
        self.assertEqual(r[:9], [OFF, "ERR STATE", "ERR STATE", "DEMO18 1", "OK",
                                 OFF, "OK", "OK", "ERR STATE"])
        self.assertTrue(r[9].startswith("S DONE "))
        self.assertEqual(r[10], OFF)

    def test_scan_order_and_hold(self):
        r = self.arm("STATUS", POSE, "@OUTPUT", "DONE", "@OUTPUT", "STATUS",
                     "PING", "STOP", "@OUTPUT")
        self.assertEqual(r[0].split()[3:], "162 1560 2415 100 101 0 0".split())
        self.assertEqual(r[1:5], ["OK", HOLD, "OK", HOLD])
        self.assertTrue(r[5].startswith("S HOLD "))
        self.assertEqual(r[6:], ["OK", "OK", OFF])

    def test_approach_turn_release(self):
        r = self.arm(POSE, "DRIVE 25 400 5000", "@STEP 100 162 1560 2415 145 145",
                     "@OUTPUT", "BRAKE", "@OUTPUT", "POSE 473 1500 1087",
                     "TURN 1350 100", "@STEP 99 175 1560 2445 145 145", "@OUTPUT",
                     "@STEP 1 175 1560 2445 145 145", "@OUTPUT", POSE, "DONE",
                     "@OUTPUT", "STOP", "@OUTPUT")
        self.assertEqual(r[3:7], ["OUT 63 63 93 307 229 0", "OK", HOLD, "OK"])
        self.assertEqual(r[9], "OUT 0 0 97 307 223 277")
        self.assertEqual(r[11:], ["OUT 0 0 97 307 223 0", "OK", "OK", HOLD, "OK", OFF])

    def test_limit_first_encoder_relative_to_start(self):
        for pair in ["135 131", "130 136"]:
            r = self.arm("DRIVE 20 35 1000", f"@STEP 100 0 0 0 {pair}",
                         "@OUTPUT", "WHY", "STATUS", "DRIVE 20 35 1000", "@OUTPUT")
            self.assertEqual(r[2:4], [OFF, "NONE"])
            self.assertTrue(r[4].startswith("S ARMED "))
            self.assertEqual(r[5:], ["ERR DRIVE", OFF])

    def test_both_encoder_faults_stall_and_timeout(self):
        for moves, fault in [
                (["@STEP 100 0 0 0 96 101"], "REVERSE"),
                (["@STEP 100 0 0 0 100 97"], "REVERSE"),
                (["@STEP 100 0 0 0 133 101"], "SKEW"),
                (["@STEP 100 0 0 0 100 134"], "SKEW"),
                (["@STEP 200 0 0 0 100 101", "PING", "@STEP 250 0 0 0 100 101"], "STALL"),
                (["@STEP 200 0 0 0 120 121", "PING", "@STEP 300 0 0 0 150 151"], "TIME")]:
            with self.subTest(fault=fault):
                r = self.arm("DRIVE 20 410 500", *moves, "STATUS", "WHY", "@OUTPUT")
                self.assertTrue(r[-3].startswith("S FAULT "))
                self.assertEqual(r[-2:], [fault, OFF])

    def test_invalid_repeated_and_interleaved_commands(self):
        for lines in [
                ["DRIVE 41 400 5000"], ["DRIVE 20 621 5000"], ["DRIVE 20 400 5001"],
                ["DRIVE 20 400 500", POSE], ["DRIVE 20 400 500", "TURN 1300 100"],
                ["TURN 1000 2501"], ["TURN 999 100"], ["TURN 1500 101x"],
                ["TURN 1400 100", "@STEP 120 162 1560 2415 100 101", "TURN 1400 100"],
                ["POSE -1 1500 1117"], ["POSE 449 9999999999999 1117"],
                ["POSE 449 1981 1117"], ["POSE 449 1500 2200"], ["POSE 449 1500 1117 1"],
                ["POSE 449 1500 1117\x00X"], ["A"*64 + "DRIVE 20 400 500"],
                ["POSE 501 1500 1117"], ["POSE 449 1500 875"],
                [POSE, "@STEP 80 162 1560 2415 100 101", "POSE 455 1501 1117"],
                [POSE, POSE], [POSE, "@STEP 80 162 1560 2415 100 101", "POSE 491 1500 1117"],
                [POSE, "DONE", POSE], [POSE, "ARM"]]:
            with self.subTest(lines=lines):
                r = self.arm(*lines, "@OUTPUT", "STATUS")
                self.assertTrue(r[-3].startswith("ERR "), r)
                self.assertEqual(r[-2], OFF)
                self.assertTrue(r[-1].startswith("S FAULT "))

    def test_reconnect_and_late_heartbeat(self):
        for commands, why in [(["HELLO"], "RECONNECT"),
                              (["@STEP 350 162 1560 2415 100 101", "PING"], "WATCHDOG"),
                              (["DONE", "@STEP 350 162 1560 2415 100 101"], "WATCHDOG")]:
            r = self.arm(POSE, "TURN 1350 1200", *commands, "WHY", "ARM", "@OUTPUT")
            self.assertEqual(r[-3:], [why, "ERR STATE", OFF])

    def test_adc_missing_before_motion_and_short_dropout(self):
        r = self.run_lines("HELLO", "ARM", POSE, "WHY", "@OUTPUT")
        self.assertEqual(r[2:], ["ERR ADC", "ADC", OFF])
        r = self.arm(POSE, "@MISSING 0 1", "@STEP 120 162 1560 2415 100 101",
                     "PING", "@MISSING 0 0", "@STEP 100 162 1560 2415 100 101",
                     "@OUTPUT", "@MISSING 0 1", "PING", "@STEP 260 162 1560 2415 100 101",
                     "WHY", "@OUTPUT")
        self.assertEqual(r[6], HOLD)
        self.assertEqual(r[-2:], ["ADC", OFF])

    def test_broken_bus_does_not_claim_off(self):
        r = self.arm(POSE, "@MISSING 1 0", "STOP", "WHY", "@OUTPUT",
                     "@MISSING 0 0", "@STEP 100 162 1560 2415 100 101",
                     "STATUS", "@OUTPUT", "ARM")
        self.assertEqual(r[2:5], ["ERR OFF", "OFF", HOLD])
        self.assertTrue(r[7].startswith("S FAULT "))
        self.assertEqual(r[-2:], [OFF, "ERR STATE"])


if __name__ == "__main__":
    unittest.main(verbosity=2)
