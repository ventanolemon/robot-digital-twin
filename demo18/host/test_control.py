"""Offline contract tests. No serial devices are opened. Run as a module."""

import os
import subprocess
import unittest
from pathlib import Path

from .control import Controller, load_profile
from .profile import checked, missing

BLANK = load_profile(Path(__file__).with_name("robot.example.json"))


def fixture():
    # Deliberately synthetic I/O for this mock only. No profile is written.
    return dict(BLANK, assembly="TEST", carry18_record="TEST",
                elbow_extended_mv=1537, elbow_hold_us=1583, drive_pwm=22,
                turn_us=1666, half_turn_ms=912)


class Port:
    """Virtual time, instrumented byte stream and deterministic bench fixture."""

    def __init__(self, bench=None):
        self.now = .08
        self.history = []
        self.commands = []
        self.pins = []
        self.left, self.right = -8, 3
        self.state = "IDLE"
        self.driving = False
        self.turn_end = 0
        self.mv = [162, 1537, 2415]
        self.request = None
        self.bad8 = 0
        self.fault, self.frozen, self.stall = False, False, False
        self.bench = None
        if bench:
            self.bench = subprocess.Popen([str(bench)], stdin=subprocess.PIPE,
                                          stdout=subprocess.PIPE, text=True)
            self.step(80)

    def line(self, cmd):
        self.bench.stdin.write(cmd + "\n")
        self.bench.stdin.flush()
        answer = self.bench.stdout.readline()
        if not answer:
            raise RuntimeError("No reply from the test bench")
        return answer.strip()

    def step(self, dt_ms):
        if self.bench:
            reply = self.line("@STEP %d %d %d %d %d %d" %
                              (dt_ms, *self.mv, self.left, self.right))
            if reply != "OK":
                raise RuntimeError(reply)

    def write(self, data):
        self.request = data.decode().strip()
        self.commands.append(self.request)
        self.history.append((self.now, self.request))
        return len(data)

    def readline(self):
        cmd = self.request
        verb, *args = cmd.split()
        answer = "OK"
        if verb == "HELLO":
            answer = "DEMO18 1"
        elif verb == "ARM":
            self.state = "ARMED"
        elif verb == "POSE":
            a, _, c = map(int, args)
            if not self.stall:
                self.mv[0] = round(165 + (a - 449) * 1539 / 1282)
            self.mv[2] = round(2415 - (c - 1117) * 549 / 493)
        elif verb == "DRIVE":
            self.driving = True
            self.end = self.left + int(args[1])
        elif verb == "TURN":
            self.turn_end = self.now + int(args[1]) / 1000
        elif verb == "BRAKE":
            self.driving = False
        elif verb == "DONE":
            self.state = "HOLD"
        elif verb == "STOP":
            self.state, self.driving, self.turn_end = "DONE", False, 0
        elif verb == "STATUS":
            ms = 1 if self.frozen else int(self.now * 25) * 40
            if getattr(self, "last_ms", None) != ms:
                self.last_ms = ms
                self.elbow = self.mv[1]
                if self.bad8 > 0:
                    self.bad8 -= 1
                    self.elbow += 75
            if self.fault:
                self.state = "FAULT"
            answer = "S %s %d %d %d %d %d %d %d %d" % (
                self.state, ms, self.mv[0], self.elbow, self.mv[2], self.left,
                self.right, self.driving, self.turn_end > self.now)
        elif verb == "WHY":
            answer = "STALL"
        else:
            raise AssertionError(cmd)
        if self.bench:
            answer = self.line(cmd)
            if verb in ("STATUS", "POSE", "TURN", "STOP", "DRIVE", "DONE"):
                out = tuple(map(int, self.line("@OUTPUT").split()[1:]))
                self.pins.append((self.now, cmd, out))
            if verb == "STATUS":
                self.driving = answer.split()[-2] == "1"
        return (answer + "\n").encode()

    def sleep(self, delay):
        self.now += delay
        if self.driving:
            self.left += 7
            self.right += 7
            if self.left >= self.end:
                self.driving = False
        self.step(round(1000 * delay))

    def close(self):
        if self.bench:
            self.bench.stdin.close()
            self.bench.stdout.close()
            self.bench.wait(timeout=2)


class Experiment:
    def __init__(self, mode="full", profile=None, bench=None):
        self.port = Port(bench)
        self.mode, self.submitted = mode, False
        self.ctrl = Controller(self.port, profile or fixture(), lambda: self.camera(),
                               lambda: self.port.now, self.sleep)
        self.snapshots = []
        self.hook = None

    def camera(self):
        return dict(t=self.port.now, near=self.port.left > 245,
                    aligned=True, lift_clear=True)

    def sleep(self, delay):
        self.port.sleep(delay)
        snap = self.ctrl.snapshot()
        self.snapshots.append(snap)
        if self.port.now > 60:
            raise AssertionError("Test timed out")
        if self.hook:
            self.hook(snap)
        if self.mode and not self.submitted and self.mode in snap["ready"]:
            self.ctrl.run(self.mode, confirm=True)
            self.submitted = True
        if snap["phase"] in ("stopped", "done", "fault"):
            self.ctrl.close()

    def run(self):
        # Same polling loop used by Controller.start(), in virtual time.
        try:
            self.ctrl._service()
            return self.ctrl.snapshot()
        finally:
            self.port.close()


class TestController(unittest.TestCase):
    def test_timed_turn_excludes_arm_and_wheels(self):
        self.assertIn("half_turn_ms", missing(dict(fixture(), half_turn_ms=None), "check_turn"))
        exp = Experiment("check_turn", dict(fixture(), carry18_record="", elbow_hold_us=None,
                                            elbow_extended_mv=None, drive_pwm=None))
        result = exp.run()
        self.assertEqual("done", result["phase"], result["error"])
        self.assertEqual(1, exp.port.commands.count("TURN 1666 912"))
        self.assertFalse(any(c.startswith(("DRIVE", "POSE")) for c in exp.port.commands))

    def test_passive_monitor_and_interlocks(self):
        exp = Experiment(mode=None, profile=BLANK)
        with self.assertRaises(ValueError):
            exp.ctrl.run("full", confirm="true")
        exp.hook = lambda snap: exp.ctrl.stop() if exp.port.now > .4 else None
        result = exp.run()
        self.assertEqual("stopped", result["phase"])
        self.assertEqual(0, result["spread8"])
        self.assertFalse(any(s["ready"] for s in exp.snapshots))
        self.assertEqual({"HELLO", "STATUS", "STOP"}, set(exp.port.commands))
        with self.assertRaises(RuntimeError):
            exp.ctrl.run("drive", confirm=True)

    def test_no_model_or_out_of_range_profile(self):
        for patch in ({"schema": "ont"}, {"elbow_hold_us": True}, {"drive_pwm": 41},
                      {"travel_mm": 350}, {"turn_us": 2001}, {"model": "twin"},
                      {"elbow_extended_mv": 0}, {"half_turn_ms": 2501}):
            with self.assertRaises(ValueError):
                checked(dict(fixture(), **patch))

    def test_missing_ch11_rejects_place_but_allows_grip(self):
        p = dict(fixture(), turn_us=None, half_turn_ms=None)
        self.assertIn("turn_us", missing(p, "place"))
        exp = Experiment("grip", p)
        result = exp.run()
        self.assertFalse(any("place" in s["ready"] for s in exp.snapshots))
        self.assertEqual("done", result["phase"], result["error"])
        self.assertIn("raised", [row["phase"] for row in result["events"]])
        self.assertNotIn("turn", [row["phase"] for row in result["events"]])

    def test_folded_elbow_cannot_arm(self):
        exp = Experiment(mode=None)
        exp.port.mv[1] = 705
        exp.hook = lambda snap: exp.ctrl.stop() if exp.port.now > .4 else None
        exp.run()
        self.assertFalse(any("prepare" in s["ready"] for s in exp.snapshots))
        self.assertNotIn("ARM", exp.port.commands)

    def test_duplicate_scans_cannot_arm(self):
        exp = Experiment(mode=None)
        exp.port.frozen = True
        exp.hook = lambda snap: exp.ctrl.stop() if exp.port.now > .4 else None
        exp.run()
        self.assertFalse(any("prepare" in s["ready"] for s in exp.snapshots))

    def test_home_from_open_aperture(self):
        exp = Experiment("prepare")
        exp.port.mv[2] = 1866
        result = exp.run()
        poses = [s for s in exp.port.commands if s.startswith("POSE ")]
        self.assertEqual("done", result["phase"], result["error"])
        self.assertEqual("POSE 455 1583 1610", poses[0])
        self.assertEqual("POSE 449 1583 1117", poses[-1])
        self.assertEqual([], result["ready"])

    def test_drive_without_camera_or_arm(self):
        exp = Experiment("drive", dict(BLANK, assembly="TEST", drive_pwm=22))
        exp.camera = lambda: None
        exp.port.frozen = True
        exp.port.mv = [-1, -1, -1]
        result = exp.run()
        self.assertEqual("done", result["phase"], result["error"])
        self.assertTrue(249 <= result["mm"] <= 254)
        self.assertFalse(any(c.startswith("POSE") for c in exp.port.commands))

    def test_stale_or_lost_camera_prevents_descent(self):
        for frame in (None, dict(t=0, near=True, aligned=True)):
            exp = Experiment()
            exp.camera = lambda: frame
            result = exp.run()
            self.assertEqual("done", result["phase"])
            self.assertIn("кольца", result["error"])
            self.assertGreaterEqual(result["mm"], 249)
            self.assertNotIn("lower", [e["phase"] for e in result["events"]])

    def test_repeated_camera_frame_cannot_authorize_pick(self):
        exp = Experiment("place")
        stamp = []

        def camera():
            if exp.ctrl.snapshot()["phase"] == "align":
                if not stamp:
                    stamp.append(exp.port.now)
                return {"t": stamp[0], "aligned": True}
            return None

        exp.camera = camera
        self.assertIn("кольца", exp.run()["error"])

    def test_stop_stays_latched(self):
        exp = Experiment()
        exp.hook = lambda s: exp.ctrl.stop() if s["phase"] == "lift" else None
        self.assertEqual("stopped", exp.run()["phase"])
        self.assertEqual(1, exp.port.commands.count("STOP"))
        self.assertFalse(any(c.startswith("TURN") for c in exp.port.commands))

    def test_no_turn_if_object_stays_on_table(self):
        exp = Experiment("place")
        exp.camera = lambda: dict(t=exp.port.now, aligned=True, lift_clear=False)
        result = exp.run()
        self.assertIn("пола", result["error"])
        self.assertIn("raised", [e["phase"] for e in result["events"]])
        self.assertFalse(any(c.startswith("TURN") for c in exp.port.commands))

    def test_ring_at_start_needs_no_drive(self):
        exp = Experiment()
        exp.camera = lambda: dict(t=exp.port.now, near=True, aligned=True, lift_clear=True)
        result = exp.run()
        self.assertEqual("done", result["phase"], result["error"])
        self.assertFalse(any(c.startswith("DRIVE") for c in exp.port.commands))
        self.assertIn("released", [e["phase"] for e in result["events"]])

    def test_no_pose_during_elbow_recheck(self):
        exp = Experiment("grip")
        injected = []

        def spike(s):
            if s["phase"] == "lower" and not injected:
                injected.append(exp.port.now)
                exp.port.bad8 = 1

        exp.hook = spike
        result = exp.run()
        self.assertEqual("done", result["phase"], result["error"])
        bad = next(s for s in exp.snapshots if s["mv"][1] == 1612)
        following = [s for s in exp.snapshots if s["scan_ms"] and
                     bad["scan_ms"] <= s["scan_ms"] <= bad["scan_ms"] + 40]
        self.assertTrue(all(s["us"] == bad["us"] for s in following))

    def test_drive_requires_confirmation_once(self):
        exp = Experiment(mode=None)

        def request(s):
            if "drive" in s["ready"]:
                exp.ctrl.run("drive", confirm=True)
                with self.assertRaises(RuntimeError):
                    exp.ctrl.run("drive", confirm=True)

        exp.hook = request
        result = exp.run()
        self.assertEqual("done", result["phase"], result["error"])
        self.assertEqual(1, exp.port.commands.count("ARM"))

    def test_firmware_fault(self):
        exp = Experiment()
        exp.hook = lambda s: setattr(exp.port, "fault", s["phase"] == "drive")
        result = exp.run()
        self.assertEqual("fault", result["phase"])
        self.assertIn("STALL", result["error"])
        self.assertEqual(1, exp.port.commands.count("ARM"))

    def test_stalled_shoulder_does_not_close(self):
        exp = Experiment("place")
        exp.port.stall = True
        result = exp.run()
        self.assertEqual("fault", result["phase"])
        self.assertIn("CH4", result["error"])
        self.assertFalse(any(s["phase"] == "close" for s in exp.snapshots))

    def test_stale_adc_does_not_mask_confirmed_stop(self):
        exp = Experiment("place")
        exp.hook = lambda s: setattr(exp.port, "frozen", s["phase"] == "lower")
        result = exp.run()
        self.assertEqual("fault", result["phase"])
        self.assertIn("АЦП", result["error"])
        self.assertNotIn("STOP не подтверждён", result["error"])
        self.assertEqual([None, None, None], result["us"])
        self.assertEqual(1, exp.port.commands.count("STOP"))

    def test_second_elbow_spike_stops(self):
        exp = Experiment()
        exp.hook = lambda s: setattr(exp.port, "bad8", 2) if s["phase"] == "lift" else None
        result = exp.run()
        self.assertEqual("fault", result["phase"])
        self.assertIn("CH8", result["error"])
        self.assertFalse(any(c.startswith("TURN") for c in exp.port.commands))

    def test_single_elbow_spike_in_drive_is_filtered(self):
        exp = Experiment()

        def spike(s):
            if s["phase"] == "drive":
                exp.port.bad8 = 1
                exp.hook = None

        exp.hook = spike
        result = exp.run()
        self.assertEqual("done", result["phase"], result["error"])
        self.assertGreater(result["mm"], 100)
        self.assertEqual(1, exp.port.commands.count("BRAKE"))

    def test_ch11_short_test_no_arm(self):
        exp = Experiment("turn", dict(BLANK, assembly="TEST", turn_us=1666))
        result = exp.run()
        self.assertEqual("done", result["phase"], result["error"])
        self.assertIn("TURN 1666 100", exp.port.commands)
        self.assertFalse(any(c.startswith("POSE") for c in exp.port.commands))

    def check_full(self, exp):
        result = exp.run()
        self.assertEqual("done", result["phase"], result["error"])
        self.assertEqual("", result["error"])
        self.assertEqual("DONE", result["state"])
        commands = exp.port.commands
        phases = [e["phase"] for e in result["events"]]
        self.assertTrue(115 < result["mm"] < 150)
        self.assertIn("BRAKE", commands)
        self.assertIn("released", phases)
        poses = [tuple(map(int, c.split()[1:])) for c in commands if c.startswith("POSE ")]
        self.assertEqual({1583}, {p[1] for p in poses})
        self.assertTrue(all(abs(a - b) <= 35 for x, y in zip(poses, poses[1:])
                            for a, b in zip(x, y)))
        self.assertIn("TURN 1666 912", commands)
        carry = [e["us"][2] for e in result["events"] if e["phase"] in
                 ("contact", "lift", "raised", "turn", "turn_off")]
        self.assertEqual([875] * 5, carry)
        for s in exp.snapshots:
            if s["phase"] in ("lift", "turn"):
                self.assertEqual(875, s["us"][2])
        commands_at = {cmd: t for t, cmd in exp.port.history}
        self.assertAlmostEqual(10, commands_at["STOP"] - commands_at["DONE"], delta=.04)
        self.assertEqual(1, commands.count("ARM"))
        self.assertEqual(1, commands.count("STOP"))
        return result

    def test_full_cycle(self):
        self.check_full(Experiment())

    @unittest.skipUnless(os.getenv("DEMO18_BENCH") and os.getenv("DEMO18_FRAMES"),
                         "Optional firmware harness and auto50 images")
    def test_integrated_archive_frames_and_firmware(self):
        import cv2
        from demo18.vision import measure

        frames = Path(os.environ["DEMO18_FRAMES"])
        exp = Experiment(bench=os.environ["DEMO18_BENCH"])
        archived = []
        for n in (0, 1, 315, 316):
            row = measure(cv2.imread(str(frames / f"f{n:04}.jpg")), 0)
            self.assertEqual(n < 315, row["aligned"])
            self.assertEqual(n >= 315, row["lift_clear"])
            archived.append(row)

        def camera():
            if exp.port.left <= 245:
                return None
            raised = any(e["phase"] == "raised" for e in exp.ctrl.snapshot()["events"])
            frame = archived[2 * raised + int(exp.port.now * 25) % 2]
            return dict(frame, t=int(exp.port.now * 25) / 25)

        exp.camera = camera
        result = self.check_full(exp)
        pins = exp.port.pins
        events = {e["phase"]: e["t"] for e in result["events"]}
        moving = [out for t, _, out in pins if events["contact"] < t < events["release"]]
        self.assertGreater(len(moving), 100)
        self.assertEqual({(1583 * 25 + 61) // 122}, {out[3] for out in moving})
        self.assertEqual({(875 * 25 + 61) // 122}, {out[4] for out in moving})
        self.assertTrue(any(out[5] for out in moving))
        self.assertEqual((0,) * 6, pins[-1][-1])
        print("auto50 observations", archived)
        print("test fixture + Uno C++ events", result["events"])
        print("registers while carrying (N, CH8, CH6, max CH11)", len(moving),
              moving[0][3], moving[0][4], max(out[5] for out in moving))
        print("final PWM left, right, CH4,8,6,11", pins[-1][-1])
        print("simulated odometry (mm)", result["mm"])


if __name__ == "__main__":
    unittest.main()
