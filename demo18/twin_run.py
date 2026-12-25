"""A single physical replay in the ont twin. No USB, network, hardware or robot profile."""
import argparse
import json
import math
from pathlib import Path
import sys

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from twin.collection import build_scene
from twin.oval import in_bin
from twin.ring_navigation import RingDetector
from twin.stack13 import Camera, protocol

# Model commands only, not calibration data for the new servo.
HOME = (125, 97, 96)
STOP = protocol.ROT_STOP
TICK = .05
# phase, ticks, stationary ticks at the end, CH4, CH6, CH11
PATH = (
    ("hover", 10, 4, 137, 96, STOP),
    ("descend", 19, 5, 161, 96, STOP),
    ("close", 16, 6, 161, 75, STOP),
    ("lift", 19, 3, 125, 75, STOP),
    ("carry", 32, 5, 45, 75, STOP),
    ("turn", 94, 0, 45, 75, 154),
    ("neutral", 6, 0, 45, 75, STOP),
    ("centre", 13, 3, 37, 75, STOP),
    ("release", 14, 5, 35, 124, STOP),
    ("settle", 30, 0, 35, 124, STOP),
)


def save(path, data):
    path.write_text(json.dumps(data, indent=2, ensure_ascii=False, allow_nan=False) + "\n", encoding="utf8")


def mm(values):
    return (np.asarray(values) * 1000).round(3).tolist()


def jaw_contacts(br):
    """Count distinct jaws touching the ring in active MuJoCo constraints."""
    touching = set()
    for contact in br.d.contact:
        if contact.efc_address < 0 or contact.dist > 0:
            continue
        names = [br.m.geom(int(i)).name for i in contact.geom]
        if any(name.startswith("target_0_geom_") for name in names):
            touching.update(name for name in names if name in ("jaw_l_geom", "jaw_r_geom"))
    return len(touching)


class Trial:
    """MuJoCo integrates all bodies. Only near images determine when to stop approaching."""

    def __init__(self, folder, x_mm, y_mm, no_camera=False, round_ring=False):
        self.folder = folder
        self.folder.mkdir(parents=True, exist_ok=True)
        self.pos = (x_mm, y_mm)
        self.round_ring = round_ring
        self.br = build_scene(pos=(x_mm / 1000, y_mm / 1000), oval=not round_ring)
        self.cam = Camera()
        self.detector = RingDetector(self.br.geo["cameras"], oval=not round_ring)
        self.no_camera = no_camera
        self.start = self.br.d.qpos[:2].copy()
        self.pose = HOME
        self.log, self.qpos, self.seen = [], [], []
        self.samples = round(TICK / self.br.mj_dt)
        self.wait = 0
        self.held = self.checked = 0
        self.gap = self.longest_gap = 0

    def frame(self, label=None):
        if self.no_camera:
            self.log[-1]["near_mm"] = None
            return None
        image = self.cam._render(self.br.m, self.br.d.qpos, "cam_near", self.detector.size)
        obs = self.detector.near(image)
        p = None if not obs or obs.clipped else [round(obs.forward * 1000), round(obs.left * 1000)]
        if p and not self.seen:
            label = "first"
        stamp = round(self.br.t, 3)
        if label:
            if not cv2.imwrite(str(self.folder / ("near_" + label + ".png")), image):
                raise IOError("camera image")
        if p:
            self.seen.append(stamp)
        self.log[-1]["near_mm"] = p
        return p

    def advance(self, phase, pose, rotation=STOP, speed=0):
        br = self.br
        self.pose = pose
        br.tw.pi.angles = [rotation, *pose]
        br.tw.pi.vl = br.tw.pi.vr = speed
        for _ in range(self.samples):
            br.step()
            if phase in ("lift", "carry", "turn", "neutral", "centre"):
                self.checked += 1
                held = jaw_contacts(br) == 2
                self.held += int(held)
                self.gap = 0 if held else self.gap + 1
                self.longest_gap = max(self.longest_gap, self.gap)
            if phase == "settle":
                self.wait = self.wait + 1 if in_bin(br) else 0
        body = br.d.body("chassis")
        xyz = np.array(br.body_pos("target_0"))
        relative = (xyz - body.xpos) @ body.xmat.reshape(3, 3)
        row = dict(t=round(br.t, 3), phase=phase, cmd_4_8_6=list(pose),
                   cmd_11=rotation, speed_cm_s=speed, xy_mm=mm(br.d.qpos[:2] - self.start),
                   yaw_deg=round(math.degrees(br.d.joint("base_yaw").qpos[0]), 3),
                   mv_4_8_6=mm(br.tw.adc.vin[1:4]),
                   ring_world_mm=mm(xyz), ring_body_mm=mm(relative),
                   jaws=jaw_contacts(br), in_bin=in_bin(br))
        self.qpos.append(br.d.qpos.copy())
        self.log.append(row)

    def approach(self):
        for _ in range(30):
            self.advance("home", HOME)
        # No far camera, gyro, world coordinates or rangefinder in this controller.
        # A fixed deadline also bounds the initial period with an empty frame.
        previous = None
        for tick in range(80):
            p = self.frame("start" if tick == 0 else None)
            # At 2 cm/s the last millimetre takes about one frame. Two
            # consecutive 206 mm estimates already imply entry into the band.
            if p and (p[0] <= 205 or (p[0] == 206 and previous == 206)):
                break
            previous = p[0] if p else None
            if (not self.seen and tick >= 52) or (self.seen and self.br.t - self.seen[-1] > .2):
                break
            speed = 10 if not p else min(10, max(2, round((p[0] - 200) * .18)))
            self.advance("drive", HOME, speed=speed)
        check = []
        for i in range(12):
            self.advance("stop", HOME)
            if i >= 9:
                check.append(self.frame("stop" if i == 11 else None))
        offset = 38 if self.round_ring else 14
        return all(p and abs(p[0] - 202) <= 4 and abs(p[1] - offset) <= 2 for p in check)

    def run(self):
        try:
            acquired = self.approach()
        finally:
            self.cam.close()
        if not acquired:
            return self.finish("no_target")
        # As in run_point_grasp, park the drive after braking. No position constraints.
        for key in ("pid.kp", "pid.ki", "pid.kd"):
            self.br.model["params"][key]["v"] = 0.
        for phase, count, pause, shoulder, jaw, rotation in PATH:
            before = self.pose
            goal = shoulder, HOME[1], jaw
            for k in range(1, count + 1):
                f = min(1., k / (count - pause))
                self.advance(phase, tuple(round(a + f * (b - a)) for a, b in zip(before, goal)), rotation)
            if phase in ("close", "lift", "carry", "turn", "neutral", "centre") and self.log[-1]["jaws"] != 2:
                # Evaluation-only failure. No regrasp or pose correction by ground truth.
                self.advance("abort", self.pose)
                return self.finish("missed_grip_" + phase)
        return self.finish("complete")

    def finish(self, status):
        rows = self.log
        last = {r["phase"]: r for r in rows}
        stop = last["stop"]
        turn = last.get("neutral", stop)["yaw_deg"] - last.get("carry", stop)["yaw_deg"]
        delivered = self.wait * self.br.mj_dt >= .6
        # Require actual lift, two contacts through the turn checkpoints and a
        # resting ring fully within the bin. Log individual solver dropouts too.
        ok = (status == "complete" and 200 <= stop["xy_mm"][0] <= 300 and
              last["lift"]["ring_world_mm"][2] > 40 and
              all(r["jaws"] == 2 for r in rows if r["phase"] == "turn") and
              179 <= turn <= 181 and delivered)
        result = dict(simulation_only=True, success=ok, status=status,
                      object="round" if self.round_ring else "oval", start_mm=self.pos,
                      camera="off" if self.no_camera else "cam_near",
                      first_seen_s=self.seen[0] if self.seen else None,
                      motion_until_stop_mm=stop["xy_mm"], stop_near_mm=stop["near_mm"],
                      two_jaws_samples=self.held, lift_to_release_samples=self.checked,
                      longest_contact_gap_ms=round(self.longest_gap * self.br.mj_dt * 1000, 2),
                      maximum_z_mm=max(r["ring_world_mm"][2] for r in rows),
                      turn_deg=round(turn, 3), final_jaws=rows[-1]["jaws"],
                      final_ring_on_chassis_mm=rows[-1]["ring_body_mm"],
                      settled_in_bin_s=round(self.wait * self.br.mj_dt, 3),
                      duration_s=rows[-1]["t"])
        save(self.folder / "result.json", result)
        save(self.folder / "trace.json", rows)
        np.savez_compressed(self.folder / "replay.npz", qpos=np.array(self.qpos))
        print(json.dumps(result, ensure_ascii=False, indent=2))
        return ok


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=ROOT / "out/demo18_twin")
    parser.add_argument("--x-mm", type=float, default=450.)
    parser.add_argument("--y-mm", type=float)
    parser.add_argument("--no-camera", action="store_true")
    parser.add_argument("--round-ring", action="store_true")
    args = parser.parse_args()
    y = args.y_mm if args.y_mm is not None else (38. if args.round_ring else 14.)
    success = Trial(args.output, args.x_mm, y, args.no_camera, args.round_ring).run()
    sys.exit(0 if success else 1)
