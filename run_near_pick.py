"""Stationary ring pick using the near camera in MuJoCo. Never opens a real port."""
import argparse
import json
from pathlib import Path

import cv2
import numpy as np
from twin import stack13 as sim
from lab_near.near_pick import describe, load_table, vision_at
from lab_near.pick_control import Lock, Pick, Point, from_vision
from run_vision_grasp import FRONT, GRIP_KP, RING

PROFILE = Path(__file__).resolve().parent / 'model/sim13'
COLOR = 'зелёный'
OBSERVE = (90, 90, 124)
# The longer return rotates the held ring. This setting is specific to
# the simulated tendon, ring and stiffness. No physical PWM calibration.
PAIRED_MODEL_CLOSED = 69


class Bench:
    """Use the simulated Uno link for commands and the three ADC inputs for feedback."""
    def __init__(self, bridge, record=None, *, paired=False):
        self.br = bridge
        self.record = record
        self.phase = 'Наблюдение'
        self.port = sim.UnoPort(bridge.tw, sim.app.Battery(str(PROFILE)))
        self.link = sim.protocol.Link(self.port)
        self.fb = sim.app.ArmFeedback(PROFILE, clock=lambda: bridge.t)
        self.vision = vision_at(PROFILE/'detector_config_sim.yaml', PROFILE, COLOR, simulated=True)
        self.camera = self.vision.cam = sim.Camera(self.vision, clock=lambda: bridge.t)
        self.table = load_table(PROFILE/'near_pick.json', 'simulation_only')
        self.log = []
        self.paired = paired
        if paired:
            self.table.closed = PAIRED_MODEL_CLOSED
        self.destination = (*self.table.lift, self.table.closed)

    def feedback(self):
        # v11 samples all three channels each scan. Use the existing simulated
        # 0x5F frames and ADC calibration, never qpos, contact or target position.
        if not self.link.adc_frames:
            self.port.measure()
            self.link.poll()
        for mux, ch in enumerate((4, 8, 6), 4):
            previous = self.link.adc_frames
            self.link.set_ads(mux=mux, gain=0)
            self.port.measure()
            self.link.poll()
            if (self.link.adc_frames == previous or not self.link.ads_ok or
                    self.link.ads_mux != mux or self.link.ads_gain != 0):
                return None
            self.fb.samples[ch] = self.br.t, self.link.ads_volts
        return self.fb.pose()[0]

    def sense(self):
        frame = self.camera.near(self.br.m, self.br.d.qpos.copy())
        if self.vision.error:
            raise RuntimeError(self.vision.error)
        if frame is None or not 0 <= self.br.t - frame.t <= .5:
            return -float('inf'), []
        return frame.t, from_vision(frame, self.vision.frames, COLOR)

    def advance(self, pose, ticks=1):
        self.link.send(0, 0, [sim.protocol.ROT_STOP, *pose])
        pi = self.br.tw.pi
        if pi.vl or pi.vr or pi.angles[0] != 115:
            raise RuntimeError('nonstationary command')
        for _ in range(ticks * round(.05 / self.br.mj_dt)):
            self.br.step()
            if self.record is not None:
                self.record(self.br, self.phase, 'Ближний захват')

    def pick(self, snapshots=None):
        gate = Lock(self.table)
        # Initialise the simulator in the observation pose. This is not a
        # startup sequence for hardware.
        self.advance(OBSERVE, 30)
        for _ in range(8):
            self.advance(OBSERVE, 4)
            stamp, points = self.sense()
            target = gate.observe(stamp, self.br.t, points)
            if target:
                break
        if not target:
            return dict(status=gate.reason, moves=0)
        if snapshots:
            snapshots.take(self.br, 'Camera', self.camera.frame[1], self.vision, target)
        start = self.feedback()
        if start is None or any(abs(a-b) > 3 for a, b in zip(start, OBSERVE)):
            return dict(status='start_pose', moves=0)
        control = Pick(self.table, target, OBSERVE, self.br.t, paired=self.paired)
        result = dict(point=describe(target), plan=dict(control.plan), stages=self.log)
        if self.paired:
            from lab_near.mount_clearance import MountClearance
            clearance = MountClearance()
            path = [OBSERVE] + [p for stage in control.route for p in stage]
            self.destination = control.plan[-1][1]
            result['simulation_only'] = True
            result['mount'] = clearance.check(path)
            # Probe both signs of elbow tracking error, including direction
            # reversals. These scenarios do not certify the real mount.
            result['elbow_offsets'] = {
                str(offset): clearance.check([(a, b+offset, g) for a, b, g in path])
                for offset in (-4, 4)}
            for check in (result['mount'], *result['elbow_offsets'].values()):
                if check['min_mm'] <= check['sampling_allowance_mm']:
                    return dict(result, status='mount_clearance', moves=0)
        cmd = OBSERVE
        for k in range(400):
            phase = control.stage
            self.phase = phase
            self.advance(cmd)
            cmd = control.tick(self.br.t, self.feedback(), lambda: self.sense()[1])
            if cmd is None:
                return dict(result, status=control.error, moves=k)
            if phase != control.stage:
                self.log.append(dict(stage=phase, time_s=round(self.br.t, 2)))
                if snapshots:
                    snapshots.take(self.br, phase)
            if control.stage == 'done':
                self.destination = control.plan[-1][1]
                result['plan'] = dict(control.plan)
                return dict(result, status='trajectory_complete', moves=k+1)
        return dict(result, status='timeout', moves=400)


def verify_lift(bench):
    """Independent score only. Verify retention, not a momentary bounce or a closed jaw."""
    b = bench.br
    heights, contacts = [], []
    for _ in range(12):
        bench.advance(bench.destination)
        heights.append(b.body_pos('target_0')[2] * 1000)
        jaws = set()
        for c in b.d.contact:
            names = [b.m.geom(int(g)).name for g in c.geom]
            if any(n.startswith('target_0_geom') for n in names):
                jaws.update(n for n in names if n in ('jaw_l_geom', 'jaw_r_geom'))
        contacts.append(len(jaws) == 2)
    return dict(held=min(heights) >= 40 and all(contacts), min_height_mm=round(min(heights), 1),
                bilateral_samples=sum(contacts), samples=len(contacts))


class Snapshots:
    def __init__(self):
        self.images = []
        self.renderer = None

    def take(self, b, stage, image=None, vision=None, point=None):
        if image is not None:
            image = image.copy()
            x, z = vision.frames.arm_to_robot(point.y/10, point.x/10)
            uv = vision._pixel_of(x, z, 1.)
            cv2.circle(image, uv, 38, (10, 25, 30), 7, cv2.LINE_AA)
            cv2.drawMarker(image, uv, (0, 220, 255), cv2.MARKER_CROSS, 98, 8, cv2.LINE_AA)
            image = cv2.resize(image, (480, 360), interpolation=cv2.INTER_AREA)
        else:
            if self.renderer is None:
                self.renderer = sim.mujoco.Renderer(b.m, height=360, width=480)
            camera = sim.mujoco.MjvCamera()
            camera.lookat[:] = (.205, .014, .045)
            camera.distance, camera.azimuth, camera.elevation = .265, 145, -23
            self.renderer.update_scene(b.d, camera=camera)
            image = cv2.cvtColor(self.renderer.render(), cv2.COLOR_RGB2BGR)
        self.images.append((stage, image))

    def save(self, path):
        path.parent.mkdir(parents=True, exist_ok=True)
        tiles = []
        for stage, image in self.images:
            tile = cv2.copyMakeBorder(image, 0, 42, 0, 0, cv2.BORDER_CONSTANT, value=(42, 33, 21))
            cv2.putText(tile, stage.upper(), (18, 387), cv2.FONT_HERSHEY_SIMPLEX,
                        .58, (232, 241, 246), 1, cv2.LINE_AA)
            tiles.append(tile)
        if tiles:
            path.write_bytes(cv2.imencode('.jpg', np.hstack(tiles), [cv2.IMWRITE_JPEG_QUALITY, 95])[1].tobytes())


def run(forward_mm=60., left_mm=37.5, preview=None, record=None, *, paired=False):
    # Only the scene builder is given the placement. The controller never receives it.
    prof = json.loads((PROFILE / 'cameras.json').read_text(encoding='utf8'))
    obj = dict(RING, pos=(FRONT+forward_mm/1000, left_mm/1000))
    br = sim.build_bridge('ont', [obj], cameras=prof['cameras'], parts=prof['parts'], grip_kp=GRIP_KP)
    br.tw.battery.soc = 1.
    br.m.vis.headlight.ambient[:] = .45
    bench = Bench(br, record, paired=paired)
    snapshots = Snapshots() if preview else None
    try:
        result = bench.pick(snapshots)
        if result['status'] == 'trajectory_complete':
            result.update(verify_lift(bench))
            result['status'] = 'picked' if result['held'] else 'missed'
        if snapshots:
            snapshots.save(Path(preview))
        return result
    finally:
        bench.camera.close()
        if snapshots and snapshots.renderer is not None:
            snapshots.renderer.close()


def check_case(spot, paired=False):
    forward, left = spot
    return dict(center_mm=spot, **run(forward, left, paired=paired))


def suite(path, paired=False):
    from concurrent.futures import ProcessPoolExecutor
    from functools import partial
    series = [(d, side) for d in (55, 60, 65, 70, 75, 80) for side in (-37.5, 37.5)]
    series.extend((60, s) for s in (35, -35, 40, -40))
    series.extend((d, s) for d in (57.5, 62.5, 67.5, 72.5, 77.5) for s in (-36, 39))
    outside = [(60, 0), (60, 25), (60, -25), (100, 37.5)]
    with ProcessPoolExecutor(3) as pool:
        rows = list(pool.map(partial(check_case, paired=paired), series + outside))
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(rows, indent=2) + '\n', encoding='utf8')
    for row in rows:
        print(*row['center_mm'], row['status'], row.get('min_height_mm', ''))
    return all(r['status'] == 'picked' for r in rows[:len(series)]) and all(
        r['moves'] == 0 and r['status'] == 'out_of_reach' for r in rows[len(series):])


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--forward', type=float, default=60, help='ring centre from front edge, mm')
    parser.add_argument('--left', type=float, default=37.5, help='ring centre left of arm, mm')
    parser.add_argument('--preview', type=Path, help='save camera + phase snapshots as JPEG')
    parser.add_argument('--paired', action='store_true',
                        help='check the model camera mount and return to observation pose with the ring')
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--plan-xy', nargs=2, type=float, metavar=('X_MM','Y_MM'),
                      help='show simulation poses only, relative to the shoulder')
    mode.add_argument('--suite', type=Path, help='verify 30 cases and save JSON')
    args = parser.parse_args()
    if args.paired and args.plan_xy:
        parser.error('--paired requires camera-based simulation')
    if args.suite:
        raise SystemExit(0 if suite(args.suite, paired=args.paired) else 1)
    if args.plan_xy:
        table = load_table(PROFILE/'near_pick.json', 'simulation_only')
        try:
            plan = table.plan(Point(*args.plan_xy))
        except ValueError as exc:
            parser.error(str(exc))
        print(json.dumps(dict(simulation_only=True, channels=[4,8,6], plan=dict(plan)), indent=2))
        raise SystemExit(0)
    result = run(args.forward, args.left, args.preview, paired=args.paired)
    print(json.dumps(result, ensure_ascii=False, indent=2))
    raise SystemExit(0 if result['status'] == 'picked' else 1)
