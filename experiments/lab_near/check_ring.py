"""Независимый тест MuJoCo. Читает проект, не обращается к USB и камере Pi.

Запуск из корня в окружении проекта:
  python lab_near/check_ring.py
  python lab_near/check_ring.py --mission 55 37.5
  python lab_near/check_ring.py --bench 55 37.5
  python lab_near/check_ring.py --pose-only 55 37.5
--bench проверяет гипотезу о запуске захвата без подъезда на месте.
--pose-only изолирует механику и воспроизводит фазу захвата без наведения.
Аргументы миссии в мм: вперёд от переднего края, влево от оси руки до центра.
Каждую миссию запускайте отдельным процессом (симулятор заменяет часы модулей).
"""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import sys
import tempfile

import cv2
import numpy as np
import yaml

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(ROOT))
import twin.stack13 as s
from tools.build_sim13 import build_camera
import color_floor_detector as cfd
import vision_color_floor_ver_13 as vision
BENCH = ROOT / "sources/robot_ver_13_3/Test_Manip"
sys.path.insert(0, str(BENCH))
from color_vision import detect
HSV = json.loads((BENCH/"color_settings.json").read_text(encoding="utf8"))["color_ranges"]["GREEN"]

P = ROOT / "model/sim13"
PROF = json.loads((P / "cameras.json").read_text(encoding="utf8"))
FRONT = s.load_geometry()["params"]["front_edge_x"]["v"]
R = 0.0375
SHA = hashlib.sha256(Path(vision.__file__).read_bytes()).hexdigest()


def scene(d, left, angle):
    cam = dict(PROF["cameras"][0], pitch_deg=-angle)
    ring = dict(kind="ring", pos=(FRONT+d/1000, left/1000), ring_radius=R,
                tube_radius=.010, segments=20, mass=.020, soft=(.03, .85, .95, .002))
    br = s.build_bridge("ont", [ring], cameras=[cam], parts=PROF["parts"])
    br.m.vis.headlight.ambient[:] = .45
    br.tw.battery.soc = 1.
    return br, cam


def mission(d, left):
    br, _ = scene(d, left, 70)
    st = s.Stack13(br, folder=str(P), config=str(P/"detector_config_sim.yaml"),
                   sim_clock=True, sync_frames=True, frame_period=.10)
    robot, auto, m = st.robot, st.robot.auto, st.mission
    manual = dict(vl=0., vr=0., th=list(robot.arm_target))
    print("vision sha256", SHA, "mm", d, left, "spot", auto.grasp.calib.spot, flush=True)
    try:
        for _ in range(500):
            br.step()
            st.step(manual)
        print("before", st.status(), flush=True)
        st.command("start")
        start, last, wheels = br.t, None, False
        while br.t - start < 35.:
            br.step()
            st.step(manual)
            g = auto.grasp
            drive = (br.tw.pi.vl, br.tw.pi.vr)
            first = not wheels and any(drive)
            wheels |= first
            key = (m.sub, auto.state, g.status, getattr(g, "grasp_i", None), tuple(robot.arm_target))
            if key != last or first:
                print(round(br.t-start, 2), key, "wheel", drive, "mm", np.round(np.array(
                      br.body_pos("target_0"))*1000, 1), "feedback", robot.feedback.pose(),
                      g.msg or m.msg, flush=True)
                last = key
            if st.error or st.cam.error or st.vision.error:
                raise RuntimeError((st.error, st.cam.error, st.vision.error))
            if m.sub == "Аварийный останов" or g.status in ("done", "fail", "arm_fault", "lost"):
                break
        print("end", round(br.t-start, 2), "any wheel commands", wheels, "ring height mm",
              round(1000*br.body_pos("target_0")[2], 2), "grip mm", round(1000*br.jaw_gap(), 2))
    finally:
        st.close()


def bench(d, left, pose_only):
    """Отдельный опыт только в симуляторе. Оставляем штатную фазу ЗАХВАТ и обратную связь."""
    import grasp_ver_13 as g13
    br, _ = scene(d, left, 70)
    st = s.Stack13(br, folder=str(P), config=str(P/"detector_config_sim.yaml"),
                   sim_clock=True, sync_frames=True, frame_period=.1)
    r = st.robot
    g = r.auto.grasp
    print("simulation only", "pose_only", pose_only, "vision", SHA, "mm", d, left,
          "spot", g.calib.spot, "pose", g.calib.pose, "close", g.calib.grip_closed)
    hand = dict(vl=0., vr=0., th=[115., 90., 90., g.calib.grip_open])
    try:
        seen, running, last, last_frame = 0, False, None, None
        until = 6.
        while br.t < until:
            br.step()
            if br.t + 1e-8 < st.next_tick:
                continue
            st.step(hand)
            if st.error or st.vision.error or st.cam.error:
                raise RuntimeError((st.error, st.vision.error, st.cam.error))
            if br.tw.pi.vl or br.tw.pi.vr:
                raise RuntimeError("Неожиданная команда колёс")
            if br.t < 3:
                continue
            perc = r.auto.perception()
            angles, err = r.feedback.pose()
            if err:
                raise RuntimeError(err)
            if not running:
                if not r.arm_arrived() or not perc.near_ok or last_frame == perc.t:
                    continue
                last_frame = perc.t
                o = next((q for q in perc.tubes if q.color == "зелёный"), None)
                match = False
                if o:
                    x, z, phi = g.calib.spot
                    ex, ez, ep = o.x-x, o.z-z, g13.wrap_axis(o.phi-phi)
                    match = abs(ex)<=g13.TOL_X and abs(ez)<=g13.TOL_Z and abs(ep)<=g13.TOL_PHI
                    print("error mm, mm, deg", np.round([ex*1000, ez*1000, ep], 2), match)
                seen = seen+1 if match else 0
                if seen < 3 and not pose_only:
                    continue
                running, until = True, br.t+26
                g.reset(o)
                g._go("ЗАХВАТ")
                g.grasp_t = br.t
            state = st.link.state([r.arm[0], *angles], r.arm_arrived())
            cmd = g.step(perc, state, r.auto.odom, s.PERIOD)
            if cmd.arm is not None:
                hand["th"] = [115., *cmd.arm]
            key = g.state, g.grasp_i, g.status
            if key != last:
                print(round(br.t, 2), key, "command", hand["th"], "feedback", np.round(angles, 2),
                      "gap mm", round(br.jaw_gap()*1000, 1), "height mm", round(br.body_pos("target_0")[2]*1000, 1))
                last = key
            if g.status != "run" or g.state == "ПРОВЕРКА":
                break
        print("grasp started", running, "status", g.status, "state", g.state)
        if running and g.state == "ПРОВЕРКА":
            st.next_frame = math.inf
            for _ in range(4):
                for _ in range(round(.5/br.mj_dt)):
                    br.step()
                    st.step(hand)
                contacts = set()
                for c in br.d.contact:
                    names = [br.m.geom(int(k)).name for k in c.geom]
                    if any(name.startswith("target_") for name in names):
                        contacts.update(name for name in names if not name.startswith("target_"))
                print(round(br.t, 2), "height mm", round(br.body_pos("target_0")[2]*1000, 1),
                      "contact", sorted(contacts), "wheel", br.tw.pi.vl, br.tw.pi.vr)
    finally:
        st.close()


def sweep(angle, folder):
    br, cam = scene(55, 0, angle)
    br.tw.pi.angles = [115., 90., 90., 124.]
    for _ in range(800):
        br.step()
    # Три ряда меток на одинаковых угловых отступах от оси для каждого наклона.
    rows = [100*(cam["pos"][0]-FRONT+cam["pos"][2]/math.tan(math.radians(angle+a)))
            for a in (21, 0, -21)]
    build_camera(br, cam, rows, str(folder), "sim", FRONT, (1280, 960))
    cfg = folder / "detector_config_sim.yaml"
    # Frames.load ищет mount в отдельном файле. Явно задаём размеры сцены.
    (folder/"detector_config.yaml").write_text(yaml.safe_dump(
        dict(mount=dict(height_cm=100*cam["pos"][2], pitch_deg=angle))), encoding="utf8")
    vis = s.create_vision(str(folder), config=str(cfg))
    view = vis.cam = s.Camera(vis, clock=lambda: br.t)
    try:
        for d in (55, 60, 65, 70, 80):
            for left in (0, 37.5, -37.5):
                # Один статический кадр. Переставляем кольцо на том же полу.
                pose = br.d.qpos.copy()
                index = br.m.jnt_qposadr[br.m.joint("target_0").id]
                pose[index:index+2] = FRONT+d/1000, left/1000
                br.step()
                perc = view.capture(br.m, pose)
                if vis.error:
                    raise RuntimeError(vis.error)
                mask = cfd.make_mask(view.frame[1], vis.ranges["GREEN"], vis.cfg["detection"])
                test3 = detect(cv2.resize(view.frame[1], (640, 480), interpolation=cv2.INTER_AREA), HSV, 150)
                x, y, w, h = cv2.boundingRect(mask)
                border = min(x, y, 1280-x-w, 960-y-h) if w*h else -1
                o = next((q for q in perc.tubes if q.color == "зелёный"), None)
                row = dict(tilt_deg=angle, center_forward_mm=d, center_left_mm=left,
                           green_margin_px=border, found=int(o is not None),
                           test3=int(test3 is not None),
                           test3_u=round(test3["u"], 3) if test3 else None,
                           test3_v=round(test3["v"], 3) if test3 else None,
                           curved=int(getattr(o, "curved", False)), fit=int(hasattr(o, "ring")),
                           right_mm=None, forward_mm=None, tangent_deg=None, radial_error_mm=None,
                           tangent_point_error_mm=None, vision_sha256=SHA)
                if o is not None:
                    rx, fwd = 1000*o.x, 1000*(o.z-FRONT)
                    row.update(right_mm=round(rx, 2), forward_mm=round(fwd, 2),
                               tangent_deg=round(o.phi, 2),
                               radial_error_mm=round(abs(math.hypot(rx+left, fwd-d)-1000*R), 2),
                               tangent_point_error_mm=round(math.hypot(rx, fwd-d), 2) if left else None)
                yield row
    finally:
        view.close()


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    modes = ap.add_mutually_exclusive_group()
    for mode in ("--mission", "--bench", "--pose-only"):
        modes.add_argument(mode, nargs=2, type=float)
    args = ap.parse_args()
    if args.mission:
        mission(*args.mission)
    elif args.bench or args.pose_only:
        bench(*(args.bench or args.pose_only), pose_only=bool(args.pose_only))
    else:
        rows = []
        with tempfile.TemporaryDirectory() as tmp:
            for angle in (65, 66, 67, 68, 69, 70, 71, 72, 75):
                rows.extend(sweep(angle, Path(tmp)/str(angle)))
                print(angle, rows[-8], flush=True)
        with (HERE/"angles.csv").open("w", newline="", encoding="utf8") as f:
            writer = csv.DictWriter(f, fieldnames=rows[0].keys())
            writer.writeheader()
            writer.writerows(rows)
