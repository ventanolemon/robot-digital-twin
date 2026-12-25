"""Kinematic near-camera clearance for the sim13 model, without motor I/O.

Poses are simulated servo angles (CH4, CH8, CH6), in degrees, at fixed zero
base yaw. STL distances use convex hulls, which can fill holes in the parts.
Neither a cable nor the object being carried is modelled in this check.
"""

import json
import math
from pathlib import Path

from twin.geometry import angles_to_joints


_CAMERA = ("cam_mount", "cam_near_body", "near_lens")
_SHOE = ("camera_shoe", "axle_bolt_3_1_-1", "axle_bolt_3_1_1")
_PIVOTS = ("servo_pivot_shoulder", "servo_pivot_elbow")
_ARM = ("link1_geom", "link2_geom", "servo_middle", "servo_gripper",
        "jaw_l_cad", "jaw_r_cad", "jaw_l_geom", "jaw_r_geom")


def _bridge_reference(bridge):
    """Recreate only the clearance geometry of 717d8bc, never a drive model."""
    import xml.etree.ElementTree as ET
    from twin.mjcf import build_mjcf
    from twin.suspension import mesh_data

    # This private scene has no 5 mm spacer, pivot hardware or camera shoe.
    # Use the original CAD parts and transforms, not aliases of today's meshes.
    geo = bridge.geo
    geo["params"]["pocket_gap"]["v"] = 0.
    geo["arm"]["link1"]["range"] = list(map(math.radians, (-40, 140)))
    geo["arm"]["link2"]["range"] = [0., math.pi]
    root = ET.fromstring(build_mjcf(geo, bridge.model, "ont", sonars=False, contacts=True))
    for name in ("bridge_camera", "first_arm"):
        vertices, faces = mesh_data(name + ".stl")
        ET.SubElement(root.find("asset"), "mesh", name=name, vertex=vertices, face=faces,
                      scale="0.001 0.001 0.001")
    chassis = root.find("./worldbody/body[@name='chassis']")
    first = chassis.find(".//body[@name='link1']")
    for body, names in ((chassis, _SHOE), (first, _PIVOTS)):
        for name in names:
            body.remove(body.find(f"geom[@name='{name}']"))
    # Original deck at 73 mm + two 20 mm supports, X at the front station.
    ET.SubElement(chassis, "geom", name="front_bridge", type="mesh", mesh="bridge_camera",
                  pos=".105 0 .093", mass="0", contype="0", conaffinity="0")
    first.find("geom[@name='link1_geom']").set("mesh", "first_arm")
    model = bridge.mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    data = bridge.mujoco.MjData(model)
    bridge.mujoco.mj_resetDataKeyframe(model, data, 0)
    return model, data


class MountClearance:
    """Sample straight segments on the current shoe or the historical bridge."""

    def __init__(self, *, step_deg=1.5, mount="shoe"):
        if not math.isfinite(step_deg) or not 0 < step_deg <= 1.5:
            raise ValueError("step_deg must be positive and at most 1.5 degrees")
        if mount not in ("shoe", "bridge"):
            raise ValueError("mount must be shoe or bridge")
        from twin.stack13 import build_bridge

        config = Path(__file__).resolve().parents[1] / "model/sim13/cameras.json"
        bridge = build_bridge("ont", [], **json.loads(config.read_text(encoding="utf-8")))
        self.m, self.d, self.geo = bridge.m, bridge.d, bridge.geo
        self._mj = bridge.mujoco
        self.mount = mount
        if mount == "bridge":
            self.m, self.d = _bridge_reference(bridge)
        self._arm = _ARM + (_PIVOTS if mount == "shoe" else ())
        camera = _CAMERA + (_SHOE if mount == "shoe" else ("front_bridge",))
        # The camera meshes are visual in the twin. The libccd backend in MuJoCo
        # 3.2.7 can return witnesses outside their hulls. Query the original
        # geometry with native GJK/EPA on our own model (see projection test).
        self.m.opt.enableflags |= int(self._mj.mjtEnableBit.mjENBL_NATIVECCD)
        self.step_deg = step_deg
        self._pairs = [(self.m.geom(a).id, self.m.geom(b).id, a, b)
                       for a in camera for b in self._arm]
        self._jaw_scale = self.geo["arm"]["gripper"]["angle_max"] / 180
        self._radii = self._lever_arms()

    def _lever_arms(self):
        # Every hinge in this arm is at its body origin. Add link lengths
        # along each parent chain to bound each point's radius of rotation.
        radii = dict(link1=0., link2=0., jaw_l=0., jaw_r=0.)
        for name in self._arm:
            g = self.m.geom(name)
            r = math.hypot(*g.pos) + self.m.geom_rbound[g.id]
            body = self.m.body(int(g.bodyid[0]))
            while body.name != "arm_base":
                if not body.id:
                    raise ValueError(f"{name} is not attached to the arm")
                if body.name in radii:
                    radii[body.name] = max(radii[body.name], float(r))
                r += math.hypot(*body.pos)
                body = self.m.body(int(body.parentid[0]))
        return radii["link1"], radii["link2"], max(radii["jaw_l"], radii["jaw_r"])

    def _at(self, pose):
        joints = angles_to_joints(self.geo, (0, *pose))
        self.d.joint("base_yaw").qpos[0] = 0
        self.d.joint("lower_joint").qpos[0] = joints["q1"]
        self.d.joint("middle_joint").qpos[0] = joints["q2"]
        for jaw in ("jaw_l", "jaw_r"):
            self.d.joint(jaw).qpos[0] = pose[2] * self._jaw_scale
        self._mj.mj_forward(self.m, self.d)
        # Direct geom queries include parts whose contact masks are zero.
        return min((self._mj.mj_geomDistance(self.m, self.d, a, b, 1., None), x, y)
                   for a, b, x, y in self._pairs)

    def check(self, poses):
        """Return the sampled signed minimum in mm and its limiting pair.

        index is the destination waypoint of the limiting segment (0 at
        the start). fraction locates an interior sample on that segment.
        conservative_mm subtracts sampling_allowance_mm, a bound on how far
        a point can move from its nearest sample along a linear segment.
        This does not cover lag or calibration error.
        """
        # Avoid unsigned integer wrap when interpolating descending commands.
        path = [tuple(map(float, pose)) for pose in poses]
        if not path or any(len(p) != 3 or not all(0 <= x <= 180 for x in p) for p in path):
            raise ValueError("Expected simulated CH4, CH8, CH6 angles in 0..180 degrees")

        best = math.inf
        allowance = 0.
        count = 0
        previous = path[0]
        for i, goal in enumerate(path):
            delta = [b - a for a, b in zip(previous, goal)]
            n = max(1, math.ceil(max(map(abs, delta)) / self.step_deg))
            radians = (math.radians(delta[0]), math.radians(delta[1]),
                       self._jaw_scale * delta[2])
            travel = sum(abs(angle) * r for angle, r in zip(radians, self._radii))
            allowance = max(allowance, 1000 * travel / (2 * n))
            for j in range(1, n + 1):
                sample = goal if j == n else tuple(a + d*j/n for a, d in zip(previous, delta))
                dist, camera, part = self._at(sample)
                count += 1
                if not math.isfinite(dist):
                    raise ArithmeticError("Non-finite MuJoCo clearance")
                if dist < best:
                    best = dist
                    result = dict(index=i, fraction=j/n if i else 0., pose_deg=list(sample),
                                  pair=[camera, part], min_mm=dist * 1000)
            previous = goal
        return dict(result, samples=count, sampling_allowance_mm=allowance,
                    conservative_mm=result["min_mm"] - allowance,
                    simulation_only=True, geometry="sim13_convex_hulls", mount=self.mount)
