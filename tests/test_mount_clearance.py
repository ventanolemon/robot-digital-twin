"""Offline collision checks against the sim13 camera and support."""

import math
import unittest

from lab_near.mount_clearance import MountClearance

try:
    import mujoco
    import numpy as np
except ImportError:
    mujoco = None


@unittest.skipUnless(mujoco is not None, "requires the MuJoCo environment")
class TestMountClearance(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model = MountClearance()
        cls.reference = MountClearance(mount="bridge")

    def test_near_pick_path(self):
        path = [(90, 90, 124), (134, 70, 124), (160, 102, 124),
                (160, 102, 72), (125, 80, 72)]
        out = self.model.check(path)
        self.assertTrue(out["simulation_only"])
        self.assertEqual(out["pair"], ["cam_mount", "link1_geom"])
        self.assertEqual(out["index"], 2)
        self.assertEqual(out["pose_deg"], list(path[2]))
        self.assertAlmostEqual(out["min_mm"], 16.56, places=2)
        self.assertGreater(out["conservative_mm"], 12)
        self.assertLess(out["conservative_mm"], out["min_mm"])
        old = self.reference.check(path)
        self.assertEqual((out["mount"], old["mount"]), ("shoe", "bridge"))
        self.assertEqual(old["pair"], out["pair"])
        self.assertAlmostEqual(old["min_mm"], 16.56, places=2)
        self.assertGreater(old["conservative_mm"], 12)

    def test_hardware_and_cad_revision(self):
        def mesh(model, name):
            geom = model.m.geom(name)
            return model.m.mesh(int(geom.dataid[0])).name

        self.assertEqual(mesh(self.reference, "front_bridge"), "bridge_camera")
        self.assertEqual(mesh(self.reference, "link1_geom"), "first_arm")
        self.assertEqual(mesh(self.model, "link1_geom"), "first_arm_gap5")
        self.assertEqual(mesh(self.model, "camera_shoe"), "camera_shoe")
        pairs = {(a, b) for _, _, a, b in self.model._pairs}
        self.assertEqual(len(pairs), 6 * 10)
        for bolt in ("axle_bolt_3_1_-1", "axle_bolt_3_1_1"):
            self.assertEqual(mesh(self.model, bolt), "camera_bolt")
            for pivot in ("servo_pivot_shoulder", "servo_pivot_elbow"):
                self.assertEqual(mesh(self.model, pivot), "servo_pivot_bolt")
                self.assertIn((bolt, pivot), pairs)

    def test_same_shoulder_different_elbow(self):
        caught = self.model.check([(160, 40, 124)])
        free = self.model.check([(160, 102, 124)])
        old = self.reference.check([(160, 40, 124)])
        self.assertEqual(old["pair"], ["cam_mount", "servo_gripper"])
        self.assertLess(old["min_mm"], -6)
        # Both mirrored jaw meshes penetrate the new shoe almost equally.
        self.assertEqual(caught["pair"][0], "camera_shoe")
        self.assertIn(caught["pair"][1], ("jaw_l_cad", "jaw_r_cad"))
        self.assertAlmostEqual(caught["min_mm"], -6.102, places=2)
        self.assertLess(caught["min_mm"], -6)
        # The old interference is still present, even though the new pair
        # now has a slightly deeper intersection.
        self.model.check([(160, 40, 124)])
        m = self.model.m
        overlap = mujoco.mj_geomDistance(m, self.model.d, m.geom("cam_mount").id,
                                        m.geom("servo_gripper").id, 1., None)
        self.assertLess(overlap * 1000, -6)
        self.assertGreater(free["min_mm"], 16)
        self.assertEqual(free["sampling_allowance_mm"], 0)

    def test_distance_matches_separating_plane_of_visual_meshes(self):
        report = self.model.check([(160, 102, 124)])
        m, d = self.model.m, self.model.d

        def vertices(name):
            geom = m.geom(name)
            # New arm hulls participate in deck contacts, the camera remains
            # visual. Neither mask permits automatic camera-arm collisions.
            from twin.assembly import ARM_CONTACT
            self.assertEqual(geom.contype[0], ARM_CONTACT if name == "link1_geom" else 0)
            self.assertEqual(geom.conaffinity[0], 0)
            mesh_id = geom.dataid[0]
            i = m.mesh_vertadr[mesh_id]
            v = m.mesh_vert[i:i + m.mesh_vertnum[mesh_id]]
            return (v @ d.geom(name).xmat.reshape(3, 3).T + d.geom(name).xpos) * 1000

        # This pose has a supporting face normal to the first link in the
        # XZ plane. Project *all* mesh vertices independently of MuJoCo's
        # distance backend. libccd in 3.2.7 reports overlap on this pair.
        mount, arm = vertices("cam_mount"), vertices("link1_geom")
        a = math.radians(160 - self.model.geo["arm"]["link1"]["zero_deg"])
        normal = np.array([-math.cos(a), 0., math.sin(a)])
        gap = min(arm @ normal) - max(mount @ normal)
        self.assertAlmostEqual(gap, report["min_mm"], places=4)

    def test_intermediate_collision_with_clear_ends(self):
        # The new mechanical stop puts CH8=13 outside its range.
        for model, start in ((self.model, (120, 20, 124)), (self.reference, (135, 13, 124))):
            path = [start, (start[0], 66, 124)]
            for point in path:
                self.assertGreater(model.check([point])["min_mm"], 0)
            out = model.check(path)
            self.assertEqual(out["index"], 1)
            self.assertTrue(0 < out["fraction"] < 1)
            self.assertLess(out["min_mm"], 0)

    def test_unsigned_angles_return_through_same_collision(self):
        for model, end in ((self.model, (120, 20, 124)), (self.reference, (135, 13, 124))):
            path = np.array([(end[0], 66, 124), end], dtype=np.uint8)
            out = model.check(path)
            self.assertTrue(end[1] < out["pose_deg"][1] < 66)
            self.assertLess(out["min_mm"], 0)

    def test_bad_inputs(self):
        for path in ([], [(90, 90)], [(90, float("nan"), 124)], [(449, 981, 1610)]):
            with self.assertRaises(ValueError):
                self.model.check(path)
        with self.assertRaises(ValueError):
            MountClearance(step_deg=0)
        with self.assertRaises(ValueError):
            MountClearance(mount="missing")


if __name__ == "__main__":
    unittest.main()
