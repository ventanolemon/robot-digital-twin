"""Mounted HC-SR04, the 0x5B link, editable scene and camera-guided detours."""
import math
import unittest

import numpy as np

try:
    import mujoco
    from run_viewer import Sim
    from twin.collection import build_scene, place_on_floor
    from twin.logic import drive_allowed, cmd_frame
    from twin.sonars import NO_ECHO_MM, STOP_MM, WINDOWS, blocked, measure
except ModuleNotFoundError as exc:
    if exc.name not in ('cv2', 'mujoco'):
        raise
    raise unittest.SkipTest(str(exc)) from exc


class TestDriveDirections(unittest.TestCase):
    def test_both_pivots_reverse_and_forward_arcs(self):
        for center in (False, True):
            for left in (False, True):
                for right in (False, True):
                    zones = (center, left, right)
                    for vl, vr in ((0, 0), (-60, -60)):
                        self.assertTrue(drive_allowed(zones, vl, vr))
                    for vl, vr in ((40, 40), (20, 100), (100, 20), (50, -20)):
                        self.assertEqual(drive_allowed(zones, vl, vr), not any(zones))
                    for vl, vr in ((-40, 40), (-60, -20)):
                        self.assertEqual(drive_allowed(zones, vl, vr), not left)
                        self.assertEqual(drive_allowed(zones, vr, vl), not right)


class TestRelease(unittest.TestCase):
    def centering(self, feedback):
        from types import SimpleNamespace
        from twin.oval import Transfer
        self.br = SimpleNamespace(tw=SimpleNamespace(servos=[SimpleNamespace(angle=90.)]))
        move = Transfer((45, 80, 72), -1, feedback)
        move.i = 2
        return move

    def test_jaws_wait_for_both_joints_then_keep_opening_profile(self):
        # First two samples are outside the Pick tolerance on different axes.
        samples = iter([(36, 61, 72), (41, 55, 72), (40, 51, 72)])
        move = self.centering(lambda: next(samples))
        poses = [move.advance(self.br)[1] for _ in range(15)]
        self.assertEqual(move.i, 3)
        self.assertEqual(move.open_delay, 2)
        self.assertTrue(all(p[2] == 72 for p in poses[:8]))
        self.assertEqual(poses[7][:2], (36, 55))
        standard = self.centering(None)
        profile = [standard.advance(self.br)[1][2] for _ in range(13)]
        self.assertEqual(standard.i, 3)
        self.assertEqual([p[2] for p in poses[8:]], profile[6:])
        self.assertEqual(poses[-1], (36, 55, 88))

    def test_no_release_on_missing_feedback(self):
        for reading in (None, (36, float('nan'), 72)):
            move = self.centering(lambda: reading)
            for _ in range(6):
                self.assertEqual(move.advance(self.br)[1][2], 72)
            with self.assertRaises(ValueError):
                move.advance(self.br)
            self.assertEqual(move.k, 6)


class TestMount(unittest.TestCase):
    def test_six_windows_against_mounted_stl(self):
        br = build_scene(flex=True, course='clear')
        m, d = br.m, br.d
        # Transform the compiled MuJoCo mesh back into chassis coordinates,
        # independently of the mounting constants in sonars.py.
        mount = m.geom('sonar_mount')
        mesh = m.mesh(int(mount.dataid[0]))
        start = int(mesh.vertadr[0])
        v = m.mesh_vert[start:start+int(mesh.vertnum[0])]
        pose = d.geom('sonar_mount')
        vertices = 1000 * (v @ pose.xmat.reshape(3, 3).T + pose.xpos)
        for name in WINDOWS:
            site = d.site(name)
            n = site.xmat.reshape(3, 3)[:, 2]
            self.assertAlmostEqual(n[2], 0)
            for k in range(2):
                can = d.geom(f'{name}_{k}')
                axis = can.xmat.reshape(3, 3)[:, 2]
                np.testing.assert_allclose(axis, n, atol=1e-6)
                center = 1000 * (can.xpos + n * m.geom(can.id).size[1])
                # Each outer bore is a 60-sided circle, radius 8.25 mm.
                delta = vertices - (center - 9*n)
                bore = np.logical_and(abs(delta @ n) < .01,
                                      abs(np.linalg.norm(delta, axis=1) - 8.25) < .01)
                self.assertEqual(bore.sum(), 60, name)
                self.assertLess(m.geom(can.id).size[0], .00825)
        nav = Sim(sonars=True)
        self.addCleanup(nav.collection.close)
        self.assertAlmostEqual(max(abs(vertices[:, 1]))/1000, nav.collection.detour.half_width, places=5)
        stock = build_scene(flex=True)
        self.assertFalse(stock.sonar_adr)
        chassis = m.body('chassis').id
        self.assertAlmostEqual(m.body_subtreemass[chassis],
                               stock.m.body_subtreemass[stock.m.body('chassis').id])
        np.testing.assert_allclose(m.body_inertia[chassis], stock.m.body_inertia[chassis])

    def test_ring_and_self_filter(self):
        br = build_scene(flex=True, course='clear')
        for x in (.55, .32, .201):
            place_on_floor(br, x, .0214)
            measure(br)
            self.assertEqual(br.tw.uno.sonar_mm, (NO_ECHO_MM,)*3)
        br.d.joint('target_0').qpos[:3] = (.55, 0, .044)
        mujoco.mj_forward(br.m, br.d)
        measure(br)
        self.assertTrue(0 < br.sonar_mm['sonar_c'] < 379)
        self.assertEqual(br.sonar_mm['sonar_l'], NO_ECHO_MM)

    def test_pose_thresholds_and_telemetry(self):
        self.assertEqual(blocked(STOP_MM), [False]*3)
        self.assertEqual(blocked((149, 99, 99)), [True]*3)
        br = build_scene(flex=True, course='front')
        self.assertAlmostEqual(br.sonar_mm['sonar_c'], 233, delta=1)
        br.d.qpos[0] = .1
        mujoco.mj_forward(br.m, br.d)
        for _ in range(30):
            br.step()
        mm = br.tw.pi.last['sonar']
        self.assertAlmostEqual(mm[0], 133, delta=1)
        self.assertEqual(blocked(mm), [True, False, False])
        br.d.qpos[3:7] = (0, 0, 0, 1)
        mujoco.mj_forward(br.m, br.d)
        measure(br)
        self.assertEqual(br.tw.uno.sonar_mm, (NO_ECHO_MM,)*3)

    def test_contacts_move_with_block(self):
        br = build_scene(flex=True, course='clear')
        br.course.move(0, .32, 0)
        br.d.qpos[0] = .12
        mujoco.mj_forward(br.m, br.d)
        block = br.m.geom('block_0').id
        guard = br.m.geom('sonar_c_guard').id
        self.assertTrue(any(set(c.geom) == {guard, block} for c in br.d.contact))
        br.course.record_step()
        self.assertEqual(br.course.contact, 1)
        br.course.move(0, .44, -.104)
        self.assertFalse(any(block in c.geom for c in br.d.contact))
        self.assertEqual(br.sonar_mm['sonar_c'], NO_ECHO_MM)
        self.assertLess(br.sonar_mm['sonar_r'], NO_ECHO_MM)


class TestCourse(unittest.TestCase):
    def setUp(self):
        self.sim = Sim(sonars=True)
        self.addCleanup(lambda: self.sim.collection.close() if self.sim.collection else None)

    def test_edit_reset_and_isolation(self):
        s = self.sim
        initial = s.br.d.mocap_pos.copy()
        q = s.br.d.qpos.copy()
        scene = s.scene_id
        s._apply(dict(cmd='block', index=0, x=.44, y=.104))
        self.assertLess(s.br.sonar_mm['sonar_l'], NO_ECHO_MM)
        self.assertEqual(s.br.course.status()['scene'], 'custom')
        self.assertEqual(s.br.course.status()['preset'], 'front')
        self.assertEqual(s.scene_id, scene)
        for x, y in ((math.nan, 0), (0, 0), (1.04, .0214), (.44, .104), (.20, 0)):
            with self.assertRaises(ValueError):
                s._apply(dict(cmd='block', index=1, x=x, y=y))
        np.testing.assert_array_equal(s.br.d.qpos, q)
        self.assertEqual(s.br.t, 0)
        s._apply(dict(cmd='reset'))
        s._apply(dict(cmd='block', index=0, remove=True, scene=scene))
        np.testing.assert_array_equal(s.br.d.mocap_pos, initial)
        self.assertEqual(s.br.course.status()['scene'], 'front')
        s._apply(dict(cmd='lab'))
        self.assertIsNone(s.br.course)
        self.assertFalse(s.br.sonar_adr)

    def test_limits_follow_source_mission_and_strict_comparison(self):
        from types import SimpleNamespace
        import mission_ver_13 as mission
        m = mission.Mission(SimpleNamespace(grasp=None), mission.DEFAULTS.copy())
        course = self.sim.br.course
        for sub in (mission.SUB_WAIT, mission.SUB_SEARCH, mission.SUB_COLLECT, mission.SUB_RETURN):
            m.sub = sub
            centre, side = m.stop_cm()
            course.set_collecting(sub == mission.SUB_COLLECT)
            limits = (centre*10, side*10, side*10)
            self.assertEqual(course.limits, limits)
            self.assertEqual(limits, (50, 50, 50) if sub == mission.SUB_COLLECT else (150, 100, 100))
            for i in range(3):
                for delta in (-1, 0, 1):
                    packet = list(limits)
                    packet[i] += delta
                    self.sim.br.tw.uno.sonar_mm = tuple(packet)
                    course.set_collecting(sub == mission.SUB_COLLECT)
                    self.assertEqual(course.status()['stop'], [j == i and delta < 0 for j in range(3)])
                    self.assertEqual(self.sim.br.tw.uno.front_blocked, delta < 0)
            self.assertFalse(any(blocked((NO_ECHO_MM, 0, NO_ECHO_MM), limits)))

    def test_visual_approach_loss_and_manual_thresholds(self):
        from twin.ring_navigation import Observation
        c, course = self.sim.collection, self.sim.br.course
        c.restart()
        self.assertEqual(course.limits, STOP_MM)
        c.obs = Observation(.44, 0., 'far')
        c.navigate()
        c.send()
        self.assertEqual(course.limits, (50,)*3)
        c.obs = None
        c.navigate()
        c.send()
        self.assertEqual(course.limits, STOP_MM)
        c.obs = Observation(.44, 0., 'far')
        c.navigate()
        c.send()
        self.assertEqual(course.limits, (50,)*3)
        c.switch_control(True)
        self.assertEqual(course.limits, STOP_MM)

    def assert_drive_off(self):
        tw = self.sim.br.tw
        self.assertEqual(tw.uno.setpoint, [0, 0])
        self.assertEqual(tw.uno.integ, [0, 0])
        self.assertEqual(tw.uno.err_prev, [0, 0])
        for cmd, bridge in zip(tw.uno.out, tw.bridges):
            self.assertEqual((cmd['u'], cmd['duty'], bridge.duty), (0, 0, 0))

    def test_pid_stop_both_sides_and_no_restart(self):
        s = self.sim
        for left, right in ((30, 30), (30, 10), (10, 30)):
            with self.subTest(left=left, right=right):
                s._apply(dict(cmd='course', preset='clear'))
                b = s.br
                s._apply(dict(cmd='drive', vl=left, vr=right))
                for _ in range(round(1/b.mj_dt)):
                    s.step()
                self.assertTrue(any(h.duty for h in b.tw.bridges))
                s._apply(dict(cmd='block', ahead=True))
                self.assertTrue(b.tw.uno.front_blocked)
                self.assert_drive_off()
                # Reissue while the block is still in the beam. Inertia may
                # carry the beam off the block during the following second.
                s._apply(dict(cmd='drive', vl=left, vr=right))
                for _ in range(round(1/b.mj_dt)):
                    s.step()
                    self.assert_drive_off()
                s._apply(dict(cmd='block', index=0, remove=True))
                self.assertFalse(b.tw.uno.front_blocked)
                for _ in range(round(.2/b.mj_dt)):
                    s.step()
                    self.assert_drive_off()
                s._apply(dict(cmd='drive', vl=-30, vr=-30))
                for _ in range(round(.2/b.mj_dt)):
                    s.step()
                self.assertTrue(all(h.duty for h in b.tw.bridges))
                self.assertEqual(b.tw.uno.setpoint, [-30, -30])

    def test_auto_interlock_requires_fresh_start(self):
        s = self.sim
        s._apply(dict(cmd='course', preset='clear', demo=True))
        b = s.br
        for _ in range(round(2/b.mj_dt)):
            s.step()
        self.assertGreater(min(s.collection.wheels), 0)
        self.assertEqual(b.course.limits, (50,)*3)
        s._apply(dict(cmd='block', ahead=True))
        for _ in range(round(.2/b.mj_dt)):
            s.step()
        self.assertEqual(s.collection.phase, 'Защитный стоп')
        self.assertEqual(b.course.limits, STOP_MM)
        self.assert_drive_off()
        s._apply(dict(cmd='collect'))
        self.assertFalse(s.collection.active)
        s._apply(dict(cmd='block', index=0, remove=True))
        for _ in range(round(.2/b.mj_dt)):
            s.step()
            self.assert_drive_off()
        self.assertFalse(s.collection.active)
        s._apply(dict(cmd='collect'))
        for _ in range(round(2/b.mj_dt)):
            s.step()
        self.assertTrue(s.collection.active)
        self.assertFalse(b.tw.uno.drive_locked)
        self.assertTrue(any(h.duty for h in b.tw.bridges))

    def test_normal_zero_command_still_brakes(self):
        s = self.sim
        s._apply(dict(cmd='course', preset='clear'))
        b = s.br
        s._apply(dict(cmd='drive', vl=30, vr=30))
        for _ in range(round(1/b.mj_dt)):
            s.step()
        s._apply(dict(cmd='drive', vl=0, vr=0))
        braking = False
        for _ in range(round(.2/b.mj_dt)):
            s.step()
            if not any(b.tw.uno.setpoint):
                braking |= any(out['u'] < 0 for out in b.tw.uno.out)
        self.assertTrue(braking)
        self.assertFalse(b.tw.uno.drive_locked)

    def test_reverse_while_center_is_blocked(self):
        s = self.sim
        s._apply(dict(cmd='course', preset='clear'))
        s._apply(dict(cmd='drive', vl=60, vr=60))
        for _ in range(100):
            s.step()
        b = s.br
        self.assertGreater(b.d.qpos[0], 0)
        s._apply(dict(cmd='block', ahead=True))
        for _ in range(100):
            s.step()
        self.assertTrue(b.tw.uno.front_blocked)
        self.assertEqual(s.collection.wheels, (0, 0))
        self.assertEqual(b.tw.uno.setpoint, [0, 0])
        start = b.d.qpos[0]
        self.assertEqual(b.course.status()['allowed'],
                         dict(forward=False, reverse=True, left=True, right=True))
        s._apply(dict(cmd='drive', vl=-60, vr=-60))
        reverse_while_close = False
        for _ in range(250):
            s.step()
            if b.tw.uno.front_blocked and b.tw.uno.setpoint == [-60, -60]:
                reverse_while_close |= all(h.duty > 0 for h in b.tw.bridges)
        self.assertTrue(reverse_while_close)
        self.assertLess(b.d.qpos[0], start)
        self.assertEqual(b.tw.uno.setpoint, [-60, -60])
        self.assertFalse(s.command_error)

    def test_center_allows_turn_then_side_stops_it(self):
        s = self.sim
        for direction in (-1, 1):
            with self.subTest(direction=direction):
                s._apply(dict(cmd='course', preset='clear'))
                b = s.br
                s._apply(dict(cmd='block', ahead=True))
                left, right = -direction * 30, direction * 30
                s._apply(dict(cmd='drive', vl=left, vr=right))
                for _ in range(35):
                    s.step()
                self.assertTrue(b.tw.uno.front_blocked)
                self.assertEqual(b.tw.uno.setpoint, [left, right])
                self.assertTrue(all(h.duty > 0 for h in b.tw.bridges))
                s._apply(dict(cmd='block', index=1, x=.27, y=direction * .10))
                self.assert_drive_off()
                self.assertFalse(b.course.status()['allowed']['left' if direction > 0 else 'right'])
                s._apply(dict(cmd='drive', vl=left, vr=right))
                for _ in range(20):
                    s.step()
                    self.assert_drive_off()
                s._apply(dict(cmd='drive', vl=right, vr=left))
                for _ in range(50):
                    s.step()
                self.assertTrue(b.tw.uno.front_blocked)
                self.assertEqual(b.tw.uno.setpoint, [right, left])
                self.assertTrue(all(h.duty > 0 for h in b.tw.bridges))

    def test_echo_between_reverse_command_and_usb_delivery(self):
        s = self.sim
        s._apply(dict(cmd='course', preset='clear'))
        b = s.br
        s._apply(dict(cmd='drive', vl=30, vr=30))
        for _ in range(100):
            s.step()
        self.assertEqual(b.tw.uno.setpoint, [30, 30])
        s._apply(dict(cmd='drive', vl=-30, vr=-30))
        s._apply(dict(cmd='block', ahead=True))
        self.assert_drive_off()
        for _ in range(80):
            s.step()
            if b.tw.uno.setpoint == [-30, -30]:
                break
            self.assert_drive_off()
        self.assertEqual(b.tw.uno.setpoint, [-30, -30])

    def test_double_side_and_pending_usb_frame(self):
        s = self.sim
        s._apply(dict(cmd='course', preset='clear'))
        b = s.br
        s._apply(dict(cmd='drive', vl=30, vr=30))
        s.step()  # first frame may still be in the cable
        for i, y in enumerate((.10, -.10)):
            s._apply(dict(cmd='block', index=i, x=.27, y=y))
        self.assertEqual(b.course.status()['allowed'],
                         dict(forward=False, reverse=True, left=False, right=False))
        for sign in (1, -1):
            s._apply(dict(cmd='drive', vl=40 * sign, vr=-40 * sign))
            self.assert_drive_off()
        s._apply(dict(cmd='drive', vl=-30, vr=-30))
        for _ in range(60):
            s.step()
            self.assertLessEqual(max(b.tw.uno.setpoint), 0)
        self.assertEqual(b.tw.uno.setpoint, [-30, -30])
        # A raw unsafe packet must not survive the Uno's own guard.
        b.tw.uno.feed(cmd_frame(30, 30, [115, 95, 90, 120]))
        # Process it separately from the next valid Pi packet at the same tick.
        b.tw.uno.step(b.tw.t)
        s.step()
        self.assert_drive_off()
        s._apply(dict(cmd='block', clear=True))
        for _ in range(100):
            s.step()
            self.assert_drive_off()

    def test_layout_restore_and_validation(self):
        s = self.sim
        s._apply(dict(cmd='course', preset='custom'))
        s.collection.observe()
        frame = s.collection.frame
        s._apply(dict(cmd='place', x=.7, y=.08, auto=False))
        self.assertGreater(s.collection.frame, frame)
        self.assertEqual(s.br.k, 0)
        for i in range(5):
            s._apply(dict(cmd='block', index=i, x=.44, y=.1*i))
        layout = s.br.course.layout()
        s._apply(dict(cmd='block', clear=True))
        self.assertFalse(any(s.br.course.layout()['blocks']))
        s._apply(dict(cmd='course', layout=layout))
        self.assertEqual(s.br.course.layout(), layout)
        s._apply(dict(cmd='block', index=3, remove=True))
        s._apply(dict(cmd='reset'))
        self.assertEqual(s.br.course.layout(), layout)
        scene = s.scene_id
        with self.assertRaises(ValueError):
            s._apply(dict(cmd='course', layout={'blocks': [[0, 0]]}))
        self.assertEqual(s.scene_id, scene)

    def test_camera_and_three_avoidance_commands(self):
        s = self.sim
        for index, preset in enumerate(('front', 'left', 'right')):
            with self.subTest(preset=preset):
                s._apply(dict(cmd='course', preset=preset, demo=True))
                b, c = s.br, s.collection
                initial = b.d.mocap_pos.copy()
                while b.t < 4 and not c.detour.count:
                    s.step()
                self.assertEqual(c.detour.stage, 'look', s.command_error)
                self.assertEqual(c.detour.last, b.tw.pi.last['sonar'])
                self.assertEqual(c.detour.last.index(min(c.detour.last)), index)
                self.assertEqual(c.detour.side, -1 if index == 1 else 1)
                self.assertGreater(c.detour.side * c.wheels[1], 0)
                self.assertFalse(any(blocked(c.detour.last)))
                for _ in range(600):
                    s.step()
                np.testing.assert_array_equal(b.d.mocap_pos, initial)
                self.assertGreater(c.detour.side * c.bearing, 0)
                self.assertFalse(b.d.warning.number.any())
                for view in c.views.camera.data.values():
                    np.testing.assert_array_equal(view.mocap_pos, b.d.mocap_pos)

    def test_waiting_for_first_launch_preserves_initial_state(self):
        s = self.sim
        q = s.br.d.qpos.copy()
        for _ in range(round(10 / s.br.mj_dt)):
            s.step()
        self.assertEqual(s.br.k, 0)
        np.testing.assert_array_equal(s.br.d.qpos, q)
        s._apply(dict(cmd='collect'))
        s.step()
        self.assertGreater(s.br.k, 0)

    def test_exercise_layouts_match_route_trials(self):
        from tools.compare_routes import layouts
        s = self.sim
        cases = layouts(s)
        for preset, name in [('fork', 'rear-right'), ('stagger', 'stagger-left')]:
            s._apply(dict(cmd='course', preset=preset))
            blocks = s.br.course.layout()['blocks']
            self.assertEqual(blocks[:len(cases[name])], cases[name])
            self.assertFalse(any(blocks[len(cases[name]):]))

    def test_close_approach_uses_camera_pixel_boundary(self):
        from twin.ring_navigation import Navigator, Observation, approach_speed
        from twin.corrugation import rim_offset
        obs = Observation(.206, rim_offset(1), 'near')
        normal = Navigator(oval=True, flex=True)
        corrected = Navigator(oval=True, flex=True, refine=True)
        self.assertEqual(normal.update(obs, 0, 0, 0), (0, 0))
        self.assertEqual(corrected.update(obs, 0, 0, 0), (round(approach_speed(.004)),)*2)
        for d in (.204, .202):
            self.assertEqual(corrected.update(Observation(d, obs.left, 'near'), 0, 0, 0), (0, 0))

    def test_opening_matches_edited_trap(self):
        s = self.sim
        s._apply(dict(cmd='course', preset='trap'))
        for i in (13, 17, 21, 25, 29, 33, 37):
            s._apply(dict(cmd='block', index=i, remove=True))
        edited = s.br.course.layout()
        s._apply(dict(cmd='course', preset='opening'))
        self.assertEqual(s.br.course.layout(), edited)
        self.assertEqual(sum(bool(p) for p in edited['blocks']), 41)

    def test_turn_interlock_does_not_retry_after_clear(self):
        nav = self.sim.collection.detour
        nav.step(0, (233, 9990, 9990), 0, 0, 0)
        self.assertEqual(nav.step(1, (9990, 9990, 70), 0, 0, 0), (0, 0))
        self.assertIn('правый 70 мм', nav.reason)
        self.assertEqual(nav.step(2, (9990,)*3, 0, 0, 0), (0, 0))
        self.assertEqual(nav.stage, 'help')

    def test_second_block_seen_only_mid_turn(self):
        nav = self.sim.collection.detour
        clear = (NO_ECHO_MM,) * 3
        nav.step(0, (233, *clear[1:]), 0, 0, 0)
        # Captured from the two-cube scene during the first sweep.
        nav.step(.5, (9990, 314, 206), 19.8, 0, 0)
        nav.step(1, clear, nav.angle, 0, 0)
        self.assertEqual(nav.stage, 'retry')
        self.assertEqual(nav.side, -1)
        nav.step(2, clear, 0, 0, 0)
        nav.step(3, clear, -nav.angle, 0, 0)
        self.assertEqual(nav.stage, 'out')
        self.assertEqual(nav.attempts, 1)

    def test_geometry_and_rear_sweep(self):
        nav = self.sim.collection.detour
        geo = self.sim.br.geo
        rear = math.hypot(geo['params']['wheelbase']['v']/2 + geo['shared']['wheel_d']/2,
                          (geo['shared']['track'] + geo['params']['wheel_w']['v'])/2)
        self.assertAlmostEqual(nav.rear, rear)
        nav.step(0, (233, 9990, 9990), 0, 0, 0)
        angle = nav.angle
        for x in (nav.face, nav.face + nav.block):
            nav.face = x
            nav.plan()
            a, b = map(math.radians, (nav.angle, nav.in_angle))
            self.assertTrue(0 < a < math.pi/2 and 0 < b < math.pi/2)
            self.assertAlmostEqual(nav.outward*math.sin(a), nav.inward*math.sin(b))
            self.assertAlmostEqual(x*math.sin(a)-nav.block*math.cos(a),
                                   nav.half_width+nav.cfg.margin)
            end = nav.outward*math.cos(a) + nav.along + nav.inward*math.cos(b)
            self.assertAlmostEqual(end - x - nav.block, rear+nav.cfg.margin)
        self.assertLess(nav.angle, angle)

    def test_rear_is_reserved_until_other_side_is_measured(self):
        nav = self.sim.collection.detour
        empty = (NO_ECHO_MM,)*3
        nav.step(0, (225, 215, 215), 0, 0, 0)
        nav.step(1, (9990, 262, 334), 75.1, 0, 0)
        nav.step(2, (444, 404, 9990), 132.2, 0, 0)
        nav.step(3, empty, 180, 0, 0)
        self.assertIsNotNone(nav.reserve)
        self.assertEqual(nav.stage, 'look')
        nav.step(4, empty, 270, 0, 0)
        self.assertEqual((nav.stage, nav.side), ('out', -1))
        self.assertFalse(nav.rear_exit)
        self.assertLess(*nav.options)

    def test_rear_scan_uses_nearest_bearing_and_rejects_stale_samples(self):
        for gap in (.05, .2):
            with self.subTest(gap=gap):
                self.sim._apply(dict(cmd='course',preset='fork'))
                nav = self.sim.collection.detour
                nav.step(0, (225, 215, 215), 0, 0, 0)
                nav.step(1, (9990, 263, 336), 75.4, 0, 0)
                nav.step(2, (444, 404, 9990), 132.2, 0, 0)
                nav.step(3, (NO_ECHO_MM,)*3, 179.6, 0, 0)
                nav.step(3+gap, (9990, 386, 9990), 182.6, 0, 0)
                self.assertEqual(nav.reserve is not None, gap < .065)
                self.assertFalse(nav.rear_exit)
                self.assertEqual(nav.stage, 'look')

    def test_reserved_rear_is_rechecked(self):
        nav = self.sim.collection.detour
        nav.step(0, (225, 215, 215), 0, 0, 0)
        nav.step(1, (9990, 262, 334), 75.1, 0, 0)
        nav.step(2, (444, 404, 9990), 132.2, 0, 0)
        nav.step(3, (NO_ECHO_MM,)*3, 180, 0, 0)
        nav.step(4, (225, 215, 215), 270, 0, 0)
        self.assertEqual(nav.stage, 'confirm_rear')
        self.assertEqual(nav.step(5, (352, 343, 344), 180, 0, 0), (0, 0))
        self.assertEqual(nav.stage, 'help')
        self.assertFalse(nav.rear_exit)

    def test_staggered_echo_limits_return_on_both_sides(self):
        nav = self.sim.collection.detour
        nav.step(0, (233, 9990, 9990), 0, 0, 0)
        original = nav.in_angle
        for packet, side in (((233, 526, 9990), -1), ((233, 9990, 526), 1)):
            nav.stage = None
            nav.step(0, packet, 0, 0, 0)
            self.assertEqual(nav.side, side)
            self.assertGreater(nav.keep, 0)
            self.assertTrue(0 < nav.in_angle < original)
            self.assertAlmostEqual(nav.inward*math.sin(math.radians(nav.in_angle)),
                                   nav.offset - nav.keep)

    def test_return_shortened_for_side_echo_with_margin(self):
        nav = self.sim.collection.detour
        nav.step(0, (233, 9990, 9990), 0, 0, 0)
        nav.enter('return', 1)
        original = nav.inward
        left, right = nav.step(2, (9990, 215, 9990), -nav.in_angle, 0, 0)
        self.assertGreater(right, left)
        self.assertGreater(left + right, 0)
        self.assertEqual(nav.step(3, (9990, 9990, 9990), -nav.in_angle, 0, 0)[0], 0)
        self.assertTrue(nav.revised)
        self.assertLess(nav.inward, original)
        self.assertAlmostEqual(nav.inward, (215-STOP_MM[1])/1000 - nav.cfg.margin)

    def test_blocked_return_does_not_swing_rear_early(self):
        nav = self.sim.collection.detour
        nav.step(0, (233, 9990, 9990), 0, 0, 0)
        nav.enter('return', 1)
        self.assertEqual(nav.step(2, (152, 9990, 9990), -nav.in_angle, 0, 0), (0, 0))
        self.assertEqual(nav.stage, 'help')

    def test_echo_between_beams_blocks_the_exit(self):
        nav = self.sim.collection.detour
        empty = (NO_ECHO_MM,)*3
        # Recorded left echo mid-sweep. All final rays missed the post.
        nav.step(0, (225, 215, 215), 0, 0, 0)
        nav.step(1, (9990, 262, 334), 75.1, 0, 0)
        nav.step(2, empty, 90, 0, 0)
        self.assertEqual(nav.stage, 'rear_scan')
        self.assertFalse(nav.rear_exit)
        self.assertEqual(nav.step(3, (352, 343, 344), 180, 0, 0), (0, 0))
        self.assertFalse(nav.rear_exit)
        self.assertEqual(nav.side, -1)

    def test_dead_end_requires_side_and_rear_checks(self):
        s = self.sim
        s._apply(dict(cmd='course', preset='trap', demo=True))
        c = s.collection
        while c.active and s.br.t < 15:
            s.step()
        self.assertTrue(c.detour.rear_checked)
        self.assertFalse(c.detour.rear_exit)
        self.assertEqual(c.detour.attempts, 2)
        self.assertEqual(c.phase, 'Нет прохода')
        self.assertIn('Освободите', c.message)
        self.assertEqual(c.wheels, (0, 0))
        self.assertFalse(c.active)
        self.assertTrue(all(s.br.course.layout()['blocks']))

    def test_gate_clear_approach(self):
        s = self.sim
        s._apply(dict(cmd='course', preset='gate'))
        s._apply(dict(cmd='collect'))
        b = s.br
        while b.t < 10 and not s.collection.pick:
            s.step()
            self.assertFalse(b.tw.uno.front_blocked)
        self.assertIsNotNone(s.collection.pick, s.command_error)
        self.assertGreater(b.d.qpos[0], .3)
        self.assertFalse(b.d.warning.number.any())
