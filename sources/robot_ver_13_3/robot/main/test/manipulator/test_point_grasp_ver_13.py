"""Без USB и камер. Используем штатные Link, ArmFeedback и кадры телеметрии."""
from dataclasses import asdict
import io
import json
from pathlib import Path
import struct
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch
import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / p) for p in ('common','vision','auto','manipulator','robot_main_ver_13')]
from arm_feedback_ver_13 import ArmFeedback
from control_points_ver_13 import ControlPoints, References
from point_observer_ver_13 import Observer, synchronized
from robot_common_ver_13 import Link, Perception, ST_NO_CMD, crc8
from vision_api_ver_13 import near_obs
from vision_color_floor_ver_13 import create_vision
from point_grasp_ver_13 import (CameraLock, CameraPoint, PointCycle, Route, StablePose,
                                camera_point, select_route)
import point_station_ver_13 as station

SIZE = (1280, 960)
TARGET = CameraPoint('розовый', 424, 497, -19.)


def view(t, u=424, phi=-19., color='розовый'):
    tube = near_obs(color, 0, .08, phi, .9, (u,497), t)
    tube.curved = True
    return Perception(t, [tube], near_ok=True)


class CameraTests(unittest.TestCase):
    def test_vision_13_actual_detector(self):
        vision = create_vision(str(ROOT/'calib/data'), ['розовый'], config=str(station.DEFAULT_CAMERA))
        # Профиль реальной камеры 1280x960. Отдельное второе пятно того же цвета
        # не должно теряться, когда детектор возвращает только одну цель.
        frame = np.full((960,1280,3), 180, np.uint8)
        cv2.ellipse(frame, (630,400), (160,155), 0, 0, 360, (120,8,210), 96)
        lock = CameraLock()
        for i in range(4):
            if i == 3:
                cv2.circle(frame, (915,590), 44, (120,8,210), -1)
            stamp = 10. + i*.25
            vision.cam = SimpleNamespace(latest=lambda: (stamp, frame, frame))
            result = vision.process()
            self.assertTrue(result.near_ok, vision.error)
            perc = Perception(result.t, result.near, near_ok=True)
            point = lock.observe(perc, vision.size, stamp+.25)
            if i == 2:
                self.assertIsNotNone(point)
            if i == 3:
                self.assertIsNone(camera_point(perc, vision.size))
                self.assertIsNone(point)

    def test_three_distinct_frames_and_reset(self):
        lock = CameraLock()
        for t in (1., 1., 1.25):
            self.assertIsNone(lock.observe(view(t), SIZE, t+.25))
        self.assertEqual(lock.observe(view(1.5), SIZE, 1.75), TARGET)
        self.assertIsNone(lock.observe(view(1.75, 455), SIZE, 2.))
        self.assertIsNone(lock.observe(view(2., 455), SIZE, 3.))
        self.assertIsNone(lock.observe(view(3., 455), SIZE, 3.))
        self.assertIsNone(lock.observe(view(3.2, 455), SIZE, 3.1))

    def test_axis_wrap_and_association(self):
        lock = CameraLock()
        for t, phi in enumerate([89., -89., 88.]):
            p = lock.observe(view(t*.2, phi=phi), SIZE, t*.2)
        self.assertEqual(p.phi, 89.)
        self.assertFalse(p.matches(TARGET))
        self.assertTrue(TARGET.matches(camera_point(view(2.,436), SIZE)))
        self.assertFalse(TARGET.matches(camera_point(view(2.,437), SIZE)))

    def test_ambiguous_or_invalid_camera(self):
        for changes in [dict(components=2), dict(t=0), dict(conf=.6), dict(px=(0,0)), dict(px=None),
                        dict(phi=float('nan')), dict(source='far'), dict(curved=False)]:
            p = view(1)
            vars(p.tubes[0]).update(changes)
            self.assertIsNone(camera_point(p, SIZE))
        p = view(1)
        p.tubes *= 2
        self.assertIsNone(camera_point(p, SIZE))
        with self.assertRaises(ValueError):
            select_route([Route('a', TARGET, {}), Route('b', TARGET, {})], TARGET)
        with self.assertRaises(ValueError):
            select_route([Route('a', TARGET, {})], CameraPoint('красный',424,497,-19))


def packet(fmt, *args):
    buf = struct.pack(fmt, *args)
    return buf + bytes([crc8(buf)])


class MemoryUno:
    """Только сериализация, датчики линейны исключительно для этого теста."""
    def __init__(self):
        self.data = bytearray()
        self.commands = []
        self.pose = [60, 82, 104]
        self.freeze = None
        self.mux = 4
        self.status = ST_NO_CMD
        self.ads_ok = True

    @property
    def in_waiting(self):
        return len(self.data)

    def read(self, n):
        result = bytes(self.data[:n])
        del self.data[:n]
        return result

    def write(self, buf):
        assert buf[-1] == crc8(buf[:-1])
        if buf[0] == 0xA6:
            assert buf[1] == 17
            self.mux = buf[3]
        else:
            assert len(buf) == 9 and buf[:4] == bytes([0xA5, 0, 0, 115]) and buf[7] == 64
            self.commands.append(tuple(buf[4:7]))
            self.status = 0
            for i, q in enumerate(buf[4:7]):
                if self.freeze != i:
                    self.pose[i] = q
        return len(buf)

    def feed(self):
        self.data.extend(packet('>BHHHhhhhhbbBBB', 0x5B,999,999,999,0,0,0,0,0,0,0,self.status,3,0))
        volts = .5 + self.pose[self.mux-4]*.01
        self.data.extend(packet('>BhBBB', 0x5F,round(volts/.0001875),self.ads_ok,self.mux,0))


class CycleTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.folder = Path(temp.name)
        self.now = 12.
        clock = patch('time.monotonic', lambda: self.now)
        clock.start()
        self.addCleanup(clock.stop)
        self.fb = ArmFeedback(temp.name, lambda: self.now)
        self.fb.points = {k: [[13,.63],[150,2.0]] for k in self.fb.points}
        self.fb.save()
        self.uno = MemoryUno()
        self.link = Link(self.uno)
        self.uno.data.extend(packet('>B14h', 0x5D,1010,*([0]*13)))
        for _ in range(8):
            self.scan()
        self.start = self.fb.pose()[0]
        self.arm = dict(start=[60,82,104], hover=[68,82,104], pick=[84,82,104],
                        grip=[84,82,80], lift=[60,82,80])
        self.route = Route.taught('test', TARGET, self.arm, SIZE, self.fb)
        self.cycle = PointCycle(self.link, self.fb, self.route, SIZE, self.start)

    def scan(self):
        self.now += .05
        self.uno.feed()
        station.scan(self.link, self.fb)

    def advance(self, until=None, frame=None):
        for _ in range(1600):
            if self.cycle.finished or self.cycle.phase == until:
                if until:
                    self.assertEqual(self.cycle.phase, until, self.cycle.message)
                return
            self.scan()
            t = round(self.now*5)/5 - .12
            self.cycle.tick(frame if frame is not None else view(t))
        self.fail('Цикл не завершился')

    def test_feedback_round_trip(self):
        self.advance()
        self.assertEqual(self.cycle.phase, 'check_hold', self.cycle.message)
        commands = self.uno.commands
        self.assertEqual(commands[0], (60,82,104))
        self.assertEqual(commands[-1], (60,82,80))
        self.assertEqual({q[1] for q in commands}, {82})
        self.assertTrue(all(a == 84 for a,b,c in commands if 80<c<104))
        for prev, curr in zip(commands, commands[1:]):
            self.assertLessEqual(sum(abs(a-b) for a,b in zip(prev,curr)), 4)

    def test_asynchronous_acquisition_then_execute(self):
        def sleep(dt):
            self.now += dt
            self.uno.feed()
        def observe():
            return view(int(self.now*4)/4 - .2)
        rig = SimpleNamespace(auto=SimpleNamespace(perception=observe), vision=SimpleNamespace(size=SIZE))
        with patch('time.sleep', sleep), patch('builtins.print'):
            pose, p = station.acquire(rig, self.link, self.fb, 'run')
            self.assertEqual(p, TARGET)
            self.assertFalse(self.uno.commands)
            station.execute(rig, self.link, self.fb, self.route, pose)
            self.assertEqual(self.uno.commands[-1], (60,82,80))

    def test_unmeasured_profile_never_opens_usb(self):
        args = SimpleNamespace(calib=self.folder/'missing', points='run', elbow_mounted=True)
        with patch.object(Link, 'open_real') as port, patch('builtins.print'):
            self.assertEqual(station.run_points(args, None), 1)
            port.assert_not_called()

    def test_uncalibrated_monitor_reads_only(self):
        obs = SimpleNamespace(auto=SimpleNamespace(perception=lambda: view(self.now)),
                              base_mark=False, vision=SimpleNamespace(size=SIZE))
        fb = ArmFeedback(self.folder/'empty', lambda: self.now)
        def sleep(duration):
            self.now += duration
            self.uno.feed()
        with patch('time.sleep', sleep), patch('builtins.print'):
            station.monitor(obs, self.link, fb, .9)
        self.assertFalse(self.uno.commands)
        self.assertIsNone(obs.point_status['angles'])
        self.assertTrue(all(obs.point_status['arm']['mv']))
        self.assertEqual(obs.point_status['observed']['u'], TARGET.u)

    def test_removed_elbow_blocks_even_calibrated_station(self):
        with patch.object(Link, 'open_real') as usb, patch.object(station, 'create_vision') as cam, \
                patch('builtins.print'):
            for mode in ('monitor', 'calibrate', 'teach', 'check', 'run'):
                args = SimpleNamespace(calib=self.folder, points=mode, elbow_mounted=False)
                self.assertEqual(station.run_points(args, None), 1)
            cam.assert_not_called()
            usb.assert_not_called()

    def test_corrupt_adc_packet_stops_before_next_command(self):
        self.advance('hover')
        packet_bytes = bytearray(packet('>BhBBB', 0x5F, 8000, 1, self.uno.mux, 0))
        packet_bytes[-1] ^= 1
        self.uno.data.extend(packet_bytes)
        count = len(self.uno.commands)
        self.advance()
        self.assertEqual(self.cycle.phase, 'stop')
        self.assertEqual(len(self.uno.commands), count)

    def test_actual_elbow_is_latched_instead_of_teaching_value(self):
        self.uno.pose[1] = 84
        for _ in range(6):
            self.scan()
        self.cycle = PointCycle(self.link, self.fb, self.route, SIZE, self.fb.pose()[0])
        self.advance()
        self.assertEqual(self.cycle.phase, 'check_hold')
        self.assertEqual({q[1] for q in self.uno.commands}, {84})

    def test_learning_and_persistence(self):
        stable = StablePose(self.now)
        for _ in range(17):
            self.scan()
            self.assertIsNone(stable.observe(self.fb))
            self.assertIsNone(stable.observe(self.fb))
        self.scan()
        actual = stable.observe(self.fb)
        self.assertEqual(list(map(round, actual)), self.arm['start'])
        path = self.folder/'points.json'
        station.save_routes(path, ['cal'], [self.route])
        self.assertEqual(station.load_routes(path, ['cal'], SIZE, self.fb), [self.route])
        with self.assertRaises(ValueError):
            station.load_routes(path, ['changed'], SIZE, self.fb)
        self.arm['grip'][1] += 8
        with self.assertRaisesRegex(ValueError, 'CH8'):
            Route.taught('test', TARGET, self.arm, SIZE, self.fb)

    def test_no_boot_motion_wrong_firmware_start_or_route(self):
        for fw, pose in [(10, self.start), (-1010, self.start), (1010, [60,92,104])]:
            self.link.uno_cfg['fw'] = fw
            with self.assertRaises(ValueError):
                PointCycle(self.link, self.fb, self.route, SIZE, pose)
        for key, joint, bad in [('lift',1,85), ('hover',0,170), ('grip',2,104), ('lift',0,84)]:
            arm = asdict(self.route)['arm']
            arm[key][joint] = bad
            with self.assertRaises(ValueError):
                Route('x', TARGET, arm).validate(SIZE, self.fb)
        self.assertFalse(self.uno.commands)

    def test_target_lost_or_frame_reused(self):
        self.advance('confirm')
        self.advance(frame=view(self.now))
        self.assertEqual(self.cycle.phase, 'stop')
        self.assertEqual(max(q[0] for q in self.uno.commands), 68)
        self.assertTrue(all(q[2] == 104 for q in self.uno.commands))

    def test_displacement_prevents_first_command(self):
        self.advance(frame=view(self.now, 455))
        self.assertEqual(self.cycle.phase, 'stop')
        self.assertFalse(self.uno.commands)

    def test_elbow_drift(self):
        self.advance('hover')
        self.uno.freeze = 1
        self.uno.pose[1] = 74
        self.advance()
        self.assertIn('CH8', self.cycle.message)
        self.assertEqual({q[1] for q in self.uno.commands}, {82})
        self.assertEqual({q[2] for q in self.uno.commands}, {104})

    def test_stalled_shoulder(self):
        self.uno.freeze = 0
        self.advance()
        self.assertEqual(self.cycle.phase, 'stop')
        self.assertLessEqual(max(q[0] for q in self.uno.commands), 64)

    def test_stalled_jaws_do_not_allow_lift(self):
        self.uno.freeze = 2
        self.advance()
        self.assertEqual(self.cycle.phase, 'stop')
        self.assertEqual(self.uno.commands[-1], (84,82,100))

    def test_ads_failure_latches_stop(self):
        self.advance('pick')
        before = len(self.uno.commands)
        self.uno.ads_ok = False
        self.advance()
        self.assertEqual(self.cycle.phase, 'stop')
        self.uno.ads_ok = True
        self.scan()
        self.cycle.tick(view(self.now))
        self.assertEqual(len(self.uno.commands), before)

    def test_command_watchdog_and_silence(self):
        self.advance('hover')
        self.uno.status = ST_NO_CMD
        self.advance()
        self.assertEqual(self.cycle.phase, 'stop')
        self.assertIn('Uno', self.cycle.message)

    def test_host_pause(self):
        self.advance('pick')
        self.now += .3
        self.advance()
        self.assertEqual(self.cycle.phase, 'stop')
        self.assertIn('задержка', self.cycle.message)

    def test_target_disappears_just_before_shoulder_moves_down(self):
        self.advance('pick')
        self.advance(frame=Perception(self.now, near_ok=True))
        self.assertEqual(self.cycle.phase, 'stop')
        self.assertEqual(max(q[0] for q in self.uno.commands), 68)

    def test_motion_between_scan_and_first_command(self):
        self.uno.pose[0] += 6
        for _ in range(6):
            self.scan()
        cycle = PointCycle(self.link, self.fb, self.route, SIZE, self.start)
        cycle.tick(view(self.now))
        self.assertEqual(cycle.phase, 'stop')
        self.assertFalse(self.uno.commands)

    def test_jaws_drift_on_lift(self):
        self.advance('lift')
        self.uno.freeze = 2
        self.uno.pose[2] += 8
        self.advance()
        self.assertEqual(self.cycle.phase, 'stop')
        self.assertIn('раскрытия', self.cycle.message)


class PairTests(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.path = Path(folder.name)
        self.fb = ArmFeedback(self.path, lambda: 10.)
        self.fb.samples = {4:(9.8, 1.1), 8:(9.9, 1.2), 6:(10., 1.5)}

    def test_time_aligned_arm_and_lost_sensor(self):
        points = ControlPoints(self.fb)
        arm, offsets = points.update(9.88)
        self.assertEqual(offsets, [-80,20,120])
        self.assertEqual(arm['mv'], [1100,1200,1500])
        self.assertIsNone(arm['deg'])
        self.assertIsNone(arm['xyz_cm'])
        self.assertIsNone(points.update(9.7)[1])
        self.fb.samples[6] = (10., 0.)
        self.assertEqual(points.update(9.88)[0]['mv'], [1100,1200,None])
        self.assertIsNone(points.update(9.88)[1])

    def test_robot_coordinates_require_calibration_and_mark(self):
        geometry = dict(l1=12, l2=14, shoulder_h=8, q1_zero=60, q1_sign=1,
                        q2_zero=70, q2_sign=1, calibrated=True)
        mount = dict(cam_x_m=.02, cam_z_m=.08, arm_right_of_cam_cm=3,
                     arm_ahead_of_cam_cm=2, arm_yaw_deg=90, calibrated=True)
        self.fb.points = {k: [[13,.63],[150,2.0]] for k in self.fb.points}
        self.fb.save()
        self.assertIsNone(ControlPoints(self.fb, True).mount)
        for name, data in [('frames',mount),('arm_geometry',geometry)]:
            (self.path/(name+'.json')).write_text(json.dumps(data), encoding='utf-8')
        self.assertIsNone(ControlPoints(self.fb).update()[0]['xyz_cm'])
        points = ControlPoints(self.fb, True)
        self.assertIsNone(points.update()[0]['xyz_cm'])
        self.fb.samples = {ch: (10., v) for ch, (_,v) in self.fb.samples.items()}
        arm, _ = points.update(10.)
        self.assertEqual(arm['xyz_cm'], [31., 8., 10.])
        self.assertEqual(arm['elbow_cm'], [17., 8., 10.])

    def row(self, t=1., mv=(1100,1200,1500)):
        state = dict(target=dict(color='розовый', px=[424,497], size=[1280,960]),
                     arm=dict(mv=list(mv)), offset_ms=[-80,20,120], paired=True, status='ok')
        return dict(observe=True, near_ok=True, control_points=state, control_frame_t=t, t=t,
                    adc=dict(frames=round(t*20), errors=10, raw=8000, mux=4, gain=0, ok=True))

    def test_incomplete_adc_cannot_be_paired(self):
        mon = Observer()
        for t in (1, 1.3, 1.6):
            data = self.row(t, (1200,1100,None))
            data['adc'].update(mux=6, raw=0)
            self.assertFalse(mon.add(data))
            self.assertFalse(mon.add(data))
        self.assertEqual(mon.raw[6], [0]*3)
        self.assertEqual(mon.pairs, 0)
        for offsets in [[-190,10,100], [-170,0,170], None]:
            data = self.row()
            data['control_points']['offset_ms'] = offsets
            self.assertFalse(synchronized(data))

    def test_observe_http_only_and_save_stable_reference(self):
        args = SimpleNamespace(points='observe', calib=self.path, point_name='точка', elbow_mounted=True,
                               point_url=None, seconds=5)
        replies = [io.BytesIO(json.dumps(self.row(t)).encode()) for t in (1.,1.,1.25,1.5)]
        with patch.object(Link, 'open_real') as usb, patch.object(station, 'create_vision') as camera, \
                patch('point_observer_ver_13.build_opener') as http, patch('time.sleep'), patch('builtins.print'):
            http.return_value.open.side_effect = replies
            self.assertEqual(station.run_points(args, None), 0)
            usb.assert_not_called()
            camera.assert_not_called()
            self.assertEqual(http.return_value.open.call_count, 4)
        refs = References(self.path/'control_points.json')
        self.assertEqual(refs.refs['точка']['arm']['mv'], [1100,1200,1500])
        with self.assertRaises(ValueError):
            refs.store('точка', self.row()['control_points'])
        self.assertFalse((self.path/'point_grasps.json').exists())

    def test_bad_timing_or_jitter_resets_pair(self):
        mon = Observer()
        for t in (1.,1.25):
            self.assertFalse(mon.add(self.row(t)))
        self.assertFalse(mon.add(self.row(1.5, (1100, 1230, 1500))))
        self.assertFalse(mon.add(self.row(1.75)))
        data = self.row(2.)
        data['control_points']['target']['px'][0] += 30
        self.assertFalse(mon.add(data))
        self.assertEqual(len(mon.history), 1)


if __name__ == '__main__':
    unittest.main()
