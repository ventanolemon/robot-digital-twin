"""Run: python3 -m unittest discover -s tests -v (no hardware needed)."""
import copy
import importlib.util
import json
import math
from pathlib import Path
import struct
import subprocess
import sys
import tempfile
import time
import types
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

import Test_Manip as app
from configuration import load_settings, save_settings
from motion import HOME, ROT_STOP, Player, aim_steps, pick_place_steps, wave_steps
from target_gate import TargetGate
from teaching import TeachingSession
from uno_link import TelemetryParser, UnoLink, arm_packet, crc8


def settings():
    return load_settings(ROOT / 'settings.json')[0]


def taught():
    c = settings()
    # Synthetic, not a calibration for the real robot.
    c['test2'] = dict(calibrated=True, floor_pose=[135, 45], lift_pose=[90, 90],
                      drop_pose=[110, 80], to_rear=dict(command=123, seconds=1.6),
                      to_front=dict(command=107, seconds=1.7))
    return c


def tlm(status=0, start=0x5B, length=23):
    b = bytearray([start] + [0]*(length-2))
    if start == 0x5B:
        b[19] = status
    elif start == 0x5A:
        b[-1] = status
    return bytes(b) + bytes([crc8(b)])


class FakeSerial:
    def __init__(self, **kwargs):
        self.writes = []
        self.closed = False
        self.telemetry = True
        self.partial = False

    @property
    def in_waiting(self):
        return 23 if self.telemetry else 0

    def read(self, n):
        return tlm() if n else b''

    def write(self, data):
        self.writes.append(bytes(data))
        return len(data)-1 if self.partial else len(data)

    def reset_input_buffer(self):
        pass

    def close(self):
        self.closed = True


class ProtocolTests(unittest.TestCase):
    def test_crc_reference_vector(self):
        self.assertEqual(crc8(b'123456789'), 0xF4)

    def test_all_wheel_bytes_zero_and_base_field(self):
        for q1 in (13, 90, 167):
            for q2 in (13, 90, 167):
                for grip in (26, 90, 124):
                    for base in (95, 107, 115, 123, 135):
                        b = arm_packet((q1, q2, grip), base=base)
                        self.assertEqual(b[:4], bytes([0xA5, 0, 0, base]))
                        self.assertEqual(b[4:8], bytes([q1, q2, grip, 1]))
                        self.assertEqual(len(b), 9)
                        self.assertEqual(crc8(b[:-1]), b[-1])

    def test_invalid_commands_rejected(self):
        for pose in ((12, 90, 90), (90, 168, 90), (90, 90, 125), (math.nan, 90, 90), (90, math.inf, 90)):
            with self.subTest(pose=pose), self.assertRaises(ValueError):
                arm_packet(pose)
        for base in (0, 180, math.nan, 115.5):
            with self.subTest(base=base), self.assertRaises(ValueError):
                arm_packet(HOME, base=base)

    def test_telemetry_fragmentation_noise_and_crc(self):
        p = TelemetryParser()
        bad = bytearray(tlm(3))
        bad[-1] ^= 1
        stream = b'garbage' + bytes(bad) + tlm(2)
        result = []
        for b in stream:
            result += p.feed(bytes([b]))
        self.assertEqual(result, [2])

    def test_auxiliary_frames_do_not_count_as_primary_telemetry(self):
        p = TelemetryParser()
        self.assertEqual(p.feed(tlm(start=0x5E, length=6)), [])
        self.assertEqual(p.feed(tlm(1)), [1])

    def test_legacy_telemetry(self):
        for length in (7, 11):
            self.assertEqual(TelemetryParser().feed(tlm(2, 0x5A, length)), [2])


class LinkTests(unittest.TestCase):
    def setUp(self):
        self.cfg = settings()
        self.cfg['serial'].update(boot_wait_s=0, telemetry_timeout_s=0.2, command_timeout_s=0.2)
        self.serial = FakeSerial()
        self.link = None

    def tearDown(self):
        if self.link:
            self.link.close()

    def open(self):
        self.link = UnoLink(self.cfg['serial'], self.cfg['arm'], port='FAKE', serial_factory=lambda **kw: self.serial)
        return self.link

    def keep_alive(self, seconds, base=ROT_STOP):
        end = time.monotonic()+seconds
        while time.monotonic() < end:
            self.link.command((100, 85, 90), base)
            time.sleep(0.01)

    def test_no_commands_before_protocol_verification(self):
        self.serial.telemetry = False
        with self.assertRaises(RuntimeError):
            self.open()
        self.assertEqual(self.serial.writes, [])
        self.assertTrue(self.serial.closed)

    def test_heartbeat_and_stop_on_close(self):
        self.open()
        self.keep_alive(0.2, 123)
        self.link.close()
        self.assertGreaterEqual(len(self.serial.writes), 3)
        self.assertTrue(any(b[3] == 123 for b in self.serial.writes))
        self.assertEqual(self.serial.writes[-1][3:7], bytes([115, 100, 85, 90]))
        self.assertTrue(all(b[1:3] == b'\x00\x00' for b in self.serial.writes))
        self.assertTrue(self.serial.closed)

    def test_base_lease_expires_before_main_loop_timeout(self):
        self.cfg['serial']['command_timeout_s'] = 0.5
        self.open()
        self.keep_alive(0.12, 123)
        count = len(self.serial.writes)
        time.sleep(0.2)
        self.assertTrue(any(b[3] == ROT_STOP for b in self.serial.writes[count:]))
        self.assertIsNone(self.link.error)

    def test_stalled_main_loop_latches_fault_and_neutral(self):
        self.open()
        self.keep_alive(0.1, 123)
        time.sleep(0.3)
        with self.assertRaises(RuntimeError):
            self.link.command(HOME)
        self.assertEqual(self.serial.writes[-1][3], ROT_STOP)

    def test_lost_telemetry_latches_fault(self):
        self.open()
        self.serial.telemetry = False
        with self.assertRaises(RuntimeError):
            self.keep_alive(0.4)

    def test_partial_write_stops_link(self):
        self.open()
        self.serial.partial = True
        time.sleep(0.15)
        with self.assertRaises(RuntimeError):
            self.link.check()


class ScenarioTests(unittest.TestCase):
    def test_wave_finishes_at_home_and_never_turns_base(self):
        steps = wave_steps(settings())
        self.assertEqual(steps[-1].pose, HOME)
        self.assertTrue(all(s.base == ROT_STOP for s in steps))
        self.assertTrue(any(s.pose[2] == 120 for s in steps))
        self.assertTrue(any(s.pose[2] == 40 for s in steps))

    def test_untrained_pick_place_is_blocked(self):
        with self.assertRaisesRegex(ValueError, 'не обучен'):
            pick_place_steps(settings())

    def test_pick_place_order_and_grip(self):
        steps = pick_place_steps(taught())
        names = [s.name for s in steps]
        close = names.index('Сжать')
        lift = names.index('Поднять')
        rear = names.index('Повернуть к заднему контейнеру')
        release = names.index('Отпустить предмет')
        front = names.index('Вернуться вперёд')
        self.assertTrue(close < lift < rear < release < front)
        self.assertEqual(steps[rear].pose, (90, 90, 40))
        self.assertEqual(steps[front].pose, (90, 90, 120))
        self.assertEqual(steps[-1].pose, HOME)
        self.assertTrue(all(steps[i-1].pose == s.pose for i, s in enumerate(steps) if s.base != ROT_STOP))

    def test_invalid_turn_direction_is_blocked(self):
        c = taught()
        c['test2']['to_front']['command'] = c['test2']['to_rear']['command']
        with self.assertRaises(ValueError):
            pick_place_steps(c)

    def test_out_of_range_taught_pose_is_blocked(self):
        c = taught()
        c['test2']['floor_pose'] = [180, 80]
        with self.assertRaises(ValueError):
            pick_place_steps(c)

    def test_aim_left_right_and_center(self):
        c = settings()
        left = aim_steps(c, dict(u=0.2, v=0.5))
        right = aim_steps(c, dict(u=0.8, v=0.5))
        middle = aim_steps(c, dict(u=0.5, v=0.5))
        self.assertLess(left[0].base, ROT_STOP)
        self.assertGreater(right[0].base, ROT_STOP)
        self.assertTrue(all(s.base == ROT_STOP for s in middle))
        self.assertTrue(all(s.pose[2] == HOME[2] for s in right))
        self.assertLessEqual(right[0].seconds, c['test3']['max_turn_s'])

    def test_aim_direction_can_be_inverted(self):
        c = settings()
        c['test3']['base_direction'] = -1
        self.assertLess(aim_steps(c, dict(u=0.8, v=0.5))[0].base, ROT_STOP)

    def test_player_rate_bound_and_end_stop(self):
        c = taught()
        steps = pick_place_steps(c)
        player = Player(steps)
        previous = HOME
        for _ in range(20000):
            pose, base = player.advance(5.0)  # a long stall must not skip the path
            self.assertLessEqual(max(abs(a-b) for a, b in zip(pose, previous)), c['arm']['speed_deg_s']*0.05+1e-9)
            self.assertEqual(arm_packet(pose, base=base)[1:3], b'\x00\x00')
            previous = pose
            if player.done:
                break
        self.assertTrue(player.done)
        self.assertEqual(player.base, ROT_STOP)
        self.assertEqual(player.pose, HOME)


class TargetTests(unittest.TestCase):
    def setUp(self):
        self.cfg = settings()['test3']
        self.gate = TargetGate(self.cfg)
        self.target = dict(u=0.7, v=0.4)

    def test_stationary_target_confirmed(self):
        result = None
        for i in range(6):
            result = self.gate.update(self.target, i*0.15, i*0.15+0.01)
        self.assertEqual(result, self.target)

    def test_duplicate_frame_is_not_recounted(self):
        for _ in range(20):
            self.assertIsNone(self.gate.update(self.target, 0, 0.1))

    def test_moving_target_is_not_confirmed(self):
        for i in range(10):
            self.assertIsNone(self.gate.update(dict(u=0.2+i*0.06, v=0.5), i*0.1, i*0.1))

    def test_loss_resets_confirmation(self):
        for i in range(3):
            self.gate.update(self.target, i*0.2, i*0.2)
        self.gate.update(None, 0.6, 0.6)
        self.assertIsNone(self.gate.update(self.target, 0.8, 0.8))

    def test_stale_or_invalid_target_rejected(self):
        self.assertIsNone(self.gate.update(self.target, 0, 2))
        self.assertIsNone(self.gate.update(dict(u=math.nan, v=0.5), 1, 1))


class TeachingTests(unittest.TestCase):
    def setUp(self):
        self.s = TeachingSession(settings())

    def set_pose(self, p):
        self.s.pose = self.s.target = tuple(p)

    def turn(self, key, now):
        self.s.handle(key, now)
        for i in range(1, 21):
            self.s.tick(0.02, now+i*0.02)
        self.s.handle(' ', now+0.4)

    def test_front_must_be_marked(self):
        with self.assertRaises(ValueError):
            self.s.handle('1', 0)

    def test_cannot_save_while_moving(self):
        self.s.handle('f', 0)
        self.s.handle('q', 0)
        with self.assertRaises(ValueError):
            self.s.handle('1', 0)

    def test_full_teaching_records_both_turns(self):
        self.s.handle('f', 0)
        self.set_pose((135, 45, 40))
        self.s.handle('1', 0)
        self.set_pose((90, 90, 40))
        self.s.handle('2', 0)
        self.turn('x', 0.1)
        self.set_pose((110, 80, 40))
        self.s.handle('3', 0.6)
        self.set_pose((90, 90, 40))
        self.turn('z', 0.7)
        self.s.handle('4', 1.2)
        self.assertTrue(self.s.saved)
        self.assertTrue(self.s.profile['calibrated'])
        self.assertEqual(self.s.profile['floor_pose'], [135, 45])
        self.assertGreater(self.s.profile['to_rear']['command'], ROT_STOP)
        self.assertLess(self.s.profile['to_front']['command'], ROT_STOP)

    def test_mixed_turns_cannot_be_measured_as_180_degrees(self):
        self.s.rotation_starts = 1
        self.s.measured_continuous = True
        self.s.spent = {-1: 0.2, 1: 0.4}
        with self.assertRaises(ValueError):
            self.s._turn_record()

    def test_separate_pulses_cannot_be_saved_as_continuous_turn(self):
        self.s.spent = {-1: 0, 1: 0.4}
        self.s.rotation_starts = 2
        self.s.measured_continuous = True
        with self.assertRaises(ValueError):
            self.s._turn_record()

    def test_space_stops_without_opening_or_homing(self):
        self.set_pose((100, 80, 40))
        self.s.handle('j', 0)
        self.s.tick(0.02, 0.02)
        self.s.handle(' ', 0.03)
        self.assertEqual(self.s.base, ROT_STOP)
        self.assertEqual(self.s.target, (100, 80, 40))


class ApplicationTests(unittest.TestCase):
    def test_default_dry_run_opens_no_hardware(self):
        with patch.object(app, 'UnoLink') as link:
            self.assertEqual(app.run(app.arguments([])), 0)
            link.assert_not_called()

    def test_unknown_test2_opens_no_hardware(self):
        with patch.object(app, 'UnoLink') as link, self.assertRaises(ValueError):
            app.run(app.arguments(['--test', '2', '--execute']))
        link.assert_not_called()

    def test_test3_without_camera(self):
        with patch.object(app, 'UnoLink') as link:
            self.assertEqual(app.run(app.arguments(['--test', '3', '--target', '0.8', '0.4'])), 0)
            link.assert_not_called()

    def test_cli_works_from_another_directory(self):
        result = subprocess.run([sys.executable, str(ROOT/'Test_Manip.py'), '--check'],
                                cwd=tempfile.gettempdir(), capture_output=True)
        self.assertEqual(result.returncode, 0, result.stderr)

    def test_configuration_rejects_non_finite_angles(self):
        c = settings()
        c['test3']['reach_pose'] = [float('nan'), 80]
        with tempfile.TemporaryDirectory() as d:
            p = Path(d)/'settings.json'
            p.write_text(json.dumps(c), encoding='utf-8')
            with self.assertRaises(ValueError):
                load_settings(p)

    def test_atomic_profile_save_roundtrip(self):
        with tempfile.TemporaryDirectory() as d:
            p = Path(d)/'settings.json'
            save_settings(p, taught())
            c, _ = load_settings(p)
            self.assertTrue(c['test2']['calibrated'])
            self.assertFalse(p.with_suffix('.json.tmp').exists())

    def test_execute_player_end_to_end_with_fake_clock_and_link(self):
        class Clock:
            now = 0.0
            def monotonic(self):
                return self.now
            def sleep(self, delay):
                self.now += delay
        class Link:
            def __init__(self):
                self.packets = []
            def command(self, pose, base=ROT_STOP):
                self.packets.append(arm_packet(pose, base=base))
        c = taught()
        link = Link()
        with patch.object(app, 'time', Clock()):
            app.play(pick_place_steps(c), c, link)
        self.assertTrue(any(p[3] > ROT_STOP for p in link.packets))
        self.assertTrue(any(p[3] < ROT_STOP for p in link.packets))
        self.assertTrue(all(p[1:3] == b'\x00\x00' for p in link.packets))
        self.assertEqual(link.packets[-1][3:7],
                         bytes([ROT_STOP, round(HOME[0]), round(HOME[1]), round(HOME[2])]))

    def test_camera_failure_does_not_open_uno(self):
        vision = types.ModuleType('color_vision')
        class BrokenCamera:
            def __init__(self, *a):
                raise RuntimeError('camera unavailable')
        vision.VisionWorker = BrokenCamera
        with patch.dict(sys.modules, {'color_vision': vision}), patch.object(app, 'UnoLink') as link:
            with self.assertRaises(RuntimeError):
                app.run(app.arguments(['--test', '3', '--execute']))
            link.assert_not_called()

    def test_stale_camera_does_not_open_uno_and_is_closed(self):
        vision = types.ModuleType('color_vision')
        closed = []
        class StaleCamera:
            def __init__(self, *a):
                pass
            def get(self):
                return (1, time.monotonic()-5, None, None)
            def close(self):
                closed.append(True)
        vision.VisionWorker = StaleCamera
        with patch.dict(sys.modules, {'color_vision': vision}), patch.object(app, 'UnoLink') as link:
            with self.assertRaises(RuntimeError):
                app.run(app.arguments(['--test', '3', '--execute']))
            link.assert_not_called()
        self.assertEqual(closed, [True])


@unittest.skipUnless(importlib.util.find_spec('cv2') is not None, 'OpenCV is not installed locally')
class VisionTests(unittest.TestCase):
    def test_red_mask_detects_correct_side_and_ignores_blue(self):
        import cv2
        import numpy as np
        from color_vision import detect
        ranges = json.loads((ROOT/'color_settings.json').read_text())['color_ranges']['RED']
        image = np.zeros((480, 640, 3), np.uint8)
        cv2.rectangle(image, (450, 180), (510, 240), (0, 0, 255), -1)
        cv2.rectangle(image, (100, 180), (250, 350), (255, 0, 0), -1)
        target = detect(image, ranges, 150)
        self.assertGreater(target['u'], 0.7)

    def test_border_clipped_target_and_noise_are_rejected(self):
        import cv2
        import numpy as np
        from color_vision import detect
        ranges = json.loads((ROOT/'color_settings.json').read_text())['color_ranges']['RED']
        image = np.zeros((480, 640, 3), np.uint8)
        cv2.rectangle(image, (0, 100), (80, 200), (0, 0, 255), -1)
        image[300, 300] = (0, 0, 255)
        self.assertIsNone(detect(image, ranges, 150))


if __name__ == '__main__':
    unittest.main()
