"""Штатные модули комплекта. Вместо железа подставляются только USB и источник BGR-кадров."""
import json
import struct
import sys
import tempfile
import time
import unittest
from pathlib import Path
from unittest.mock import patch
from urllib.request import urlopen

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / folder) for folder in ('robot_main_ver_13', 'common', 'vision', 'auto', 'manipulator')]
sys.path.insert(0, str(ROOT / 'test' / 'link'))
from test_link_ver_13 import FakeSer, v5, whl
import robot_main_ver_13 as main
from arm_feedback_ver_13 import ArmFeedback, CHANNELS, fit
from robot_common_ver_13 import Link, crc8, RobotState
from vision_api_ver_13 import load_vision
from vision_color_floor_ver_13 import cfd

DATA = ROOT / 'calib' / 'data'


def adc(raw, mux, gain=0, ok=True):
    payload = struct.pack('>BhBBB', 0x5F, raw, int(ok), mux, gain)
    return payload + bytes([crc8(payload)])


class FeedbackTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.now = 10.0
        self.fb = ArmFeedback(self.temp.name, lambda: self.now)
        self.serial = FakeSer()
        self.link = Link(self.serial)
        self.fb.points = {'CH4': [[10, 0.6], [150, 2.0]], 'CH8': [[10, 2.9], [150, 1.5]],
                          'CH6': [[30, 0.8], [130, 1.8]]}
        self.fb.save()

    def feed(self, volts, mux, gain=0, ok=True):
        self.now += 0.05
        self.serial.data.extend(adc(round(volts / 0.0001875), mux, gain, ok))
        self.link.poll()
        self.fb.poll(self.link)

    def test_scanner_waits_for_confirmed_input_and_checks_crc(self):
        self.feed(1.0, 4, gain=1)
        self.assertEqual(bytes(self.serial.sent)[:4], bytes([0xA6, 18, 0, 0]))
        self.serial.sent.clear()
        for mux, volts in ((4, 1.4), (5, 2.2), (6, 1.7)):
            self.feed(3.2, mux)  # первое значение после переключения может быть от предыдущего входа
            self.assertNotIn(CHANNELS[mux-4], self.fb.raw())
            self.feed(volts, mux)
            self.assertEqual(bytes(self.serial.sent)[-5:-1], bytes([0xA6, 17, 0, 4 + (mux-3) % 3]))
        angles, error = self.fb.pose()
        self.assertEqual(error, '')
        np.testing.assert_allclose(angles, [90, 80, 120], atol=0.02)
        self.assertTrue(self.fb.arrived([90, 80, 120], 10.0))
        self.assertFalse(self.fb.arrived([90, 90, 120], 10.0))
        self.assertFalse(self.fb.arrived(angles, self.now))
        count = self.link.adc_frames
        packet = adc(900, 4)
        self.serial.data.extend(packet[:-1] + bytes([packet[-1] ^ 1]) + v5() + whl())
        self.link.poll()
        self.assertEqual(self.link.adc_frames, count)
        self.assertTrue(self.link.wheels_ok)
        self.serial.data.extend(packet[:3])
        self.link.poll()
        self.assertEqual(self.link.adc_frames, count)
        self.serial.data.extend(packet[3:])
        self.link.poll()
        self.assertEqual(self.link.adc_frames, count + 1)
        self.feed(0, 4, ok=False)
        self.assertEqual(self.fb.raw(), {})
        self.assertIsNone(self.fb.pose()[0])

    def test_calibration_and_legacy_sweep(self):
        legacy = json.loads((DATA / 'servo_fb.json').read_text(encoding='utf-8'))
        with self.assertRaises(ValueError):
            fit(legacy['servo_fb']['points'])
        self.assertIsNotNone(ArmFeedback(self.temp.name).calibration.get(8))
        previous = self.fb.path.read_bytes()
        self.fb.points['CH8'] = [[0, 0.0], [90, 0.0]]
        with self.assertRaises(ValueError):
            self.fb.save()
        self.assertEqual(previous, self.fb.path.read_bytes())
        self.fb.samples = {4: (self.now, 1.4), 8: (self.now, 2.2), 6: (self.now, 0)}
        self.assertIn('CH6', self.fb.pose()[1])
        self.fb.samples[6] = (self.now, 1.7)
        self.now += 1
        self.assertIsNone(self.fb.pose()[0])

    def test_learning_and_mission_receive_measurements(self):
        for mux, volts in ((4, 1.4), (5, 2.2), (6, 1.0)):
            self.feed(0, mux)
            self.feed(volts, mux)
        auto, _, mission = main.build_auto(None, self.temp.name)
        robot = main.Robot(None, auto, mission=mission, feedback=self.fb)
        robot.teach_place()
        self.assertEqual(auto.grasp.calib.place_pose, (90, 80))
        self.assertNotEqual(list(auto.grasp.calib.place_pose), robot.arm_target[1:3])
        robot.set_mode('АВТО')
        with patch.object(mission, 'step', wraps=mission.step) as capture:
            robot.step_auto(self.link, 0.05)
        state = capture.call_args.args[0]
        np.testing.assert_allclose(state.arm, [115, 90, 80, 50], atol=0.02)
        self.assertFalse(state.arm_arrived)
        self.assertEqual(state.arm_feedback_error, '')

    def test_tick_stops_on_feedback_loss(self):
        robot = main.Robot(None, None, feedback=self.fb)
        auto, _, mission = main.build_auto(None, self.temp.name)
        robot.auto, robot.mission, robot.mode = auto, mission, 'АВТО'
        mission.sub = 'Сбор'
        robot.vl = robot.vr = 35
        robot.set_arm([115, 100, 100, 90])
        self.serial.data.extend(v5() + adc(1, 4, ok=False))
        main.tick(robot, self.link, 0.05)
        self.assertEqual(mission.sub, 'Аварийный останов')
        self.assertIn('CH4', mission.stop_reason)
        self.assertEqual(self.serial.sent[-9:-6], bytes([0xA5, 0, 0]))
        self.assertEqual(robot.arm_target, robot.arm)

    def test_stalled_grasp_and_placement(self):
        auto, _, _ = main.build_auto(None, self.temp.name)
        grasp = auto.grasp
        grasp.calib.pose = (55, 60)
        grasp.grasp_i, grasp.grasp_t = 1, time.monotonic() - 7
        grasp.arm_out = None
        state = RobotState(999, 0, 0, [115, 80, 80, 120], False)
        grasp.st_grasp(None, state, None)
        self.assertEqual(grasp.status, 'arm_fault')
        auto.place_phase, auto.place_i, auto.place_t = 'arm', 0, grasp.grasp_t
        self.assertEqual(auto._place(state).status, 'arm_fault')
        self.assertEqual(auto.placed_count, 0)


class VisionTests(unittest.TestCase):
    def setUp(self):
        self.vision = load_vision('vision_color_floor_ver_13', str(DATA))

    def test_calibration_against_floor_marks(self):
        folder = Path(cfd.__file__).parent
        profile = json.loads((folder / 'floor_calibration_raspberry_pi.json').read_text(encoding='utf-8'))
        projected = [cfd.image_to_floor(pt, self.vision.H) for pt in profile['image_points_px']]
        errors = np.linalg.norm(np.asarray(projected) - profile['floor_points_cm'], axis=1)
        self.assertAlmostEqual(np.sqrt(np.mean(errors**2)), profile['reprojection_rms_cm'], places=4)
        self.assertAlmostEqual(max(errors), profile['max_reprojection_error_cm'], places=4)

    def test_real_pipeline_and_stream_share_source(self):
        vision = self.vision
        source_count, close_count = [], []
        # Контакт красной метки вблизи центра измеренной сетки. Сырой кадр перевёрнут как на роботе.
        bgr = np.zeros((960, 1280, 3), np.uint8)
        # Метка (-5, 46) см в файле калибровки имеет исправленные координаты (518, 198).
        _, K, dist, _ = cfd.load_calibration(vision.cfg, 1280, 960)
        ray = np.linalg.solve(K, [518., 198., 1.])
        pixel, _ = cv2.projectPoints(ray.reshape(1, 3), np.zeros(3), np.zeros(3), K, dist)
        u, v = map(int, np.rint(pixel.ravel()))
        cv2.rectangle(bgr, (u-24, v-14), (u+24, v), (0, 0, 255), -1)
        raw = cv2.rotate(bgr, cv2.ROTATE_180)
        class Camera(cfd.CameraSource):
            def __init__(self, cfg):
                source_count.append(1)
                self.rotate, self.flip_h, self.flip_v = cfg['camera']['rotate_180'], False, False

            def read_raw(self):
                time.sleep(0.03)
                return raw

            def close(self):
                close_count.append(1)

        auto, _, mission = main.build_auto(vision, str(DATA))
        robot = main.Robot(vision, auto, mission=mission)
        with patch.object(cfd, 'CameraSource', Camera):
            vision.start()
            vision.start()
            auto.start()
            server = main.start_stream(robot, port=0)
            try:
                deadline = time.monotonic() + 10
                while auto.perception().target is None and time.monotonic() < deadline:
                    time.sleep(0.03)
                target = auto.perception().target
                self.assertIsNotNone(target, vision.status())
                self.assertEqual(target.color, 'красный')
                self.assertAlmostEqual(target.x, -0.05, delta=0.02)
                self.assertAlmostEqual(target.z, 0.46, delta=0.02)
                with urlopen(f'http://127.0.0.1:{server.server_port}/frame.jpg', timeout=2) as res:
                    snapshot = cv2.imdecode(np.frombuffer(res.read(), np.uint8), cv2.IMREAD_COLOR)
                self.assertEqual(snapshot.shape, raw.shape)
                self.assertGreater(snapshot[959-v+7, 1279-u, 2], 180)
                with urlopen(f'http://127.0.0.1:{server.server_port}/vision.json', timeout=2) as res:
                    self.assertEqual(json.load(res)['targets'][0]['color'], 'красный')
                self.assertIn('near', vision.images())
                self.assertEqual(source_count, [1])
            finally:
                server.shutdown()
                server.server_close()
                auto.stop()
                vision.stop()
        self.assertEqual(close_count, [1])
        lost = vision.process()
        self.assertFalse(lost.near_ok)
        self.assertEqual(lost.near, [])
        self.assertIsNone(vision.raw_frame())

    def test_outside_floor_and_old_frames(self):
        vision = self.vision
        bgr = np.zeros((960, 1280, 3), np.uint8)
        cv2.rectangle(bgr, (600, 700), (680, 720), (0, 0, 255), -1)
        now = time.monotonic()
        vision.cam.last = (now, bgr, bgr)
        result = vision.process()
        self.assertTrue(result.near_ok)
        self.assertEqual(result.near, [])
        self.assertIsNone(vision.process())
        vision.cam.last = (now-2, bgr, bgr)
        self.assertFalse(vision.process().near_ok)


if __name__ == '__main__':
    unittest.main()
