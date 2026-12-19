"""HSV contours and Pi Camera handling adapted from the user's color_floor_robot_v2."""
import json
import threading
import time

import cv2
import numpy as np


def detect(frame, ranges, min_area):
    hsv = cv2.cvtColor(cv2.GaussianBlur(frame, (5, 5), 0), cv2.COLOR_BGR2HSV)
    mask = np.zeros(frame.shape[:2], np.uint8)
    for low, high in ranges:
        mask |= cv2.inRange(hsv, np.array(low, np.uint8), np.array(high, np.uint8))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    candidates = []
    ih, iw = frame.shape[:2]
    for contour in contours:
        area = cv2.contourArea(contour)
        if area < min_area:
            continue
        x, y, w, h = cv2.boundingRect(contour)
        if x <= 0 or y <= 0 or x+w >= iw-1 or y+h >= ih-1:
            continue
        m = cv2.moments(contour)
        if m['m00'] <= 0:
            continue
        candidates.append(dict(u=m['m10']/m['m00']/iw, v=(y+h/2)/ih,
                               bbox=(x, y, w, h), area=area))
    return max(candidates, key=lambda p: p['area']) if candidates else None


class Camera:
    def __init__(self, cfg):
        self.cfg, self.cam, self.kind = cfg, None, cfg['backend']
        try:
            if self.kind == 'picamera2':
                from picamera2 import Picamera2
                self.cam = Picamera2()
                # RGB888 on Picamera2 exposes BGR byte order, as in the archive.
                options = dict(main={'size': (cfg['width'], cfg['height']), 'format': 'RGB888'},
                               controls={'FrameRate': cfg['fps']}, queue=False)
                if cfg['full_fov_sensor_mode']:
                    options['sensor'] = {'output_size': (1640, 1232), 'bit_depth': 10}
                self.cam.configure(self.cam.create_video_configuration(**options))
                self.cam.start()
            elif self.kind == 'opencv':
                self.cam = cv2.VideoCapture(cfg['opencv_index'])
                if not self.cam.isOpened():
                    raise RuntimeError('Не удалось открыть локальную камеру OpenCV')
                self.cam.set(cv2.CAP_PROP_FRAME_WIDTH, cfg['width'])
                self.cam.set(cv2.CAP_PROP_FRAME_HEIGHT, cfg['height'])
                self.cam.set(cv2.CAP_PROP_FPS, cfg['fps'])
                self.cam.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            else:
                raise ValueError('Камера должна быть picamera2 или opencv')
            time.sleep(cfg['warmup_s'])
        except BaseException:
            self.close()
            raise

    def read(self):
        if self.kind == 'picamera2':
            frame = self.cam.capture_array('main')
        else:
            ok, frame = self.cam.read()
            if not ok:
                return None
        if self.cfg['rotate_180']:
            frame = cv2.rotate(frame, cv2.ROTATE_180)
        if self.cfg['flip_horizontal']:
            frame = cv2.flip(frame, 1)
        if self.cfg['flip_vertical']:
            frame = cv2.flip(frame, 0)
        return np.ascontiguousarray(frame)

    def close(self):
        if self.cam is not None:
            try:
                if self.kind == 'picamera2':
                    self.cam.stop()
                    self.cam.close()
                else:
                    self.cam.release()
            finally:
                self.cam = None


class VisionWorker:
    def __init__(self, cfg, colors_path, color):
        with open(colors_path, encoding='utf-8') as f:
            colors = json.load(f)['color_ranges']
        self.color = color.upper()
        if self.color not in colors:
            raise ValueError(f'Цвет {self.color} не задан; доступны {", ".join(colors)}')
        self.ranges, self.cfg = colors[self.color], cfg
        self.latest = self.error = None
        self.lock, self.stop = threading.Lock(), threading.Event()
        self.camera = Camera(cfg['camera'])
        self.thread = threading.Thread(target=self._run, name='Test_Manip-vision', daemon=True)
        self.thread.start()

    def _run(self):
        seq = 0
        try:
            while not self.stop.is_set():
                frame = self.camera.read()
                captured = time.monotonic()
                if frame is None:
                    self.stop.wait(0.02)
                    continue
                target = detect(frame, self.ranges, self.cfg['min_area_px'])
                seq += 1
                with self.lock:
                    self.latest = (seq, captured, frame, target)
        except Exception as exc:
            self.error = exc

    def get(self):
        if self.error is not None:
            raise RuntimeError(f'Камера: {self.error}')
        with self.lock:
            return self.latest

    def close(self):
        self.stop.set()
        try:
            self.camera.close()
        finally:
            self.thread.join(timeout=1)


def show(frame, target, label, center_x):
    out = frame.copy()
    center = int(center_x*out.shape[1])
    cv2.line(out, (center, 0), (center, out.shape[0]-1), (255, 255, 0), 1)
    if target:
        x, y, w, h = target['bbox']
        cv2.rectangle(out, (x, y), (x+w, y+h), (0, 255, 0), 2)
    cv2.putText(out, label, (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255), 2)
    cv2.imshow('Test_Manip - test 3', out)
    return cv2.waitKey(1) & 255 in (27, ord('q'), ord('Q'))
