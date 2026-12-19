"""Only virtual wiring and clock for 13_3_сонары_вкл. No hardware writes."""
from contextvars import ContextVar
from functools import wraps
from pathlib import Path
import math
import sys
import time
from types import FunctionType, MethodType

import cv2
import numpy as np

CALIB = Path(__file__).resolve().parents[1] / 'model' / '13_3_сонары_вкл'
_clock = ContextVar('pi13_clock', default=None)


class _Time:
    def monotonic(self):
        bridge = _clock.get()
        return time.monotonic() if bridge is None else 100.0 + bridge.t

    def __getattr__(self, attr):
        return getattr(time, attr)


clock = _Time()


def install_clock():
    # Keep wall time outside a test tick, including parallel strict instances.
    for name, module in list(sys.modules.items()):
        if name.endswith('_ver_13') and getattr(module, 'time', None) is time:
            module.time = clock


def timed(fn):
    @wraps(fn)
    def call(self, *args, **kwargs):
        if not self.test:
            return fn(self, *args, **kwargs)
        token = _clock.set(self.br)
        try:
            return fn(self, *args, **kwargs)
        finally:
            _clock.reset(token)
    return call


def configure_camera(v, br):
    # Ideal pinhole, fixed extrinsics in the initial chassis frame.
    w, h = v.size = (640, 480)
    v.maps = None
    d = br.d
    cam = br.m.camera('cam_near').id
    focal = .5*h / math.tan(math.radians(br.m.cam_fovy[cam])/2)
    origin = d.cam_xpos[cam]
    points = np.float32([[0,0],[w-1,0],[w-1,h-1],[0,h-1]])
    floor = []
    for u, y in points:
        ray = d.cam_xmat[cam].reshape(3,3) @ [(u-w/2)/focal,(h/2-y)/focal,-1]
        p = origin - origin[2] * ray/ray[2]
        floor.append([-100*p[1],100*p[0]])
    v.H = cv2.getPerspectiveTransform(points, np.float32(floor))
    v.hull = cv2.convexHull(points)
    v.floor_hull = cv2.perspectiveTransform(v.hull,v.H)


def approach(grasp, pre_m):
    # Same 13_3 plan(), with one private global. Strict instances retain PRE_M.
    original = grasp.plan.__func__
    scope = dict(original.__globals__, PRE_M=pre_m)
    fn = FunctionType(original.__code__, scope, original.__name__, original.__defaults__, original.__closure__)
    grasp.plan = MethodType(fn, grasp)
