"""Export a small, offline, camera-only snapshot. Run from the simulator venv."""
import argparse
import ast
from pathlib import Path
import re
import subprocess
import sys
import tempfile
from zipfile import ZipFile, ZIP_DEFLATED

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
SRC = Path('sources/robot_ver_13_3')
PI = SRC / 'robot/main'
PROFILE = Path('model/sim13')
TOP = 'vision-4wd'

# Include only reviewed detector sources and their calibration files. Do not
# glob user directories, example photos or repository/build contents.
FILES = {
    Path('twin'): 'object_vision.py cube_vision.py ring_navigation.py spatial.py sonar13_vision.py',
    Path('lab_near'): 'near_pick.py pick_control.py',
    PROFILE: ('cameras.json near_pick.json frames.json camera_intrinsics_sim.json '
              'floor_calibration_sim.json detector_config_sim.yaml far/frames.json '
              'far/camera_intrinsics_far_sim.json far/floor_calibration_far_sim.json '
              'far/detector_config_far_sim.yaml'),
    SRC / 'color_floor_robot_v2': (
        'color_floor_detector.py calibrate_camera.py color_tuner_laptop.py color_settings.json '
        'camera_intrinsics_laptop.json floor_calibration_laptop.json detector_config_laptop.yaml '
        'camera_intrinsics_raspberry_pi.json floor_calibration_raspberry_pi.json '
        'detector_config_raspberry_pi.yaml'),
    SRC / 'Test_Manip': 'color_vision.py',
    PI / 'vision': ('vision_api_ver_13.py vision_color_floor_ver_13.py near_camera_ver_13.py '
                    'vision_default_ver_13.py vision_object_ver_13.py object_detector_ver_13.py'),
    PI / 'common': 'frames_ver_13.py',
    PI / 'calib/vision': 'calibrate_colors_ver_13.py calibrate_floor_ver_13.py',
    PI / 'calib/data': 'detector_config.yaml detector_config_example.yaml',
}


def source(path):
    return (ROOT / path).read_text(encoding='utf-8-sig')


def only(path, *symbols):
    """Copy exact definitions, including decorators. Fail if the source moved."""
    code = source(path)
    lines = code.splitlines(keepends=True)
    names = {}
    for item in ast.parse(code).body:
        if isinstance(item, (ast.ClassDef, ast.FunctionDef)):
            names[item.name] = item
            for sub in item.body:
                if isinstance(sub, ast.FunctionDef):
                    names[item.name + '.' + sub.name] = sub
        elif isinstance(item, ast.Assign) and isinstance(item.targets[0], ast.Name):
            names[item.targets[0].id] = item
    result = []
    for symbol in symbols:
        item = names[symbol]
        first = min([item.lineno] + [d.lineno for d in getattr(item, 'decorator_list', [])])
        result.append(''.join(lines[first-1:item.end_lineno]))
    return '\n\n'.join(result)


def write(root, name, text):
    path = root / name
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text, encoding='utf8', newline='\n')


def extract_modules(root):
    # Modules that also contain serial, rendering, physics or servo control
    # code are reduced to the original relevant definitions for this export.
    common = PI / 'common/robot_common_ver_13.py'
    cube = PI / 'robot_main_ver_13/vision_cube_ver_13.py'
    write(root, cube, source(cube).replace(
        "CFG_PATH = '/home/pi/cube_detector/detector_config.yaml'",
        "from pathlib import Path\nCFG_PATH = Path(__file__).with_name('detector_config.yaml')"))
    write(root, common, '''"""13_3. Только типы данных и системы координат зрения."""
import math
import os as _os
from dataclasses import dataclass, field
from typing import List, Optional, Tuple

''' + only(common, 'CALIB_DATA', 'CAM_SIZE', 'CAM_AHEAD_M', 'FramePair', 'TubeObs',
           'Obstacles', 'Perception', 'wrap', 'wrap_axis'))
    grasp = PI / 'manipulator/grasp_ver_13.py'
    code = source(grasp)
    write(root, grasp, '''"""13_3. Только распознавание и отрисовка трубок."""
import os
import json
import math
import time
from collections import deque

import cv2
import numpy as np
from robot_common_ver_13 import CALIB_DATA, CAM_AHEAD_M, CAM_SIZE, TubeObs, wrap, wrap_axis

''' + code[code.index('TUBE_RADIUS ='):code.index('# =====', code.index('def annotate('))].rstrip() + '\n')
    write(root, 'twin/corrugation.py', 'import numpy as np\n\n' +
          only('twin/corrugation.py', 'PATH', 'rim_offset', 'grasp_offset'))
    write(root, 'twin/stack13.py', '''"""Слияние двух наблюдений 13_3 без рендера, потоков и плат."""
import math
import robot_common_ver_13 as protocol

''' + only('twin/stack13.py', '_same_tube') + '''

class Camera:
    def __init__(self, far=None):
        self.far = far
        self.fps = 0.

''' + only('twin/stack13.py', 'Camera.merge'))
    write(root, 'twin/sonar13.py', 'import math\nimport cv2\nimport numpy as np\n\n' +
          only('twin/sonar13.py', 'configure_camera'))
    # Retain the camera-layer drawing functions, without the simulation worker.
    code = source('twin/camera_views.py')
    drawing = code[:code.index('class CameraViews:')]
    write(root, 'twin/camera_views.py', drawing.rstrip() + '\n')
    write(root, 'twin/__init__.py', '')
    write(root, 'lab_near/__init__.py', '')


def examples(root):
    """Render new camera pairs in-memory. No live webcam or saved photos."""
    import cv2
    from twin.camera_views import CameraViews
    from twin.collection import build_scene
    from twin.stands import driving_scene
    from run_near_pick import Bench, FRONT, OBSERVE

    out = root / 'examples'
    out.mkdir()
    scenes = {
        'objects': ('empty', [('flex', .202, .0214), ('oval', .56, .105),
                              ('cube', .66, 0.), ('ring', .80, -.17)]),
        'blocks': ('blocks', []),
        'pair': ('empty', [('flex', .365, -.057), ('flex', .365, .057)]),
    }
    for name, (stand, targets) in scenes.items():
        objects = [dict(kind=k, x=x, y=y) for k, x, y in targets]
        br = driving_scene('v6', stand, objects=objects)
        views = CameraViews(br)
        try:
            for shot in ([name, 'pair_next'] if name == 'pair' else [name]):
                if shot != name:
                    for _ in range(round(.05/br.mj_dt)):
                        br.step()
                views.capture(br, on_floor=False)
                for camera in ('near', 'far'):
                    (out / f'{shot}_{camera}.jpg').write_bytes(views.images[camera])
        finally:
            views.close()
    # Separate optics, colour conventions and shutter rate in the ring lab.
    br = build_scene(flex=True)
    views = CameraViews(br)
    try:
        views.capture(br)
        (out / 'lab_near.jpg').write_bytes(views.images['near'])
    finally:
        views.close()
    br = build_scene(pos=(FRONT + .060, .0375))
    bench = Bench(br)
    try:
        bench.advance(OBSERVE, 30)
        for i in range(3):
            bench.advance(OBSERVE, 4)
            for camera, size in [('near', (1280, 960)), ('far', (640, 480))]:
                if camera == 'far' and i:
                    continue
                image = bench.camera._render(br.m, br.d.qpos, 'cam_' + camera, size)
                (out / f'sim13_{camera}_{i}.png').write_bytes(cv2.imencode('.png', image)[1])
    finally:
        bench.camera.close()


def build(target):
    with tempfile.TemporaryDirectory(prefix='vision-export-') as tmp:
        stage = Path(tmp) / TOP
        for folder, names in FILES.items():
            for name in names.split():
                relative = folder / name
                write(stage, relative, source(relative))
        for name in ('README.md', 'demo.py'):
            write(stage, name, source('tools/vision/' + name))
        write(stage, 'requirements.txt', 'numpy==2.2.2\nopencv-python==5.0.0.93\nPyYAML==6.0.2\n')
        extract_modules(stage)
        examples(stage)

        # Run the packaged code without inheriting any imports from the project.
        def check(folder):
            subprocess.run([sys.executable, '-I', '-B', '-X', 'utf8', 'demo.py', '--check'],
                           cwd=folder, check=True)

        check(stage)
        archive = Path(tmp) / (TOP + '.zip')
        reject = re.compile(r'(?i)(?:[a-z]:[\\/](?:Users|Documents)|/home/|\\Users\\|'
                            r'[\w.-]+@[\w.-]+\.\w+|https?://[^ ]+|(?<!==)\b(?:\d{1,3}\.){3}\d{1,3}\b|'
                            r'(?:api[_-]?key|password|token|secret)\s*[:=])')
        with ZipFile(archive, 'w', ZIP_DEFLATED, compresslevel=9) as package:
            for path in sorted(stage.rglob('*')):
                if not path.is_file():
                    continue
                relative = path.relative_to(stage)
                if path.suffix in ('.jpg', '.png'):
                    if relative.parts[0] not in ('examples', 'results'):
                        raise ValueError(relative)
                elif path.suffix in ('.py', '.json', '.yaml', '.md', '.txt'):
                    text = path.read_text(encoding='utf8')
                    if reject.search(text):
                        raise ValueError(f'Проверьте данные в {relative}')
                    if path.suffix == '.py':
                        compile(text, str(relative), 'exec')
                else:
                    raise ValueError(relative)
                package.write(path, (Path(TOP) / relative).as_posix())
        with ZipFile(archive) as package:
            if package.testzip() is not None:
                raise ValueError('ZIP CRC')
            dest = Path(tmp) / 'unpacked'
            package.extractall(dest)
            check(dest / TOP)
            print(f'{len(package.namelist())} files')
        target.write_bytes(archive.read_bytes())
        print(f'{target} ({target.stat().st_size} bytes)')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', type=Path, default=ROOT / 'vision-4wd.zip')
    build(parser.parse_args().out)
