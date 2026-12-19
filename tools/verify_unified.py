"""Exercise one simulator over HTTP, including scene changes, cameras and shutdown."""
import argparse
import base64
import json
from pathlib import Path
import sys
import threading
import time
from urllib.request import Request, urlopen

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from run_viewer import Handler, Sim, ThreadingHTTPServer


def request(url, body=None):
    data = None if body is None else json.dumps(body).encode()
    req = Request(url, data=data, headers={'Content-Type': 'application/json'})
    with urlopen(req, timeout=20) as response:
        if response.headers.get_content_type() == 'application/json':
            return json.load(response)
        return response.read()


def verify(url):
    def wait_for(condition):
        deadline = time.monotonic() + 25
        while True:
            state = request(url + '/snapshot')
            assert not state['command_error'], state['command_error']
            if state['camera_frame'] and condition(state):
                return state
            if time.monotonic() > deadline:
                raise TimeoutError({k: state[k] for k in ('scene', 'stand', 'mode', 'camera_frame')})
            time.sleep(.05)

    def command(state, cmd, **options):
        reply = request(url + '/cmd', dict(cmd=cmd, scene=state['scene'], **options))
        assert reply['ok'], cmd

    def switch(state, cmd, **options):
        command(state, cmd, **options)
        updated = wait_for(lambda s: s['scene'] > state['scene'])
        assert updated['stand'] == options.get('stand')
        return updated

    def cameras(state, mode=None):
        diag = request(url + '/diagnostics')
        assert diag['scene'] == state['scene'] and diag['frame'] >= state['camera_frame']
        assert sorted(diag['pitch']) == ([-70, -28] if mode in ('lab', 'course') else [-45, 0])
        keys = {f'{c}-{k}' for c in ('near', 'far') for k in ('raw', 'mask', 'overlay')}
        assert set(diag['frames']) == keys
        for key, encoded in diag['frames'].items():
            jpeg = base64.b64decode(encoded, validate=True)
            img = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
            assert img is not None and img.shape == (360, 480, 3), key
            if key.endswith('-raw'):
                assert img.std() > 5, key
            # A frozen course guarantees an exact comparison with individual layers.
            if state['course'] and state['collection']['frozen']:
                assert request(url + '/' + key + '.jpg') == jpeg, key
        print(state['scene'], state['stand'] or mode, diag['pitch'], '6 JPEG OK', flush=True)
        return diag['frames']

    def names(state):
        model = request(url + '/model')
        assert model['scene'] == state['scene']
        return {g['name'] for body in model['bodies'] for g in body['geoms']}

    assert request(url + '/health')['ok']
    assert request(url + '/session')['app'] == 'robot-twin'
    assert len(request(url + '/vendor/three.module.js')) > 1_000_000
    state = wait_for(lambda s: True)
    if state['stand'] != 'empty' or state['scene'] != 1 or state['tyres'] != 'tread':
        state = switch(state, 'stand', stand='empty', tyres='tread')
    cameras(state)
    assert not state['obstacles']
    state = switch(state, 'obstacle', action='add', kind='wall_y', x=.65, y=0., stand='empty')
    wall, = state['obstacles']
    assert wall['kind'] == 'wall_y' and wall['name'] in names(state)
    assert state['drive']['mm'][0] < 650
    state = switch(state, 'obstacle', action='move', index=wall['index'], x=.85, y=.62, stand='empty')
    assert state['obstacles'][0]['index'] == wall['index']
    state = switch(state, 'obstacle', action='add', kind='cube', x=.55, y=0., stand='empty')
    assert len(state['obstacles']) == 2 and not state['objects']
    state = switch(state, 'obstacle', action='clear', stand='empty')
    assert not state['obstacles']
    parts = names(state)
    assert sum(n.startswith('axle_bolt_') for n in parts) == 8
    assert {'camera_shoe', 'servo_pivot_elbow', 'servo_pivot_shoulder', 'wheel_lf_tread'} <= parts
    assert 'perimeter_0' in parts and not {'partition_0', 'stairs_0', 'target_0_geom'} & parts
    x = state['tel']['x']
    command(state, 'drive', vl=45, vr=45)
    wait_for(lambda s: s['tel']['x'] > x + .02)
    command(state, 'stop')
    wait_for(lambda s: s['manual']['vl'] == s['manual']['vr'] == 0)

    state = switch(state, 'stand', stand='blocks', surface='slick')
    assert 'partition_0' in names(state) and state['drive']['blocks']
    assert state['cargo'] == []
    assert len(state['obstacles']) == 16
    diag = request(url + '/diagnostics')
    assert diag['color'] == 'multi'
    u, v = diag['grip_px']
    def frame(key):
        return cv2.imdecode(np.frombuffer(base64.b64decode(diag['frames'][key]), np.uint8),
                            cv2.IMREAD_COLOR)
    assert frame('near-mask')[v, u, 0] > 127
    assert frame('near-overlay')[v, u, 1] > 170
    assert frame('far-mask')[:, :, 0].max() > 127
    assert state['navigation']['grid'] and state['tel']['imu']['gyro_dps']
    assert state['surface'] == request(url + '/session')['surface'] == 'slick'
    assert state['drive']['braking']['confidence'] == 0.
    command(state, 'gather')
    started = wait_for(lambda s: s['navigation']['mission'] and s['navigation']['memory'])
    assert started['navigation']['active'] and not started['navigation']['collected']
    first = started['navigation']['memory'][0]
    assert first['hits'] >= 2 and first['kind'] == 'flex' and abs(first['x'] - .34) < .035
    command(started, 'stop')
    paused = wait_for(lambda s: not s['navigation']['active'])
    assert not paused['navigation']['mission'] and paused['navigation']['memory'][0]['id'] == first['id']
    assert not (paused['manual']['vl'] or paused['manual']['vr'])
    state = switch(paused, 'stand', stand='blocks', surface='slick')
    command(state, 'explore')
    found = wait_for(lambda s: s['navigation']['target'] is not None and not s['navigation']['active'])
    assert abs(found['navigation']['target'][0] - .34) < .035
    assert found['navigation']['coverage'] > 0
    assert not (found['manual']['vl'] or found['manual']['vr'])
    cameras(state)
    state = switch(state, 'object', action='clear', stand='blocks')
    assert not state['objects'] and sum(bool(b) for b in state['drive']['blocks']) == 10
    command(state, 'drive', vl=100, vr=100)
    stopped = wait_for(lambda s: s['drive']['braking']['phase'] == 'hold')
    guard = stopped['drive']
    assert guard['locked'] and guard['contact'] is None and guard['mm'][0] >= 150
    assert guard['braking']['last_mm'] < guard['braking']['trigger']['path_mm']
    assert guard['allowed'] == dict(forward=False, reverse=True, left=True, right=True)
    command(stopped, 'drive', vl=-40, vr=-40)
    wait_for(lambda s: s['tel']['x'] < stopped['tel']['x'] - .05)
    state = switch(state, 'stand', stand='terrain', lane='stairs', surface='dry')
    assert state['lane'] == 'stairs'
    assert {'hill_0', 'stairs_0', 'rough_0', 'curbs_0', 'slope_0'} <= names(state)
    cameras(state)
    state = wait_for(lambda s: s['t'] >= .6)
    active = state['tel']['tyres']
    assert state['tyres'] == 'tread' and len(active) == 4
    assert all(len(w['radial_mm']) == 40 and w['compression_mm'] > 0 and w['load_n'] > 0
               for w in active.values())
    state = switch(state, 'stand', stand='terrain', lane='stairs', tyres='rigid')
    assert state['tyres'] == 'rigid' and state['lane'] == 'stairs'
    assert all(not w['radial_mm'] and w['compression_mm'] == 0 for w in state['tel']['tyres'].values())
    cameras(state)
    state = switch(state, 'stand', stand='empty', tyres='tread')

    for cmd in ('classic', 'stack13', 'stack13_sonar'):
        state = switch(state, cmd)
        if cmd == 'classic':
            assert state['stack13'] is None and state['collection'] is None
        else:
            assert state['stack13']['test'] == (cmd == 'stack13_sonar')
        cameras(state, cmd)
    state = switch(state, 'lab')
    assert state['collection'] and not state['course']
    cameras(state, 'lab')
    state = switch(state, 'course', preset='front')
    assert state['collection']['flex'] and state['collection']['frozen']
    assert abs(state['course']['mm'][0] - 233) <= 1
    blocked = cameras(state, 'course')
    command(state, 'block', clear=True)
    clear = wait_for(lambda s: s['course']['mm'][0] == s['course']['none']
                     and s['camera_frame'] > state['camera_frame'])
    cleared = cameras(clear, 'course')
    assert cleared['far-raw'] != blocked['far-raw'], 'Куб не виден в дальней камере'
    cameras(switch(clear, 'stand', stand='empty'))
    page = request(url + '/').decode()
    assert 'id="gather"' in page and 'id="nav-memory"' in page
    assert 'id="gather-start"' in page and 'id="nav-cargo"' in page
    assert 'id="obstacle-editor"' in page and 'id="obstacle-wall_y"' in page
    assert '<select id="stand"' in page and '<iframe' not in page


def local_check():
    class TestHandler(Handler):
        index = (ROOT / 'viewer/index.html').read_bytes()
        three = (ROOT / 'viewer/vendor/three.module.js').read_bytes()
        sim = Sim(stand='empty')

    with ThreadingHTTPServer(('127.0.0.1', 0), TestHandler) as server:
        sim = TestHandler.sim
        sim.server = server
        worker = threading.Thread(target=sim.loop, daemon=True)
        http = threading.Thread(target=server.serve_forever, daemon=True)
        url = f'http://127.0.0.1:{server.server_port}'
        worker.start()
        http.start()
        try:
            verify(url)
            reply = request(url + '/cmd', {'cmd': 'shutdown'})
            assert reply['ok']
            worker.join(10)
            http.join(10)
            assert not sim.running and not worker.is_alive() and not http.is_alive()
            print('shutdown OK', flush=True)
        finally:
            sim.running = False
            if http.is_alive():
                server.shutdown()
            worker.join(10)


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--url', help='Run on a dedicated test simulator, resetting its scene and leaving it online')
    args = parser.parse_args()
    if args.url:
        verify(args.url.rstrip('/'))
    else:
        local_check()
