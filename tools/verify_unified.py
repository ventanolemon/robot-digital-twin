"""Start a disposable hub and test both profiles, camera layers and HTTP commands."""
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
sys.path.insert(0,str(ROOT))
from run_unified import Hub, Session, ThreadingHTTPServer


def verify(url):
    def get(path, base=url, body=None):
        data = None if body is None else json.dumps(body).encode()
        with urlopen(Request(base+path,data=data,headers={'X-4WD':'local','Content-Type':'application/json'}),timeout=90) as r:
            return json.load(r)

    assert 'Лаборатория и полигон' in urlopen(url+'/').read().decode()
    for profile in ('robot', 'lab', 'robot'):
        port = get('/'+profile,body={})['port']
        base=f'http://127.0.0.1:{port}'
        assert get('/health',base)['ok']
        assert len(urlopen(base+'/').read())>10000
        assert len(urlopen(base+'/vendor/three.module.js').read())>1000000
        state=get('/snapshot')
        assert state['profile']==profile and not state['command_error']
        model=get('/model')
        names={g['name'] for b in model['bodies'] for g in b['geoms']}
        assert sum(n.startswith('axle_bolt_') for n in names)==8
        assert {'camera_shoe','servo_pivot_elbow','servo_pivot_shoulder'} <= names
        frames=get('/diagnostics')
        assert sorted(frames['pitch'])==([-70,-28] if profile=='lab' else [-45,0])
        assert len(frames['frames'])==6
        for key,image in frames['frames'].items():
            data=cv2.imdecode(np.frombuffer(base64.b64decode(image),dtype=np.uint8),1)
            assert data.shape==(360,480,3)
            if key.endswith('raw'):
                assert np.std(data)>5
        print(profile, frames['pitch'], state['mode'], len(names), 'OK',flush=True)
        if profile=='robot':
            for command in ('stack13','stack13_sonar','classic'):
                sid = get('/snapshot')['scene']
                get('/cmd',base,{'cmd':command})
                for _ in range(150):
                    time.sleep(.1)
                    snap=get('/snapshot')
                    if snap['scene']!=sid:break
                assert snap['scene']!=sid and not snap['command_error'], snap['command_error']
                p=snap['stack13']
                assert p is None if command=='classic' else p['test']==(command=='stack13_sonar')
                print(command,'OK',flush=True)
        else:
            assert state['collection']['flex']
            get('/cmd', base, {'cmd': 'course', 'preset': 'front'})
            for _ in range(150):
                time.sleep(.1)
                snap = get('/snapshot')
                if snap['course']:
                    break
            assert abs(snap['course']['mm'][0] - 233) <= 1 and not snap['command_error'], snap
            blocked = get('/diagnostics')['frames']
            assert len(blocked) == 6
            get('/cmd', base, {'cmd': 'block', 'clear': True, 'scene': snap['scene']})
            for _ in range(150):
                time.sleep(.1)
                current = get('/snapshot')['course']
                if current['mm'][0] == current['none']:
                    break
            assert current['mm'][0] == current['none']
            clear = get('/diagnostics')['frames']
            assert blocked['far-raw'] != clear['far-raw'], 'Куб не виден в диагностике дальней камеры'
            print('course', snap['course']['mm'], 'OK', flush=True)


if __name__ == '__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--url',help='Use a dedicated running test session, resetting its live scene')
    args=parser.parse_args()
    if args.url:
        verify(args.url)
    else:
        with ThreadingHTTPServer(('127.0.0.1',0),Hub) as server:
            server.session=Session()
            threading.Thread(target=server.serve_forever,daemon=True).start()
            try:
                verify(f'http://127.0.0.1:{server.server_port}')
            finally:
                server.shutdown()
                server.session.stop()
