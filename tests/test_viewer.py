# -*- coding: utf-8 -*-
"""Проверки интерактивного симулятора (run_viewer.py): поток симуляции, команды и HTTP-обмен."""
import json
import os
import shutil
import subprocess
import sys
import threading
import unittest
import urllib.error
import urllib.request
from http.server import ThreadingHTTPServer

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

try:
    import mujoco
    HAS_MUJOCO = True
except ImportError:
    HAS_MUJOCO = False


@unittest.skipUnless(HAS_MUJOCO, 'нужен пакет mujoco')
class TestViewerSim(unittest.TestCase):
    """Симулятор без браузера: ручная езда, запуск сценария, возврат в ручной режим."""

    def setUp(self):
        import run_viewer
        self.run_viewer = run_viewer
        self.sim = run_viewer.Sim('v6')

    @unittest.skipUnless(shutil.which('node'), 'для проверки цикла отрисовки нужен Node.js')
    def test_viewer_frames(self):
        data = dict(model=self.sim.describe(), snapshot=self.sim.snapshot)
        p = subprocess.run(['node', os.path.join(ROOT, 'tests', 'viewer_frames.mjs')],
                           input=json.dumps(data).encode(), capture_output=True, timeout=30)
        self.assertEqual(p.returncode, 0, p.stderr[-1200:].decode('utf-8', 'replace'))

    def test_manual_drive_moves_robot(self):
        sim = self.sim
        sim.cmds.put({'cmd': 'drive', 'vl': 60, 'vr': 60})
        sim._drain()
        for _ in range(600):                                 # 1,2 с модельного времени
            sim.step()
        self.assertGreater(float(sim.br.d.qpos[0]), 0.2)
        self.assertEqual(sim.mode, 'manual')

    def test_scenario_and_manual_switch(self):
        sim = self.sim
        sim.cmds.put({'cmd': 'scenario', 'variant': 'v6', 'stop': 0.10, 'length': 0.05, 'axis': 'x'})
        sim._drain()
        self.assertEqual(sim.mode, 'scenario')
        self.assertEqual(sim.params['kind'], 'reference')
        self.assertEqual(sim.br.m.geom('target_0_geom').type[0], mujoco.mjtGeom.mjGEOM_CYLINDER)
        self.assertEqual(sim.scene_id, 2)
        for _ in range(400):
            sim.step()
        self.assertIn(sim.sc.step, ('drive', 'pre'))
        sim._publish()
        snap = sim.snapshot
        desc = sim.describe()
        self.assertEqual(len(snap["bodies"]), len(desc["bodies"]))
        self.assertIn('target_0', [b['name'] for b in desc['bodies']])
        self.assertIsNotNone(snap['tel']['inside'])
        sim.cmds.put({'cmd': 'drive', 'vl': 60, 'vr': 60})          # в сценарии езда игнорируется
        sim.cmds.put({'cmd': 'manual'})
        sim._drain()
        self.assertEqual(sim.mode, 'manual')
        self.assertEqual(sim.manual['th'][0], 115.0)               # основание останавливается
        self.assertEqual(sim.manual['vl'], 0.0)

    def test_pop_tube_orientation_and_color(self):
        sim = self.sim
        self.assertEqual(sim.params['kind'], 'pop_tube')
        sim._apply({'cmd': 'scenario', 'kind': 'pop_tube', 'axis': 'y', 'color': 'red'})
        self.assertAlmostEqual(sim.sc.length, .057)
        self.assertAlmostEqual(sim.sc.s_stop, .40)
        self.assertEqual(sim.snapshot['tel']['obj_tilt'], 0)
        ring = sim.br.m.geom('target_0_geom')
        self.assertEqual(ring.type[0], mujoco.mjtGeom.mjGEOM_MESH)
        self.assertGreater(ring.rgba[0], ring.rgba[1])
        center = sim.br.d.body('target_0').xpos
        rib = sim.br.d.geom('target_0_rib_0').xpos
        self.assertAlmostEqual(rib[0] - center[0], .057 / 2, delta=.0005)

    def test_bump_drive_and_meshes(self):
        sim = self.sim
        sim._apply({'cmd': 'bump'})
        desc = sim.describe()
        self.assertGreaterEqual(len(desc['meshes']), 43)
        self.assertIn('bump', [b['name'] for b in desc['bodies']])
        geoms = [g for b in desc['bodies'] for g in b['geoms'] if g['type'] == 7]
        self.assertGreaterEqual(len(geoms), 131)
        for tag in ('lf', 'lr', 'rf', 'rr'):
            name = 'wheel_' + tag
            wheel = next(b for b in desc['bodies'] if b['name'] == name)
            expected = {name + '_' + part for part in ('tyre', 'tread', 'rim', 'hub', 'hardware')}
            self.assertEqual({g['name'] for g in wheel['geoms']}, expected)
        self.assertEqual({g['spring'] for g in geoms if g['spring']}, {'lf', 'lr', 'rf', 'rr'})
        for mesh in desc['meshes']:
            self.assertGreaterEqual(min(mesh['faces']), 0)
            self.assertLess(max(mesh['faces']), len(mesh['vertices']) // 3)
        sim._apply({'cmd': 'drive', 'vl': 60, 'vr': 60})
        m, d = sim.br.m, sim.br.d
        bump = m.geom('bump').id
        touched = []
        for i in range(500):
            sim.step()
            for pair in d.contact.geom:
                if bump in pair:
                    wheel = m.geom(int(sum(pair) - bump)).name
                    if wheel not in touched:
                        touched.append(wheel)
        self.assertEqual(touched, ['wheel_lf_geom', 'wheel_lr_geom'])
        self.assertGreater(d.qpos[0], 0.4)
        self.assertFalse(any(d.warning.number))
        sim._publish()
        self.assertEqual(len(sim.snapshot['tel']['suspension']), 4)
        sim._apply({'cmd': 'reset'})
        self.assertFalse(sim.snapshot['tel']['bump'])

    def test_http_endpoints(self):
        rv = self.run_viewer
        with open(os.path.join(rv.VIEWER, 'index.html'), 'rb') as fh:
            rv.Handler.index = fh.read()
        with open(os.path.join(rv.VIEWER, 'vendor', 'three.module.js'), 'rb') as fh:
            rv.Handler.three = fh.read()
        rv.Handler.sim = self.sim
        server = ThreadingHTTPServer(('127.0.0.1', 0), rv.Handler)
        threading.Thread(target=server.serve_forever, daemon=True).start()
        try:
            base = 'http://127.0.0.1:%d' % server.server_address[1]
            self.assertEqual(urllib.request.urlopen(base + '/health', timeout=5).status, 200)
            page = urllib.request.urlopen(base + '/', timeout=5).read()
            self.assertIn('Цифровой двойник робота'.encode('utf-8'), page)
            self.assertGreater(len(urllib.request.urlopen(base + '/vendor/three.module.js', timeout=5).read()), 1000000)
            model = json.loads(urllib.request.urlopen(base + '/model', timeout=5).read().decode('utf-8'))
            self.assertIn('chassis', [b['name'] for b in model['bodies']])
            snap = json.loads(urllib.request.urlopen(base + '/snapshot', timeout=5).read().decode('utf-8'))
            self.assertEqual(len(snap["bodies"]), len(model["bodies"]))
            req = urllib.request.Request(base + '/cmd', data=b'{"cmd": "speed", "value": 0.5}',
                                         headers={'Content-Type': 'application/json'})
            self.assertEqual(urllib.request.urlopen(req, timeout=5).status, 200)
            sim = self.sim
            for _ in range(200):
                sim._drain()
                sim.step()
            self.assertEqual(sim.speed, 0.5)
            with self.assertRaises(urllib.error.HTTPError) as ctx:
                urllib.request.urlopen(base + '/nope', timeout=5)
            self.assertEqual(ctx.exception.code, 404)
        finally:
            server.shutdown()
            server.server_close()


if __name__ == '__main__':
    unittest.main()
