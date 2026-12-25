# -*- coding: utf-8 -*-
r"""Интерактивный симулятор цифрового двойника в браузере.

Сервер считает MuJoCo и двойника (цепи, платы, сервоприводы) в отдельном потоке и отдаёт состояние
браузеру через Server-Sent Events. Страница viewer/index.html рисует сцену на three.js и отправляет
команды: езда, суставы манипулятора, запуск сценария сбора, сброс.

Запуск:    .venv\Scripts\python.exe run_viewer.py [--port 8765]
Страница:  http://127.0.0.1:8765/   (состояние — /state, последний снимок — /snapshot, команды — POST /cmd)
Остановка: .venv\Scripts\python.exe run_viewer.py --stop
"""
import argparse
import json
import math
import os
import queue
import sys
import threading
import time
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

ROOT = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, ROOT)

from twin.assembly import ARM_CONTACT
from twin.geometry import load_geometry          # noqa: E402
from twin.grasp import GraspScenario, target_length  # noqa: E402
from twin.mujoco_bridge import MuJoCoBridge      # noqa: E402
from twin.twin import load_model                 # noqa: E402
from twin.stands import STANDS, LANES, DRIVE_HOME, SURFACES, approach_command, driving_scene
from twin.diagnostic_views import diagnostics
from twin.tyres import MODES as TYRES
from twin import stand_objects, stand_obstacles
from twin.cargo import contained, load_snapshot
from twin.gather import Gather
from twin.cube_pickup import CubePickup

VIEWER = os.path.join(ROOT, 'viewer')
HOME = [115.0, 10.0, 20.0, 0.0]
LIMITS = {'stop': (0.05, 0.15), 'length': (0.03, 0.09)}


def contact_pairs(br):
    """Only loaded arm and obstacle contacts, excluding ordinary rolling on the floor."""
    pairs = set()
    for c in br.d.contact:
        if c.efc_address < 0 or br.d.efc_force[c.efc_address] <= 0:
            continue
        a, b = map(int, c.geom)
        for part, other in ((a,b), (b,a)):
            if br.m.geom_contype[part] & ARM_CONTACT or br.m.geom_contype[other] & 4:
                pairs.add((br.m.geom(part).name, br.m.geom(other).name))
                break
    return sorted(pairs)


class Sim:
    """Поток симуляции: команды приходят из очереди, состояние публикуется в snapshot."""

    def __init__(self, variant='v6', stack13=False, lab=False, oval=False, flex=False, sonars=False,
                 stand=None, lane='hill', tyres='tread', surface='dry', adaptive=True, estimate_grip=True, objects=None):
        if not isinstance(surface, str) or surface not in SURFACES:
            raise ValueError('Неизвестное покрытие')
        self.surface, self.adaptive, self.estimate_grip = surface, adaptive, estimate_grip
        if tyres not in TYRES:
            raise ValueError('Неизвестная модель шин')
        self.driving_tyres = tyres
        self.model = load_model()
        self.geo = load_geometry()
        self.front = self.geo['params']['front_edge_x']['v']
        self.params = {'variant': variant, 'stop': 0.10, 'kind': 'pop_tube',
                       'length': 0.05, 'axis': 'x', 'color': 'green'}
        self.cmds = queue.Queue()
        self.lock = threading.RLock()
        self.snapshot = None
        self.scene_id = 0
        self.obstacle_layouts = {name: stand_obstacles.defaults(name) for name in STANDS}
        self.layouts = {name: [] for name in STANDS}
        self.layouts['blocks'] = list(stand_objects.DEFAULT_OBJECTS)
        if stand and objects is not None:
            self.layouts[stand] = list(objects)
        self.speed = 1.0
        self.running = True
        self.server = None
        self.br = self.sc = None
        self.mode = 'manual'
        self.manual = {'vl': 0.0, 'vr': 0.0, 'th': list(HOME)}
        self.result = None
        self.stack = None
        self.collection = self.replay = self.parked = None
        self.last_pick = None
        self.monitor = None
        self.command_error = ''
        self._build(False, stack13=stack13, lab=lab or oval or flex or sonars, oval=oval,
                    flex=flex or sonars, course='front' if sonars else None, stand=stand, lane=lane)

    # ---- сцена
    def _build(self, scenario, bump=False, stack13=False, lab=False, replay=None, oval=False,
               flex=False, stiffness='medium', course=None, layout=None, stand=None, lane='hill', tyres=None, surface=None,
               edit_objects=None, edit_obstacles=None):
        p = self.params
        length = target_length(self.geo, p['kind'], p['axis'], p['length'])
        x_obj = self.front + p['stop'] + length / 2.0
        # В 13_3 контакт с полом должен попасть внутрь области исходной гомографии.
        targets = [{'pos': (.37 if stack13 else x_obj + .40, 0.), 'length': length,
                    'kind': p['kind'], 'axis': p['axis'], 'color': p['color']}]
        stack = collection = player = None
        if stand is not None:
            stand_layout = self.layouts[stand]
            obstacles = self.obstacle_layouts[stand]
            if edit_obstacles is not None:
                obstacles = edit_obstacles
                stand_layout = self.br.stand_specs
            if edit_objects is not None:
                obstacles = stand_obstacles.current(self.br)
                # Cargo stays in the rover when rebuilding the editable floor.
                stand_layout = edit_objects + [dict(kind='flex', x=0., y=0., cargo_from=i)
                                               for i in sorted(self.br.cargo)]
            br = driving_scene(p['variant'], stand, lane, self.driving_tyres if tyres is None else tyres,
                               self.surface if surface is None else surface, self.adaptive, self.estimate_grip,
                               objects=stand_layout, blocks=obstacles.blocks, partitions=obstacles.partitions)
            if edit_objects is not None or edit_obstacles is not None:
                old_arm = self.manual['th'].copy()
                stand_objects.restore_rover(br, self.br, keep_objects=edit_obstacles is not None)
                self.obstacle_layouts[stand] = obstacles
                if edit_objects is not None:
                    self.layouts[stand] = edit_objects
        elif lab or replay is not None:
            from twin.collection import Collection, Replay, build_scene
            if replay is not None:
                from twin.corrugation import EXPERIMENTS
                saved = self.last_pick if replay == 'last' else None
                br = build_scene(course=saved.course if saved else None, oval=saved.oval if saved else replay == 'oval',
                                 flex=saved.flex if saved else replay in EXPERIMENTS,
                                 stiffness=saved.stiffness if saved else EXPERIMENTS.get(replay,'medium'))
                player = Replay(replay, br, self.last_pick)
            elif self.parked and not course:
                collection = self.parked
                self.parked = None
                br = collection.br
            else:
                br = build_scene(oval=oval,flex=flex,stiffness=stiffness,course=course)
                if layout is not None:
                    br.course.load(layout)
                collection = Collection(br)
        elif stack13 or isinstance(stack13, str):
            from twin.stack13 import Stack13, build_bridge
            if isinstance(stack13, str):
                from twin.sonar13 import CALIB, PROFILES, SonarStack
                if stack13 not in PROFILES:
                    raise ValueError('Неизвестный профиль 13_3')
                spec = json.loads((CALIB / 'scene.json').read_text(encoding='utf-8'))
                spec['kind'] = 'pop_tube'
                br = build_bridge('v6', [spec], bump, sonars='13_3')
                stack = SonarStack(br, stack13)
                p.update(variant='v6', kind=spec['kind'], axis=spec['axis'], color=spec['color'])
            else:
                br = build_bridge(p['variant'], targets, bump)
                stack = Stack13(br)
        else:
            br = MuJoCoBridge(self.model, p['variant'], contacts=True, bump=bump, targets=targets)
        sc = GraspScenario(br, stop=p['stop'], length=length) if scenario else None
        if self.stack:
            self.stack.close()
        if self.replay:
            self.replay.close()
        if self.monitor:
            self.monitor.close()
        self.monitor = None
        if self.collection:
            if player:
                self.parked = self.collection
            else:
                self.collection.close()
        if self.parked and not player:
            self.parked.close()
            self.parked = None
        with self.lock:
            self.stand, self.lane = stand, lane
            editing = edit_objects is not None or edit_obstacles is not None
            self.explorer = Gather(br.area, self.explorer.localizer if editing else None) if stand else None
            self.pickup = None
            if stand:
                self.driving_tyres, self.surface = br.tyres, br.surface
            self.stack = stack
            self.demo_pending = False
            self.collection, self.replay = collection, player
            self.command_error = ''
            self.br, self.sc = br, sc
            self.bump = bump
            self.mode = 'scenario' if scenario else 'manual'
            self.manual = {'vl': 0.0, 'vr': 0.0, 'th': list(stack.robot.arm if stack else DRIVE_HOME if stand else HOME)}
            if editing:
                self.manual['th'] = old_arm
            if collection:
                self.manual['th'] = [115., *collection.pose]
                self.mode = 'auto' if collection.active else 'manual'
            if player:
                self.mode = 'replay'
            self.result = None
            # Invisible radial strips are represented by the compression
            # profile in telemetry. Do not transmit 160 redundant transforms.
            self.body_ids = [i for i in range(1, br.m.nbody) if '_sector_' not in br.m.body(i).name]
            if stand:
                self.body_ids.append(0)  # неподвижные элементы комнаты, шасси остаётся первым
            self.scene_id += 1
            self.t_wall, self.k_wall = time.perf_counter(), br.k
        self._publish()

    def _set_params(self, cmd):
        p = self.params
        if cmd.get('variant') in ('v6', 'ont'):
            p['variant'] = cmd['variant']
        if cmd.get('axis') in ('x', 'y'):
            p['axis'] = cmd['axis']
        if cmd.get('kind') in ('pop_tube', 'reference'):
            p['kind'] = cmd['kind']
        elif 'length' in cmd:  # Старые клиенты задают длину цилиндра без kind.
            p['kind'] = 'reference'
        if cmd.get('color') in ('green', 'red'):
            p['color'] = cmd['color']
        for k in ('stop', 'length'):
            if k in cmd:
                lo, hi = LIMITS[k]
                p[k] = max(lo, min(hi, float(cmd[k])))

    def _apply(self, cmd):
        name = cmd.get('cmd')
        if 'scene' in cmd and cmd['scene'] != self.scene_id:
            return
        if name in ('object', 'obstacle', 'gather') and not self.stand:
            raise ValueError('Выберите один из трёх стендов')
        if name == 'obstacle':
            if self.pickup:
                raise ValueError('Остановите захват перед редактированием препятствий')
            return self._build(False, stand=self.stand, lane=self.lane,
                               edit_obstacles=stand_obstacles.edit(self.br, cmd))
        if name == 'gather' and cmd.get('restart') is True:
            # Reset and start in one simulation tick, as in verify_memory.
            self._build(False, stand=self.stand, lane=self.lane)
            return self._apply({'cmd': 'gather'})
        if self.explorer and name in ('drive', 'stop', 'arm', 'block', 'object', 'explore', 'gather'):
            if self.pickup:
                self.pickup.cancel(self.br)
                self.pickup = None
                self.manual['th'] = DRIVE_HOME.copy()
            if self.explorer.active:
                self.explorer.stop('Ручное управление')
                self.br.course.request_drive(0., 0.)
                self.manual.update(vl=0., vr=0.)
            if name in ('explore', 'gather'):
                self.br.course.request_drive(0., 0.)
                self.manual.update(vl=0., vr=0.)
                if name == 'gather':
                    self.manual['th'] = DRIVE_HOME.copy()
                    self.explorer.start(self.br.t, gather=True)
                else:
                    self.explorer.start(self.br.t)
                return
        if name == 'object':
            self._build(False, stand=self.stand, lane=self.lane,
                        edit_objects=stand_objects.edit(self.br, cmd))
        elif name == 'stand':
            stand, lane = cmd.get('stand'), cmd.get('lane', 'hill')
            if stand not in STANDS or not isinstance(lane, str) or lane not in LANES:
                raise ValueError('Неизвестный стенд или полоса')
            tyres = cmd.get('tyres', self.driving_tyres)
            if tyres not in TYRES:
                raise ValueError('Неизвестная модель шин')
            surface = cmd.get('surface', self.surface)
            if not isinstance(surface, str) or surface not in SURFACES:
                raise ValueError('Неизвестное покрытие')
            self._build(False, stand=stand, lane=lane, tyres=tyres, surface=surface)
        elif name == 'reset' and self.stand:
            self._build(False, stand=self.stand, lane=self.lane)
        elif name == 'course':
            layout = cmd.get('layout')
            preset = 'custom' if layout is not None else cmd.get('preset', 'front')
            self._build(False, lab=True, flex=True, course=preset, layout=layout)
            if cmd.get('demo'):
                self._apply(dict(cmd='collect'))
        elif name == 'block' and ((self.collection and self.br.course) or self.stand):
            self.command_error = ''
            course = self.br.course
            if cmd.get('clear'):
                course.clear()
            elif cmd.get('ahead'):
                course.ahead()
            elif cmd.get('remove'):
                course.move(int(cmd['index']))
            else:
                course.move(int(cmd['index']), float(cmd['x']), float(cmd['y']))
            course.edited = True
            if self.explorer:
                # Edited obstacles invalidate observations, not the position.
                self.explorer = Gather(self.br.area, self.explorer.localizer)
                self.explorer.memory.frame = self.br.t
            if self.collection:
                self.collection.next_frame = self.br.t
                if self.collection.frozen:
                    self.collection.observe()
        elif name == 'lab':
            if not self.collection or self.br.course:
                self._build(False, lab=True, flex=bool(cmd.get('flex')))
        elif name == 'replay':
            self._build(False, replay=str(cmd.get('name', 'near')))
        elif name == 'playback' and self.replay:
            if 'position' in cmd:
                self.replay.seek(float(cmd['position']))
            if 'paused' in cmd:
                self.replay.paused = bool(cmd['paused'])
        elif name in ('reset','shape') and self.collection:
            oval = self.br.oval if name == 'reset' else cmd.get('shape') == 'oval'
            flex = self.br.flex if name == 'reset' else cmd.get('shape') == 'flex'
            stiffness = self.br.stiffness if name == 'reset' else cmd.get('stiffness','medium')
            self._build(False, lab=True, oval=oval, flex=flex, stiffness=stiffness,
                        course=self.br.course.scene if self.br.course else None,
                        layout=self.br.course.initial if self.br.course else None)
        elif name in ('demo13', 'stack13_sonar'):
            profile = cmd.get('profile', 'sonar') if name == 'demo13' else 'sonar'
            if not isinstance(profile, str):
                raise ValueError('Неизвестный профиль 13_3')
            self._build(False, stack13=profile)
            self.demo_pending = name == 'demo13'
        elif name in ('scenario', 'reset', 'bump', 'stack13', 'classic'):
            self._set_params(cmd)
            use13 = name == 'stack13'
            if self.stack and name in ('reset', 'bump'):
                use13 = self.stack.profile if self.stack.test else True
            self._build(name == 'scenario', name == 'bump', stack13=use13)
        elif self.replay and name not in ('shutdown', 'speed'):
            return
        elif self.collection and name in ('place', 'collect', 'stop', 'manual', 'auto'):
            c = self.collection
            self.command_error = ''
            if name == 'place':
                from twin.collection import place_on_floor
                place_on_floor(self.br, float(cmd['x']), float(cmd['y']))
                if self.br.course:
                    self.br.course.edited = True
                    self.br.course.goal = [float(cmd['x']), float(cmd['y'])]
                if c.hand:
                    c.manual_place()
                else:
                    c.restart(bool(cmd.get('auto', c.active)))
                    if self.br.course and c.frozen:
                        c.observe()
            elif name == 'collect':
                if c.hand or c.active:
                    return
                if c.inside or c.gripping():
                    raise ValueError('Кольцо в захвате или контейнере. Переставьте его для нового поиска.')
                c.restart()
            elif name in ('manual', 'auto'):
                c.switch_control(name == 'manual')
            elif c.hand:
                c.stop('Ручное управление')
                c.hand.ready(c)
                c.frozen = True
            elif c.active:
                c.stop()
                c.pick = None
                c.inside = None
            self.mode = 'auto' if c.active else 'manual'
            self.manual.update(vl=0, vr=0, th=[115., *c.pose])
        elif self.collection and name == 'hand':
            c = self.collection
            if not c.hand:
                return
            self.command_error = ''
            if 'axis' in cmd:
                c.hand.set_axis(c, cmd['axis'], float(cmd['value']))
            elif 'preset' in cmd:
                c.hand.preset(c, cmd['preset'])
            elif 'pauseAfter' in cmd:
                c.hand.pause_after = bool(cmd['pauseAfter'])
            elif 'paused' in cmd:
                c.frozen = bool(cmd['paused'])
                if c.frozen:
                    self.manual.update(vl=0, vr=0)
        elif self.collection and (name == 'arm' or (self.collection.active and name == 'drive')):
            return
        elif self.stack and name in ('start', 'stop', 'manual'):
            self.demo_pending = False
            self.stack.command(name)
            self.mode = 'manual' if self.stack.manual else 'auto'
            self.manual.update(vl=0, vr=0, th=list(self.stack.robot.arm_target))
        elif self.stack and not self.stack.manual and name in ('drive', 'arm'):
            return
        elif name == 'manual':
            if self.sc is not None:
                self.sc = None
                self.mode = 'manual'
                self.manual = {'vl': 0.0, 'vr': 0.0, 'th': [115.0] + [float(s.angle) for s in self.br.tw.servos[1:]]}
        elif name == 'drive' and self.sc is None:
            values = [float(cmd.get(key, 0)) for key in ('vl', 'vr')]
            if not all(map(math.isfinite, values)):
                self.manual.update(vl=0, vr=0)
                raise ValueError('Недопустимая команда движения')
            vl, vr = (max(-100., min(100., v)) for v in values)
            guard = self.stack.port if self.stack and self.stack.test else getattr(self.br, 'course', None)
            if guard and not guard.request_drive(vl, vr):
                self.manual.update(vl=0, vr=0)
                return
            if self.collection and (vl or vr) and self.collection.phase == 'Защитный стоп':
                self.collection.phase, self.collection.message = 'Ручное управление', ''
            self.manual.update(vl=vl, vr=vr)
            if self.collection and self.collection.frozen and (self.manual['vl'] or self.manual['vr']):
                if self.collection.hand:
                    self.collection.frozen = False
                else:
                    self.collection.stop('Ручное управление')
                    self.collection.pick = None
                    self.collection.inside = None
        elif name == 'stop' and self.stand:
            self.br.course.request_drive(0, 0)
            self.manual.update(vl=0, vr=0)
            self.manual['th'][0] = 115.
        elif name == 'arm' and self.sc is None:
            th = cmd.get('angles')
            if isinstance(th, (list, tuple)) and len(th) == 4:
                angles = list(map(float, th))
                if not all(map(math.isfinite, angles)):
                    raise ValueError('Недопустимый угол привода')
                limits = ((0, 180), (0, 177), (20, 180), (0, 180)) if not self.stack else [(0, 180)] * 4
                self.manual['th'] = [max(lo, min(hi, a)) for a, (lo, hi) in zip(angles, limits)]
        elif name == 'speed':
            self.speed = max(0.1, min(4.0, float(cmd.get('value', 1.0))))
        elif name == 'shutdown':
            self.running = False
            if self.server is not None:
                threading.Thread(target=self.server.shutdown, daemon=True).start()

    def _explore(self):
        br, nav = self.br, self.explorer
        nav.bin_full = len(br.cargo) >= 2
        if isinstance(nav, Gather) and nav.picking:
            self.manual.update(vl=0., vr=0.)
            try:
                if self.pickup is None:
                    if nav.selected.kind == 'cube':
                        self.pickup = CubePickup()
                    elif nav.selected.kind == 'flex':
                        from twin.ring_delivery import RingDelivery
                        if nav.bin_full:
                            nav.stop('Резервуар заполнен')
                            return
                        self.pickup = RingDelivery(*nav.selected.local)
                    else:
                        from twin.ring_pickup import RingPickup
                        self.pickup = RingPickup(nav.selected.kind, *nav.selected.local)
                angles, result = self.pickup.tick(br)
                if angles is not None:
                    self.manual['th'] = angles
                nav.transfer_phase = getattr(self.pickup, 'phase', None)
                if result:
                    if result == 'ok':
                        if nav.selected.kind == 'flex':
                            br.cargo.add(self.pickup.index)
                        else:
                            stand_objects.retire(br, self.pickup.index)
                    if result == 'unseated':
                        nav.stop('Проверьте укладку в резервуар')
                    else:
                        nav.finish_pickup(br.t, result == 'ok')
                    self.pickup = None
                    return
            except Exception as exc:
                if self.pickup:
                    self.pickup.cancel(br)
                self.pickup = None
                self.manual['th'] = DRIVE_HOME.copy()
                self.command_error = f'Ошибка съёма. {exc}'
                nav.stop('Сбой съёма')
                return
        if br.t + 1e-8 < nav.next_update:
            return
        if nav.active and not nav.picking and any(not contained(br, i) for i in br.cargo):
            nav.stop('Проверьте груз в резервуаре')
            br.course.request_drive(0., 0.)
            self.manual.update(vl=0., vr=0.)
            return
        if nav.active:
            self._monitor_cameras()
        views = self.monitor
        from twin.sonars import directions
        try:
            cmd = nav.tick(br.t, br.motion, br.tw.uno.sonar_mm, directions(br.tw.uno.sonar_stop),
                           views.last_t if views else None, views.images.get('far') if views else None,
                           views.images.get('near') if views else None)
        except Exception as exc:
            self.command_error = f'Ошибка навигации. {exc}'
            cmd = nav.stop('Сбой навигации')
        if br.braking:
            br.braking.payload = nav.payload_range(br.t)
        if cmd is not None:
            if not br.course.request_drive(*cmd):
                cmd = nav.stop('Сработала защита')
            self.manual.update(vl=cmd[0], vr=cmd[1])

    def step(self):
        br = self.br
        if self.explorer:
            self._explore()
        if (self.stand or (self.stack and self.stack.test)) and br.tw.uno.drive_locked:
            self.manual.update(vl=0, vr=0)
        if self.replay:
            self.replay.update(br.mj_dt)
            return
        if self.collection:
            if self.collection.frozen:
                return
            try:
                self.collection.tick(self.manual)
            except Exception as exc:
                self.command_error = str(exc)
                self.collection.stop('Ошибка датчика')
                self.manual.update(vl=0, vr=0)
            self.manual['th'] = [self.collection.rotation, *self.collection.pose]
            self.mode = 'auto' if self.collection.active else 'manual'
            if self.collection.frozen:
                if not self.collection.hand and (not br.oval or self.collection.inside):
                    self.last_pick = self.collection.recording
                return
        elif self.stack is not None:
            if self.demo_pending and br.t >= .4:
                self._apply({'cmd': 'start'})
            self.stack.step(self.manual)
        elif self.sc is not None:
            self.sc(br, br.t)
            if self.sc.finished and self.result is None:
                self.result = self.sc.result()
        else:
            pi = br.tw.pi
            pi.vl, pi.vr = self.manual['vl'], self.manual['vr']
            if self.stand:
                if br.fence:
                    pi.vl, pi.vr = br.fence.limit(self.explorer.pose, br.motion.up[0], br.motion.mu, pi.vl, pi.vr)
                pi.vl, pi.vr = approach_command(br.course, pi.vl, pi.vr)
            pi.angles = list(self.manual['th'])
        if self.stand:
            for i,(q,v) in enumerate(br.retired):
                br.d.qpos[q+2] = -1.-i*.15
                br.d.qvel[v+2] = 0.
        br.step()
        if self.stand or (self.collection and br.course):
            br.course.record_step()

    def _drain(self):
        """Применить все накопившиеся команды."""
        while True:
            try:
                self._apply(self.cmds.get_nowait())
            except queue.Empty:
                return
            except Exception as exc:                          # плохая команда не должна ронять симуляцию
                self.command_error = str(exc)
                print('команда отклонена: %s' % exc, file=sys.stderr, flush=True)

    def loop(self):
        last = 0.0
        prev = time.perf_counter()
        while self.running:
            self._drain()
            if not self.running:
                break
            if self.replay or (self.collection and self.collection.frozen):
                now = time.perf_counter()
                if self.replay:
                    self.replay.update(min(.1, now - prev) * self.speed)
                    try:
                        self.replay.refresh()
                    except Exception as exc:
                        self.command_error = f'Камеры повтора недоступны. {exc}'
                else:
                    # The first camera render belongs to this worker, even
                    # when a fresh course is waiting for its first command.
                    if self.br.course and not self.collection.frame and not self.command_error:
                        try:
                            self.collection.observe()
                        except Exception as exc:
                            self.command_error = f'Камеры полигона недоступны. {exc}'
                    self.t_wall, self.k_wall = now, self.br.k
                prev = now
                self._publish()
                time.sleep(.03)
                continue
            prev = time.perf_counter()
            self.step()
            now = time.perf_counter()
            due = self.t_wall + (self.br.k - self.k_wall) * self.br.mj_dt / self.speed
            if now - due > 0.1:                              # отстаём больше чем на 100 мс — сдвигаем шкалу, не догоняем
                self.t_wall, self.k_wall = now, self.br.k
            if now - last >= 0.033:
                # During collection the 10 Hz camera clock belongs to navigation.
                if not self.collection and not getattr(self.explorer, 'mission', False):
                    self._monitor_cameras()
                self._publish()
                last = now
            if due > now:
                time.sleep(min(0.02, due - now))
        if self.stack:
            self.stack.close()
        for experiment in (self.collection, self.parked, self.replay, self.monitor):
            if experiment:
                experiment.close()

    def _monitor_cameras(self):
        # Legacy scenarios retain their own perception and control loops.
        if self.monitor is False:
            return
        try:
            if self.monitor is None:
                from twin.camera_views import CameraViews
                red = not self.stand and (self.params['kind'] != 'pop_tube' or self.params['color'] == 'red')
                self.monitor = CameraViews(self.br,legacy_red=red)
            interval = .10 if getattr(self.explorer, 'mission', False) else .2
            if self.monitor.last_t is None or self.br.t-self.monitor.last_t >= interval - 1e-8:
                selected = getattr(self.explorer, 'selected', None)
                target = (selected.kind, *selected.local) if selected else None
                pick = getattr(self.pickup, 'pick', self.pickup)
                start = getattr(pick, 'start', None)
                # Stop projecting onto the floor when the tool begins lifting.
                if isinstance(pick, CubePickup):
                    on_floor = pick.attached is None
                else:
                    on_floor = bool(self.stand) and (start is None or self.br.t-start < 2.99)
                self.monitor.capture(self.br, on_floor=on_floor, target=target)
        except Exception as exc:
            self.command_error = f'Нет изображения камер. {exc}'
            if self.monitor:
                self.monitor.close()
            self.monitor = False

    @property
    def views(self):
        experiment = self.collection or self.replay
        return experiment.views if experiment else self.monitor

    # ---- состояние для браузера
    def _publish(self):
        br, tw, d = self.br, self.br.tw, self.br.d
        now = time.perf_counter()
        span = now - self.t_wall
        meas = (br.k - self.k_wall) * br.mj_dt / span if span > 1e-6 else 0.0
        line = tw.lines[0]
        peak = tw.peak.get('v_' + line, (0.0, 0.0))
        if self.stand:
            tilt = None
        elif self.collection or self.replay or self.params['kind'] == 'pop_tube':
            tilt = math.degrees(math.acos(min(1., abs(d.body('target_0').xmat[8]))))
        else:
            tilt = math.degrees(math.asin(min(1., abs(d.geom('target_0_geom').xmat[8]))))
        tel = {
            'suspension': br.suspension_state(), 'bump': self.bump,
            'contacts': contact_pairs(br) if not self.replay else [],
            'x': round(float(d.qpos[0]), 3), 'y': round(float(d.qpos[1]), 3), 'psi': round(math.degrees(tw.psi), 1),
            'yaw': round(math.degrees(float(d.qpos[br.qpos['base_yaw']])), 1),
            'q1': round(math.degrees(float(d.qpos[br.qpos['lower_joint']])), 1),
            'q2': round(math.degrees(float(d.qpos[br.qpos['middle_joint']])), 1),
            'opening': round(br.jaw_gap(), 4),
            'tip': [round(float(v), 3) for v in d.sensordata[br.sens['tip']:br.sens['tip'] + 3]],
            'v5': round(tw.c.v(line), 3), 'v5_min': round(peak[0], 3),
            'v_pi': round(tw.c.v('PI_5V'), 3),
            'i_bat': round(tw.battery.i_dis, 2),
            'i_servo': [round(s.current, 2) for s in tw.servos],
            'pi_off': bool(tw.pi.offline), 'brownout': bool(tw.pi_brownout), 'brownout_ever': bool(tw.pi_brownout_ever),
            'squeeze': round(abs(float(d.actuator_force[br.act['servo_gripper']])), 2),
            'obj': None if self.stand else [round(v, 3) for v in br.body_pos('target_0')],
            'obj_tilt': None if self.stand else round(tilt, 1),
            'inside': None, 'flat': None, 'max_squeeze': None,
        }
        if self.stand:
            rot = d.body('chassis').xmat.reshape(3, 3)
            tel['imu'] = dict(accel_mg=tw.mpu.accel_mg, gyro_dps=tw.mpu.gyro_dps)
            tel.update(tyres=br.tyre_state(), height_mm=round(float(d.qpos[2])*1000, 1),
                       pitch=round(math.degrees(math.asin(max(-1., min(1., rot[2, 0])))), 1),
                       roll=round(math.degrees(math.atan2(rot[2, 1], rot[2, 2])), 1),
                       velocity=round(float(d.qvel[:3] @ rot[:, 0]), 3))
        if self.stack and self.stack.test:
            # Независимая проверка физического результата. В Pi эти данные не передаются.
            floor, target = br.m.geom('floor').id, br.m.body('target_0').id
            tel['on_floor'] = any(
                floor in c.geom and target in br.m.geom_bodyid[c.geom]
                and c.efc_address >= 0 and d.efc_force[c.efc_address] > 0
                for c in d.contact
            )
            tel['height_mm'] = round(br.body_pos('target_0')[2] * 1000, 2)
        if getattr(br, 'flex', False):
            from twin.corrugation import dimensions
            shape = dimensions(br)
            tel.update(flex=shape, obj=shape['center'], obj_tilt=shape['tilt'])
        if self.sc is not None:
            res = self.sc.result()
            tel['inside'], tel['flat'], tel['max_squeeze'] = res['inside_reservoir'], res['placed_flat'], res['max_squeeze_n']
        elif self.collection:
            tel['inside'] = self.collection.inside
        elif self.replay and self.replay.paused and self.replay.position >= self.replay.duration and br.oval:
            tel['inside'] = self.replay.delivered
        snap = {
            'tyres': br.tyres, 'surface': self.surface, 'stand': self.stand, 'lane': self.lane if self.stand == 'terrain' else None,
            'drive': dict(br.course.status(), fence=br.fence.reason if br.fence else None) if self.stand else None,
            'objects': stand_objects.snapshot(br) if self.stand else [],
            'obstacles': stand_obstacles.snapshot(br) if self.stand else [],
            'cargo': load_snapshot(br) if self.stand else [],
            'navigation': self.explorer.status() if self.explorer else None,
            'course': br.course.status() if self.collection and br.course else None,
            'camera_frame': self.views.frame if self.views else 0,
            'has_recording': self.last_pick is not None,
            'collection': self.collection.status() if self.collection else None,
            'replay': self.replay.status(tel) if self.replay else None,
            'stack13': self.stack.status() if self.stack else None, 'command_error': self.command_error,
            'scene': self.scene_id, 't': round(br.t, 3), 'mode': self.mode,
            'step': self.sc.step if self.sc is not None else None,
            'finished': bool(self.sc is not None and self.sc.finished),
            'speed': round(meas, 2), 'speed_set': self.speed,
            'bodies': [[round(float(v), 4) for v in d.xpos[b]] + [round(float(v), 5) for v in d.xquat[b]] for b in self.body_ids],
            'tel': tel, 'manual': {'vl': self.manual['vl'], 'vr': self.manual['vr'], 'th': list(self.manual['th'])},
            'params': dict(self.params), 'result': self.result,
        }
        if self.replay:
            snap['speed'] = 0 if self.replay.paused else self.speed
        with self.lock:
            self.snapshot = snap

    def describe(self):
        """Описание сцены для браузера: тела и их геометрии (в системе координат MuJoCo)."""
        import mujoco
        with self.lock:
            m, sid = self.br.m, self.scene_id
            cameras = {}
            for name in ('cam_near', 'cam_far'):
                camera = m.camera(name)
                cameras[name] = dict(pos=camera.pos.tolist(), quat=camera.quat.tolist(),
                                     fovy=float(camera.fovy[0]))
            meshes = []
            for i in range(m.nmesh):
                v, f = int(m.mesh_vertadr[i]), int(m.mesh_faceadr[i])
                meshes.append({
                    'vertices': m.mesh_vert[v:v + m.mesh_vertnum[i]].astype(float).round(8).ravel().tolist(),
                    'faces': m.mesh_face[f:f + m.mesh_facenum[i]].ravel().tolist(),
                })
            bodies = []
            for b in self.body_ids:
                geoms = []
                for g in range(m.ngeom):
                    if int(m.geom_bodyid[g]) != b or float(m.geom_rgba[g][3]) <= 0.0 or m.geom(g).name == 'floor':
                        continue
                    geoms.append({
                        'name': m.geom(g).name,
                        'type': int(m.geom_type[g]),
                        'mesh': int(m.geom_dataid[g]),
                        'spring': m.body(b).name.removeprefix('damper_')
                                  if m.geom(g).name.startswith('spring_visual_') else None,
                        'size': [round(float(v), 5) for v in m.geom_size[g][:3]],
                        'pos': [round(float(v), 5) for v in m.geom_pos[g]],
                        'quat': [round(float(v), 5) for v in m.geom_quat[g]],
                        'rgba': [round(float(v), 3) for v in m.geom_rgba[g]],
                    })
                bodies.append({'name': mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, b) if b else 'room', 'geoms': geoms})
            reservoir = next(p['pos'] for p in self.geo['parts'] if p['name'] == 'reservoir')
            rays = [dict(pos=m.site(n).pos.tolist(), quat=m.site(n).quat.tolist())
                    for n in self.br.sonar_adr]
        return {'scene': sid, 'bodies': bodies, 'rays': rays, 'meshes': meshes, 'reservoir': reservoir, 'cameras': cameras,
                'floor': 3.0, 'params': dict(self.params)}


class Handler(BaseHTTPRequestHandler):
    """Статические файлы, описание сцены, поток состояния и приём команд."""

    sim = None
    index = b""
    three = b""

    def handle(self):
        try:
            super().handle()
        except ConnectionError:
            pass  # браузер закрыл поток или сменил сцену при передаче кадра

    def log_message(self, fmt, *args):
        pass

    def _send(self, code, body, ctype):
        self.send_response(code)
        self.send_header('Content-Type', ctype)
        self.send_header('Content-Length', str(len(body)))
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        path = self.path.split('?')[0]
        if path in ('/', '/index.html'):
            self._send(200, self.index, 'text/html; charset=utf-8')
        elif path == '/vendor/three.module.js':
            self._send(200, self.three, 'text/javascript; charset=utf-8')
        elif path == '/model':
            self._send(200, json.dumps(self.sim.describe()).encode('utf-8'), 'application/json; charset=utf-8')
        elif path == '/diagnostics':
            payload = diagnostics(self.sim)
            if payload is None:
                self._send(503, b'{"error":"camera frames unavailable"}', 'application/json')
            else:
                self._send(200, json.dumps(payload).encode(), 'application/json')
        elif path in ('/near.jpg', '/far.jpg', '/near-raw.jpg','/far-raw.jpg','/near-overlay.jpg', '/far-overlay.jpg',
                      '/near-mask.jpg', '/far-mask.jpg'):
            stack, views = self.sim.stack, self.sim.views
            jpeg = views.images.get(path[1:-4].removesuffix('-raw')) if views else None
            if stack and path == '/near.jpg':
                jpeg = stack.cam.jpeg
            self._send(200 if jpeg else 404, jpeg or b'', 'image/jpeg')
        elif path == '/snapshot':
            with self.sim.lock:
                snap = self.sim.snapshot
            self._send(200, json.dumps(snap, ensure_ascii=False).encode('utf-8'), 'application/json; charset=utf-8')
        elif path == '/session':
            self._send(200, json.dumps(dict(stand=self.sim.stand, port=self.server.server_port,
                                           app='robot-twin', tyres=self.sim.br.tyres, surface=self.sim.surface)).encode(), 'application/json')
        elif path == '/health':
            self._send(200, b'{"ok": true, "app": "robot-twin"}', 'application/json')
        elif path == '/state':
            self._stream()
        else:
            self._send(404, b'not found', 'text/plain')

    def do_POST(self):
        if self.path.split('?')[0] != '/cmd':
            self._send(404, b'not found', 'text/plain')
            return
        n = int(self.headers.get('Content-Length') or 0)
        try:
            cmd = json.loads(self.rfile.read(n).decode('utf-8') or '{}')
        except ValueError:
            self._send(400, b'{"ok": false}', 'application/json')
            return
        if not isinstance(cmd, dict):
            self._send(400, b'{"ok": false}', 'application/json')
            return
        self.sim.cmds.put(cmd)
        self._send(200, b'{"ok": true}', 'application/json')

    def _stream(self):
        """Поток состояния (Server-Sent Events): последний снимок, как только он обновился."""
        self.send_response(200)
        self.send_header('Content-Type', 'text/event-stream; charset=utf-8')
        self.send_header('Cache-Control', 'no-store')
        self.send_header('Connection', 'close')
        self.end_headers()
        self.close_connection = True
        last = None
        try:
            while self.sim.running:
                with self.sim.lock:
                    snap = self.sim.snapshot
                if snap is not None and snap is not last:
                    data = json.dumps(snap, ensure_ascii=False, separators=(',', ':'))
                    self.wfile.write(('data: %s\n\n' % data).encode('utf-8'))
                    self.wfile.flush()
                    last = snap
                time.sleep(0.02)
        except (BrokenPipeError, ConnectionResetError, OSError):
            pass


def main(default_port=8765, default_stand=None):
    ap = argparse.ArgumentParser(description='Интерактивный симулятор цифрового двойника')
    ap.add_argument('--port', type=int, default=default_port)
    modes = ap.add_mutually_exclusive_group()
    modes.add_argument('--stand', choices=STANDS, help='пустая комната, препятствия или рельеф')
    modes.add_argument('--profile', choices=('robot', 'lab'), help=argparse.SUPPRESS)
    ap.add_argument('--surface', choices=SURFACES, default='dry', help='сцепление на стендах вождения')
    ap.add_argument('--tyres', choices=TYRES, default='tread', help='шины на стендах вождения')
    ap.add_argument('--lane', choices=LANES, default='hill', help='начальная полоса рельефа')
    modes.add_argument('--stack13', action='store_true', help='запуск штатного комплекса 13_3')
    modes.add_argument('--stack13-sonar', action='store_true', help='13_3 с виртуальными сонарами и ADS')
    modes.add_argument('--lab', action='store_true', help='свободная постановка цели и поиск по камерам')
    modes.add_argument('--oval', action='store_true', help='красный овал с укладкой в контейнер')
    modes.add_argument('--sonars', action='store_true', help='учебная сцена с тремя HC-SR04')
    modes.add_argument('--flex', action='store_true', help='упругое кольцо из секций гофры')
    ap.add_argument('--open', action='store_true', help='открыть страницу в браузере')
    ap.add_argument('--variant', choices=('v6', 'ont'), default='v6')
    ap.add_argument('--stop', action='store_true', help='остановить запущенный сервер')
    args = ap.parse_args()
    url = 'http://127.0.0.1:%d' % args.port
    if args.stop:
        try:
            req = urllib.request.Request(url + "/cmd", data=b'{"cmd": "shutdown"}',
                                         headers={'Content-Type': 'application/json'})
            urllib.request.urlopen(req, timeout=5).read()
            print('симулятор остановлен')
        except Exception as exc:
            print('сервер не отвечает на %s: %s' % (url, exc))
        return 0
    with open(os.path.join(VIEWER, 'index.html'), 'rb') as fh:
        Handler.index = fh.read()
    with open(os.path.join(VIEWER, 'vendor', 'three.module.js'), 'rb') as fh:
        Handler.three = fh.read()
    if sys.platform == 'win32' and os.getenv('MUJOCO_GL', 'glfw').lower() == 'glfw':
        # На Windows камеры просмотра и 13.3 могут одновременно инициализировать GLFW.
        # Зарегистрировать класс окна один раз до запуска обоих потоков.
        import glfw
        if not glfw.init():
            print('Не удалось инициализировать GLFW для камер', file=sys.stderr)
    stand = args.stand
    if not any((args.lab, args.oval, args.flex, args.sonars, args.stack13, args.stack13_sonar, args.profile)):
        stand = stand or default_stand
    sim = Sim(args.variant, stack13='sonar' if args.stack13_sonar else args.stack13, lab=args.lab,
              oval=args.oval, flex=args.flex or args.profile == 'lab', sonars=args.sonars, stand=stand, lane=args.lane, tyres=args.tyres,
              surface=args.surface)
    Handler.sim = sim
    try:
        server = ThreadingHTTPServer(('127.0.0.1', args.port), Handler)
    except OSError as exc:
        if args.open:
            try:
                with urllib.request.urlopen(url + '/health', timeout=2) as response:
                    if json.load(response).get('app') == 'robot-twin':
                        import webbrowser
                        webbrowser.open(url + '/')
                        print('Симулятор уже работает на %s/' % url)
                        return 0
            except (OSError, ValueError, AttributeError):
                pass
        print('порт %d занят: %s' % (args.port, exc))
        sim.running = False
        return 1
    sim.server = server
    worker = threading.Thread(target=sim.loop, daemon=True)
    worker.start()
    print('симулятор запущен: %s/' % url, flush=True)
    if args.open:
        import webbrowser
        threading.Thread(target=webbrowser.open, args=(url + '/',), daemon=True).start()
    try:
        server.serve_forever(poll_interval=0.2)
    except KeyboardInterrupt:
        pass
    finally:
        sim.running = False
        worker.join(timeout=5)
        server.server_close()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
