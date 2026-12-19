"""HC-SR04 teaching scene. SI in MuJoCo, mm in the twin's 0x5B packet."""
import math
import xml.etree.ElementTree as ET

import numpy as np

from .assembly import BLUE, DARK, METAL, box, visual
from .logic import drive_allowed
from .suspension import vector

# sonar_fit.stl: midpoint of each pair on the OUTSIDE of the front cover,
# measured in the chassis frame. +X forward, +Y left. See SONARS.md.
WINDOWS = {'sonar_c': (162, 0, 0), 'sonar_l': (173.9218, 81.11334, 8),
           'sonar_r': (173.9218, -81.11334, -8)}
# robot_uno_usb_ver_10: stopC / stopS, NO_ECHO, ECHO_MAX_US and us/cm.
STOP_MM = (150, 100, 100)
NO_ECHO_MM = 999 * 10
MAX_M = 20000 / 58 / 100
ECHO_GROUP = 1
MASK = np.zeros(6, dtype=np.uint8)
MASK[ECHO_GROUP] = 1
# Local directions of the outer beams in the driving stand sensor model.
# The other experiments retain their calibrated, single axial ray.
FAN = {name: tuple(np.array([math.cos(a), math.sin(a), 0.])
                   for a in (math.radians(yaw - 8), math.radians(yaw + 8)))
       for name, (_, _, yaw) in WINDOWS.items()}
SCENES = ('clear', 'front', 'left', 'right', 'gate', 'swap', 'stagger', 'opening', 'fork', 'trap', 'custom')
# Closed square, 12 wheel diameters per side, corners shared.
SIDE = 12
CAPACITY = 4 * SIDE


def blocked(mm, limits=STOP_MM):
    return [0 < d < limit for d, limit in zip(mm, limits)]


def install(root, geo):
    chassis = root.find("./worldbody/body[@name='chassis']")
    for name, (x, y, degrees) in WINDOWS.items():
        a = math.radians(degrees)
        n = np.array([math.cos(a), math.sin(a), 0.])
        side = np.array([-n[1], n[0], 0.])
        face = np.array([x, y, 44.]) / 1000
        # Rear datum = back of the PCB pocket. Its whole depth is shown
        # schematically as the board. Overall envelope 45 x 20 x 15 mm.
        rear = face - .006 * n
        front = rear + .015 * n
        axes = vector(n)
        yaw = vector((0, 0, a))
        box(chassis, name + '_board', rear + .00125*n, (.0025, .045, .020), BLUE, euler=yaw)
        for k, offset in enumerate((-.013, .013)):
            prefix = f'{name}_{k}'
            end = front + offset * side
            visual(chassis, prefix, 'cylinder', end - .00625*n, METAL,
                   size='.008 .00625', zaxis=axes)
            # Decorative dark face, with a contrasting outer lip.
            visual(chassis, prefix + '_mesh', 'cylinder', end, DARK, size='.007 .0001',
                   zaxis=axes)
        ET.SubElement(chassis, 'site', name=name, pos=vector(front), zaxis=axes,
                      size='.004', rgba='0 0 0 0')
        # Only blocks (bit 4) collide with this envelope. Never the ring,
        # floor, wheels or another robot part. No added inertia.
        ET.SubElement(chassis, 'geom', name=name + '_guard', type='box', euler=yaw,
                      pos=vector(rear + .0075*n), size='.0075 .0265 .0104',
                      mass='0', contype='0', conaffinity='4', rgba='0 0 0 0')
    # The gaps between transducers and the ends of the bumper are solid too.
    # Bit 4 isolates the CAD hull from the floor and loose targets.
    chassis.find("geom[@name='sonar_mount']").set('conaffinity', '4')
    # Explicit echo group: exclude the entire articulated rover, including
    # fingers and suspension. Keep the actual ring, even during pickup.
    world = root.find('worldbody')
    for target in world.findall('body'):
        if target.get('name', '').startswith('target_'):
            for geom in target.iter('geom'):
                # MuJoCo ray casting skips transparent contact capsules.
                # Include the visible corrugated sleeves and ridges too.
                geom.set('group', str(ECHO_GROUP))
    h = geo['shared']['wheel_d'] / 2
    for i in range(CAPACITY):
        body = ET.SubElement(world, 'body', name=f'block_{i}', mocap='true', pos=vector((0, 0, -2*h)))
        ET.SubElement(body, 'geom', name=f'block_{i}', type='box', size=vector((h, h, h)),
                      mass='0', group=str(ECHO_GROUP), contype='6', conaffinity='9',
                      rgba='.96 .68 .12 1')


def measure(br):
    """Echoes independent of obstacle presets. Extra aperture on driving stands."""
    m, d = br.m, br.d
    guard = getattr(br, 'braking', None)
    hit = np.empty(1, dtype=np.int32)
    if guard:
        rotation = d.body('chassis').xmat.reshape(3, 3)
        guard.ray_axes = {}
    for name, adr in br.sonar_adr.items():
        site = d.site(name)
        ray = site.xmat.reshape(3, 3)[:, 2].copy()
        r = br.mujoco.mj_ray(m, d, site.xpos, ray, MASK, 1, -1, hit)
        if guard:
            # A narrow cube can slip between three infinitely thin beams.
            # Sample both edges of a horizontal ±8° fan per acoustic window.
            edges = [rotation @ vector for vector in FAN[name]]
            if guard.terrain:
                # The axial ray can pass under the wall on a descent.
                # Sample the top and bottom of the same aperture as well.
                a = math.radians(8)
                edges.extend(math.cos(a)*ray + sign*math.sin(a)*rotation[:, 2] for sign in (-1, 1))
            for edge in edges:
                echo = br.mujoco.mj_ray(m, d, site.xpos, edge, MASK, 1, -1, hit)
                if echo >= 0 and (r < 0 or echo < r):
                    r, ray = echo, edge
            guard.ray_axes[name] = (rotation.T @ ray).tolist()
        valid = 0 <= r <= MAX_M
        d.sensordata[adr] = r if valid else -1
        br.sonar_mm[name] = max(20, math.floor(1000*r)) if valid else NO_ECHO_MM
    br.tw.uno.sonar_mm = tuple(br.sonar_mm[name] for name in WINDOWS)
    limits = br.course.limits if getattr(br, 'course', None) else STOP_MM
    if guard:
        limits = guard.limits(br, br.tw.uno.sonar_mm)
        set_zones(br.tw, [0 < dist < NO_ECHO_MM and dist <= limit
                          for dist, limit in zip(br.tw.uno.sonar_mm, limits)])
        guard.record(br)
        if getattr(br, 'course', None):
            br.course.limits = limits
    else:
        protect(br.tw, limits)
    if getattr(br, 'course', None) and br.tw.uno.front_blocked:
        br.course.last_stop = br.tw.uno.sonar_mm


def directions(zones):
    return dict(forward=drive_allowed(zones, 1, 1), reverse=drive_allowed(zones, -1, -1),
                left=drive_allowed(zones, -1, 1), right=drive_allowed(zones, 1, -1))


def _halt(tw):
    # Editor updates can happen even when the physics clock is paused.
    tw.uno.stop_drive()
    tw.pi.vl = tw.pi.vr = 0
    for bridge in tw.bridges:
        bridge.set(0., True, brake=tw.dynamic_brake)


def set_zones(tw, zones):
    uno = tw.uno
    uno.sonar_stop = tuple(zones)
    if not uno.front_blocked or uno.drive_locked:
        return
    # Autonomy retains its hard stop. A manual escape remains valid only
    # while it points away from every currently blocked side.
    if uno.manual_drive is None or not drive_allowed(zones, *uno.manual_drive):
        _halt(tw)
    elif not drive_allowed(zones, *uno.setpoint) or not drive_allowed(zones, tw.pi.vl, tw.pi.vr):
        # The operator has already turned away, but a previous command is
        # still active at the Pi or Uno. Keep the escape and drop the old PWM.
        escape = uno.manual_drive
        _halt(tw)
        request_drive(tw, *escape)


def protect(tw, limits):
    set_zones(tw, blocked(tw.uno.sonar_mm, limits))


def request_drive(tw, vl=None, vr=None):
    """One fresh operator input. No arguments means a new automatic mission."""
    uno = tw.uno
    manual = vl is not None
    if manual and not (vl or vr):
        uno.manual_drive = None
        if uno.front_blocked:
            _halt(tw)
        return True  # A stop frame alone never releases the latch.
    if uno.front_blocked and (not manual or not drive_allowed(uno.sonar_stop, vl, vr)):
        _halt(tw)
        return False
    if uno.drive_locked:
        # Ignore wheel fields queued before this input, not the arm fields.
        uno.drive_after = tw.t + tw.link_down.delay
        uno.drive_locked = False
    uno.manual_drive = (vl, vr) if manual else None
    return True


class Course:
    """Kinematic cubes. Moving one never advances the clock or resets the rover."""
    def __init__(self, br, scene, position_check=None):
        self.position_check = position_check
        self.br, self.scene = br, scene
        self.h = br.geo['shared']['wheel_d'] / 2
        from nav_ver_13 import NavConfig
        from mission_ver_13 import DEFAULTS
        self.cfg = NavConfig()
        # Mission.stop_cm() uses centimetres, unlike the 0x5B range fields.
        self.normal = (DEFAULTS['stop_search_return_cm']*10,) + (DEFAULTS['stop_side_cm']*10,)*2
        self.collect = (DEFAULTS['stop_collect_cm']*10,)*3
        self.limits = self.normal
        self.detour = None
        self.last_stop = None
        self.contact = None
        self.travel = 0.
        self.last_xy = tuple(br.d.qpos[:2])
        self.block_ids = {br.m.geom(f'block_{i}').id: i+1 for i in range(CAPACITY)}
        self.goal = None
        self.edited = False
        self.initial = None
        if scene not in SCENES:
            raise ValueError('Неизвестная сцена')
        edge = br.geo['params']['front_edge_x']['v']
        if scene == 'front':
            # Leave a line of sight to the rim on the far camera.
            self.move(0, .44, -br.geo['params']['wheel_w']['v']/2)
        elif scene in ('left', 'right'):
            sign = 1 if scene == 'left' else -1
            self.move(0, .44, sign * (edge - self.h))
        elif scene == 'gate':
            for i, sign in enumerate((1, -1)):
                self.move(i, .44, sign * (edge + self.h))
        elif scene == 'swap':
            self.move(0, .44, 0)
            self.move(1, .44, self.cfg.cell_m)
        elif scene == 'stagger':
            # Same exercise as stagger-left in tools/compare_routes.py.
            self.move(0, .44, 0)
            self.move(1, .44 + self.cfg.cell_m, 4*self.h)
        elif scene in ('trap', 'opening', 'fork'):
            n = SIDE // 2
            for j in range(SIDE):
                x, y = n * 2*self.h, (j-n)*2*self.h
                for k in range(4):
                    # Seven adjacent cubes removed in the recorded user layout.
                    opening = scene == 'opening' and k == 1 and abs(j-n) <= 3
                    # Two side openings plus the six blocks removed at the rear.
                    fork = scene == 'fork' and ((k in (1, 3) and abs(j-n) <= 3)
                                                or (k == 2 and n-3 <= j < n+3))
                    if not (opening or fork):
                        self.move(j*4+k, x, y)
                    x, y = -y, x
            if scene == 'fork':
                # Block 1 dragged into the left opening in the saved exercise.
                self.move(0, .00928643508694655, .42663311480623145)
        measure(br)
        if getattr(br, 'braking', None):
            self.limits = br.braking.active

    def set_collecting(self, collecting):
        self.limits = self.collect if collecting else self.normal
        protect(self.br.tw, self.limits)
        if self.br.tw.uno.front_blocked:
            self.last_stop = self.br.tw.uno.sonar_mm

    def request_drive(self, vl=None, vr=None):
        return request_drive(self.br.tw, vl, vr)

    def layout(self):
        return dict(blocks=[p[:2].tolist() if p[2] > 0 else None for p in self.br.d.mocap_pos],
                    goal=self.goal)

    def load(self, layout):
        # Called only on a fresh, unpublished scene. Invalid arrangements
        # must not displace anything in the user's current session.
        from .collection import place_on_floor
        blocks = layout['blocks']
        if len(blocks) > CAPACITY:
            raise ValueError('Слишком много блоков')
        self.goal = layout.get('goal')
        if self.goal is not None:
            place_on_floor(self.br, *self.goal)
        for i, point in enumerate(blocks):
            if point is not None:
                self.move(i, *point)
        self.initial = self.layout()

    def clear(self):
        br = self.br
        br.d.mocap_pos[:] = (0, 0, -2*self.h)
        br.mujoco.mj_forward(br.m, br.d)
        measure(br)

    def ahead(self):
        b = self.br.d.body('chassis')
        # Use the existing 0.32 m target preset for a sudden obstruction.
        x, y, _ = b.xpos + .32 * b.xmat.reshape(3, 3)[:, 0]
        self.move(0, x, y)

    def move(self, i, x=None, y=None):
        br, h = self.br, self.h
        if i not in range(CAPACITY):
            raise ValueError('Выберите блок из списка')
        z = h
        if x is not None:
            if not all(math.isfinite(v) and abs(v) <= 3-h for v in (x, y)):
                raise ValueError('Поставьте блок внутри площадки')
            if self.position_check:
                z += self.position_check(x, y, h) or 0.
            base = br.d.body('chassis')
            R = base.xmat.reshape(3, 3)
            local = (np.array([x, y, z])-base.xpos) @ R
            # Keep the editor out of the chassis even between contact geoms.
            half = np.array([br.geo['params']['front_edge_x']['v'],
                             max(abs(w['pos'][1]) for w in br.geo['wheels']) +
                             br.geo['params']['wheel_w']['v']/2])
            if np.all(abs(local[:2]) < half + h*abs(R[:2,:2]).sum(axis=0)):
                raise ValueError('Выберите место вне шасси')
            for j, (bx, by, bz) in enumerate(br.d.mocap_pos):
                if j != i and bz > 0 and round(max(abs(x-bx), abs(y-by)), 12) < 2*h:
                    raise ValueError('Блоки пересекаются')
        old = br.d.mocap_pos[i].copy()
        br.d.mocap_pos[i] = (0, 0, -2*h) if x is None else (x, y, z)
        br.mujoco.mj_forward(br.m, br.d)
        gid = br.m.geom(f'block_{i}').id
        if x is not None and any(gid in c.geom and c.dist < 0 for c in br.d.contact):
            br.d.mocap_pos[i] = old
            br.mujoco.mj_forward(br.m, br.d)
            raise ValueError('Блок пересекает ровер или кольцо')
        measure(br)

    def record_step(self):
        # For scoring only, independent of the controller's sensor inputs.
        xy = tuple(self.br.d.qpos[:2])
        self.travel += math.dist(xy, self.last_xy)
        self.last_xy = xy
        if self.contact is None:
            for gid in self.br.d.contact.geom.flat:
                if gid in self.block_ids:
                    self.contact = self.block_ids[gid]
                    break

    def status(self):
        br = self.br
        mm = br.tw.uno.sonar_mm
        cfg = self.cfg
        guard = getattr(br, 'braking', None)
        return dict(avoid=(cfg.sonar_avoid_cm*10, cfg.side_avoid_cm*10),
                    scene='custom' if self.edited else self.scene, preset=self.scene,
                    bypass=self.detour.last if self.detour else None,
                    count=self.detour.count if self.detour else 0, mm=mm, limits=self.limits, collecting=self.limits == self.collect,
                    options=self.detour.options if self.detour else None,
                    revised=bool(self.detour and self.detour.revised),
                    rear_exit=bool(self.detour and self.detour.rear_exit),
                    duty=[h.duty for h in br.tw.bridges],
                    locked=br.tw.uno.drive_locked, stop=list(br.tw.uno.sonar_stop) if guard else blocked(mm, self.limits),
                    none=NO_ECHO_MM, last=self.last_stop,
                    **(dict(braking=guard.status(), ray_axes=[guard.ray_axes[name] for name in WINDOWS])
                       if guard else {}),
                    allowed=directions(br.tw.uno.sonar_stop),
                    travel=self.travel, angles=(self.detour.angle, self.detour.in_angle)
                    if self.detour and self.detour.last else None,
                    contact=self.contact, edited=self.edited, **self.layout())
