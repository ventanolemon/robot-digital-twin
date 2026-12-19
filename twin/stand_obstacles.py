"""Editable physical obstacles. IDs are independent of payload IDs and navigation."""
from dataclasses import dataclass
import math

import numpy as np

from .sonars import CAPACITY
from .stand_objects import RADII, snapshot as payloads
from .stands import CUBES, LANES, ROOM, default_partitions

WALL_SIZE = {'wall_x': (.45, .05), 'wall_y': (.05, .45)}
ROADS = tuple(lane + '_' for lane in LANES)


@dataclass(frozen=True)
class Layout:
    # Keep deleted slots empty so other IDs do not change.
    blocks: tuple = ()
    partitions: tuple = ()  # x, y, full length, full width, base elevation


def defaults(stand):
    return Layout(CUBES if stand == 'blocks' else (), default_partitions(stand))


def current(br):
    return Layout(tuple(tuple(p) if p is not None else None for p in br.course.layout()['blocks']),
                  br.partitions)


def snapshot(br):
    size = br.course.h * 2
    items = [dict(index=i, name=f'block_{i}', kind='cube', x=float(x), y=float(y),
                  z=float(z), dx=size, dy=size, dz=size)
             for i, (x, y, z) in enumerate(br.d.mocap_pos) if z > 0]
    for i, spec in enumerate(br.partitions):
        if spec is None:
            continue
        x, y, dx, dy, base = spec
        name = f'partition_{i}'
        dz = float(2 * br.m.geom(name).size[2])
        items.append(dict(index=CAPACITY+i, name=name, kind='wall_x' if dx > dy else 'wall_y',
                          x=x, y=y, z=base+dz/2, dx=dx, dy=dy, dz=dz))
    return items


def _height(br, x, y, hx, hy):
    """Highest road contact under an upright rectangular footprint."""
    if br.stand != 'terrain':
        return 0.
    top = 0.
    for g in range(br.m.body('world').geomnum[0]):
        if not br.m.geom(g).name.startswith(ROADS):
            continue
        a = br.d.geom_xmat[g].reshape(3, 3)
        sx, sy, sz = br.m.geom_size[g]
        # Lanes use either pitch (ramps) or yaw (roughness). Project the top
        # face into XY and test both pairs of separating axes.
        centre = br.d.geom_xpos[g] + a[:, 2] * sz
        delta = np.array([x, y]) - centre[:2]
        axes = a[:2, :2]
        scale = np.linalg.norm(axes, axis=0)
        basis = axes / scale
        if np.any(abs(delta) >= abs(axes) @ [sx, sy] + [hx, hy]):
            continue
        u, v = delta @ basis
        du, dv = [hx, hy] @ abs(basis)
        if abs(u) >= sx*scale[0] + du or abs(v) >= sy*scale[1] + dv:
            continue
        high_u = (u + math.copysign(du, a[2, 0])) / scale[0]
        top = max(top, centre[2] + a[2, 0] * max(-sx, min(sx, high_u)))
    return float(top)


def _check_bounds(x, y, hx, hy):
    left, right, bottom, top = ROOM
    if not (left+hx <= x <= right-hx and bottom+hy <= y <= top-hy):
        raise ValueError('Поставьте препятствие внутри комнаты')


def _overlap(x, y, hx, hy, px, py, dx, dy):
    # Exact edge-to-edge contact is allowed.
    return abs(x-px) < hx+dx/2-1e-10 and abs(y-py) < hy+dy/2-1e-10


def cube_base(br, x, y, h):
    # Static walls and mocap cubes have no solver contacts with each other.
    _check_bounds(x, y, h, h)
    if any(_overlap(x, y, h, h, *w[:4]) for w in br.partitions if w is not None):
        raise ValueError('Кубик пересекает стенку')
    return _height(br, x, y, h, h)


def _check_site(br, index, x, y, dx, dy):
    hx, hy = dx/2, dy/2
    _check_bounds(x, y, hx, hy)
    for item in snapshot(br):
        if index != item['index'] and _overlap(x, y, hx, hy, item['x'], item['y'], item['dx'], item['dy']):
            raise ValueError('Препятствия пересекаются')
    # The same layout is available after reset and on all five terrain lanes.
    starts = LANES.values() if br.stand == 'terrain' else (0.,)
    if any(_overlap(x, y, hx, hy, 0., start, .36, .26) for start in starts):
        raise ValueError('Оставьте свободное место на старте робота')
    base = br.d.body('chassis')
    rot = base.xmat.reshape(3, 3)[:2, :2]
    local = (np.array([x, y]) - base.xpos[:2]) @ rot
    if np.all(abs(local) < np.array([.18, .13]) + [hx, hy] @ abs(rot)):
        raise ValueError('Выберите место вне шасси')
    for target in payloads(br):
        if math.hypot(max(0., abs(x-target['x'])-hx), max(0., abs(y-target['y'])-hy)) < RADII[target['kind']]:
            raise ValueError('Препятствие пересекает ЦО')


def edit(br, cmd):
    """Stage an edit without changing the live MuJoCo model."""
    action = cmd.get('action')
    if action == 'clear':
        return Layout()
    if action == 'reset':
        return defaults(br.stand)
    old = current(br)
    blocks, walls = list(old.blocks), list(old.partitions)
    if action == 'add':
        kind = cmd.get('kind')
        if kind not in ('cube', *WALL_SIZE):
            raise ValueError('Выберите вид препятствия')
        items = blocks if kind == 'cube' else walls
        slot = next((i for i, p in enumerate(items) if p is None), len(items))
        if slot >= CAPACITY:
            raise ValueError(f'На стенде может быть до {CAPACITY} кубиков и {CAPACITY} стенок')
        if slot == len(items):
            items.append(None)
        index = slot if kind == 'cube' else CAPACITY + slot
        dx, dy = (2*br.course.h,)*2 if kind == 'cube' else WALL_SIZE[kind]
    elif action in ('move', 'remove'):
        index = cmd.get('index')
        item = next((o for o in snapshot(br) if o['index'] == index), None)
        if type(index) is not int or not item:
            raise ValueError('Выберите препятствие на стенде')
        dx, dy = item['dx'], item['dy']
    else:
        raise ValueError('Неизвестное действие с препятствием')
    point = None
    if action != 'remove':
        try:
            x, y = float(cmd.get('x')), float(cmd.get('y'))
        except (TypeError, ValueError, OverflowError):
            raise ValueError('Укажите координаты препятствия') from None
        _check_site(br, index, x, y, dx, dy)
        point = (x, y) if index < CAPACITY else (x, y, dx, dy, _height(br, x, y, dx/2, dy/2))
    if index < CAPACITY:
        blocks[index] = point
    else:
        walls[index-CAPACITY] = point
    return Layout(tuple(blocks), tuple(walls))
