"""Scene editing and physical payloads. No ground truth is passed to the planner."""
import math

import numpy as np

from .corrugation import FLEX, rim_offset
from .oval import OVAL
from .stands import LANES, ROOM


# The driving benches use distinct colours for identification by the cameras.
RADII = dict(flex=.039, oval=.041, ring=.0475, cube=.051)
DEFAULT_OBJECTS = (dict(kind='flex', x=.34, y=.0214),
                   dict(kind='flex', x=-.12, y=.56))


def specs(objects):
    from run_vision_grasp import RING
    forms = dict(flex=FLEX, oval=dict(OVAL, rgba='.10 .95 .22 1'),
                 ring=dict(RING, rgba='.98 .07 .58 1'), cube=dict(kind='cube'))
    if len(objects) > 16:
        raise ValueError('На одном стенде помещается до 16 ЦО')
    result = []
    for item in objects:
        kind, x, y = item['kind'], item['x'], item['y']
        if kind not in forms or not math.isfinite(x) or not math.isfinite(y):
            raise ValueError('Проверьте тип и положение ЦО')
        r = RADII[kind]
        l, right, bottom, top = ROOM
        if not (l+r <= x <= right-r and bottom+r <= y <= top-r):
            raise ValueError('Поставьте ЦО внутри стенда')
        result.append(dict(forms[kind], pos=(x,y)))
    return result


def _support(br, x, y, radius):
    """Highest road surface under the footprint, including tilted and rotated boxes."""
    z = 0.
    for g in range(br.m.body('world').geomnum[0]):
        if not br.m.geom(g).name.startswith(tuple(k+'_' for k in LANES)):
            continue
        p = br.d.geom_xpos[g]
        a = br.d.geom_xmat[g].reshape(3,3)
        sx,sy,sz = br.m.geom_size[g]
        u,v = (np.array([x,y])-p[:2]) @ (a[:2,:2]/np.linalg.norm(a[:2,:2],axis=0))
        u = (u-a[0,2]*sz)/a[0,0] if abs(a[0,2]) > 1e-7 else u
        du,dv = max(0.,abs(u)-sx),max(0.,abs(v)-sy)
        if math.hypot(du,dv) <= radius:
            end = u + math.copysign(radius, a[2,0])
            z = max(z, p[2]+a[2,2]*sz+a[2,0]*min(sx,max(-sx,end)))
    return float(z)


def configure(br, stand, objects):
    br.object_kinds = [obj['kind'] for obj in objects]
    br.retired = []
    br.cargo = set()
    if 'flex' in br.object_kinds:
        from .oval import bin_materials
        bin_materials(br)
        br.m.opt.impratio = 50.
    for i,item in enumerate(objects):
        kind,x,y = item['kind'],item['x'],item['y']
        r = RADII[kind]
        if 'cargo_from' in item:
            # Temporary spawn outside the room only while recompiling an edit.
            br.d.joint(f'target_{i}').qpos[:3] = 4., i*.2, .3
            continue
        if any(math.hypot(max(0., abs(x-a)-w/2), max(0., abs(y-b)-h/2)) < r
               for a,b,w,h,_ in filter(None, br.partitions)):
            raise ValueError('ЦО пересекает перегородку')
        if any(math.hypot(x-o['x'],y-o['y']) < r+RADII[o['kind']] for o in objects[:i]):
            raise ValueError('Целевые объекты пересекаются')
        # Leave room for returning to the start position.
        dy = y-br.d.qpos[1]
        if -.17-r < x < .15+r and abs(dy) < .12+r:
            raise ValueError('Оставьте свободное место на старте робота')
        if kind == 'oval':
            br.m.geom_condim[br.m.geom_bodyid == br.targets[i]] = 6
        q = br.d.joint(f'target_{i}').qpos
        if stand == 'terrain':
            q[2] += _support(br,x,y,r)
        # As in the single-object lab, present the straight rim towards the arm.
        if kind in ('flex','oval'):
            offset = rim_offset(1) if kind == 'flex' else .014
            angle = math.atan2(dy,x) - math.asin(offset/math.hypot(x,dy))
            q[3:] = math.cos(angle/2),0.,0.,math.sin(angle/2)
    br.mujoco.mj_forward(br.m,br.d)


def snapshot(br):
    return [dict(index=i, kind=kind, x=float(x), y=float(y), z=float(z))
            for i,kind in enumerate(br.object_kinds) if kind and i not in br.cargo
            for x,y,z in [br.d.xpos[br.targets[i]]]]


def retire(br, i):
    """Move a confirmed payload to the off-scene receiver without changing IDs."""
    if br.object_kinds[i] == 'flex':
        raise ValueError('Гофра должна остаться в физической сцене')
    if not br.object_kinds[i]:
        raise ValueError('Этот ЦО уже снят')
    m,d = br.m,br.d
    ids = m.body_rootid[m.geom_bodyid] == br.targets[i]
    m.geom_contype[ids] = m.geom_conaffinity[ids] = 0
    m.geom_rgba[ids,3] = 0
    j = m.joint(f'target_{i}')
    k = int(j.qposadr[0])
    end = int(m.joint(f'target_{i+1}').qposadr[0]) if i+1 < br.n_targets else m.nq
    d.qpos[k:end] = m.key_qpos[0,k:end]
    d.qpos[k:k+3] = 0.,0.,-1.-i*.15
    v = int(j.dofadr[0])
    end = int(m.joint(f'target_{i+1}').dofadr[0]) if i+1 < br.n_targets else m.nv
    d.qvel[v:end] = 0.
    br.retired.append((k,v))
    br.object_kinds[i] = None
    br.mujoco.mj_forward(m,d)


def edit(br, cmd):
    """Prepare a new layout without mutating a running scene on invalid input."""
    action = cmd.get('action')
    current = snapshot(br)
    if action == 'clear':
        return []
    if action in ('remove','move'):
        selected = next((o for o in current if o['index'] == cmd.get('index')), None)
        if not selected:
            raise ValueError('Выберите ЦО на стенде')
        if action == 'remove':
            current.remove(selected)
    elif action == 'add':
        selected = dict(kind=cmd.get('kind'))
        current.append(selected)
    else:
        raise ValueError('Неизвестное действие с ЦО')
    if action in ('move','add'):
        x,y = float(cmd['x']),float(cmd['y'])
        selected.update(x=x,y=y)
        base = br.d.body('chassis')
        forward,left,_ = (np.array([x,y,base.xpos[2]])-base.xpos) @ base.xmat.reshape(3,3)
        r = RADII.get(selected['kind'], .05)
        if -.17-r < forward < .15+r and abs(left) < .12+r:
            raise ValueError('Выберите место вне шасси')
    return [dict(kind=o['kind'],x=o['x'],y=o['y']) for o in current]


def restore_rover(br, previous, *, keep_objects=False):
    """Carry the stopped chassis and arm to the newly compiled object layout."""
    size = int(br.m.joint('target_0').qposadr[0]) if br.n_targets else br.m.nq
    br.d.qpos[:size] = previous.d.qpos[:size]
    br.motion.x,br.motion.y,br.motion.yaw = previous.motion.x,previous.motion.y,previous.motion.yaw
    br.course.last_xy = tuple(br.d.qpos[:2])
    br.course.travel = previous.course.travel
    br.course.edited = previous.course.edited or keep_objects
    first = br.n_targets - len(previous.cargo)
    if keep_objects:
        # Changing only obstacles preserves the target DOFs, their indices
        # and which payloads have already been collected.
        for i, kind in enumerate(previous.object_kinds):
            if kind is None:
                retire(br, i)
        br.d.qpos[size:] = previous.d.qpos[size:]
        br.cargo.update(previous.cargo)
    else:
        # Preserve all joint coordinates of the cargo when floor targets change.
        for i, old in enumerate(sorted(previous.cargo), first):
            src = int(previous.m.joint(f'target_{old}').qposadr[0])
            dst = int(br.m.joint(f'target_{i}').qposadr[0])
            end = int(br.m.joint(f'target_{i+1}').qposadr[0]) if i+1 < br.n_targets else br.m.nq
            br.d.qpos[dst:end] = previous.d.qpos[src:src + (end - dst)]
            br.cargo.add(i)
    br.mujoco.mj_forward(br.m,br.d)
    chassis = br.m.body('chassis').id
    for c in br.d.contact:
        if c.dist >= 0:
            continue
        roots = br.m.body_rootid[br.m.geom_bodyid[c.geom]]
        if keep_objects:
            if any(br.m.geom(g).name.startswith(('block_', 'partition_')) for g in c.geom):
                raise ValueError('Препятствие пересекает робота или ЦО')
        elif chassis in roots and any(b in br.targets[:first] for b in roots):
            raise ValueError('Выберите место вне робота и манипулятора')
    from .sonars import measure
    measure(br)
