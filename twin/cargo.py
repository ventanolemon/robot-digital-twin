"""Geometry and load-bearing contacts of corrugated rings in the moving bin."""
import numpy as np

from .corrugation import PATH


COMPRESSION = .0005  # m, same numerical contact allowance as the single-ring lab
MAX_SPEED = .025     # m/s relative to the reservoir


def _sections(br, index):
    if not 0 <= index < len(br.object_kinds) or br.object_kinds[index] != 'flex':
        return None
    return np.array([br.m.geom(f'target_{index}_geom_{j}').id for j in range(len(PATH))])


def capsule_bounds(br, ids):
    m, d = br.m, br.d
    base = d.body('chassis')
    rotation = base.xmat.reshape(3, 3)
    # Project each actual capsule, including both spherical end caps. The
    # folds deform and rotate independently of the target's free joint.
    centers = (d.geom_xpos[ids] - base.xpos) @ rotation
    axes = d.geom_xmat[ids, 2::3] @ rotation
    extent = np.abs(axes) * m.geom_size[ids, 1:2] + m.geom_size[ids, :1]
    bottom = m.geom('reservoir_bottom')
    back, front, right, left = [m.geom('reservoir_wall_' + side) for side in 'bfrl']
    low = np.array([g.pos[k] + g.size[k] for k, g in enumerate((back, right, bottom))])
    # Allow compression against solid faces, but not above the open rim.
    high = np.array([front.pos[0] - front.size[0] + COMPRESSION,
                     left.pos[1] - left.size[1] + COMPRESSION,
                     min(g.pos[2] + g.size[2] for g in (back, front, right, left))])
    return centers, extent, low, high


def _inside(br, ids):
    centers, extent, low, high = capsule_bounds(br, ids)
    return bool(np.all(centers - extent >= low - COMPRESSION) and np.all(centers + extent <= high))


def _on_stack(br, index):
    """Diagnostic first rest before pressing. Never used to approve driving."""
    ids = _sections(br, index)
    if ids is None:
        return False
    centers, extent, low, high = capsule_bounds(br, ids)
    # All axes within the opening. Allow at most a tube diameter above
    # the rim. The centre of mass must stay below the lip, even in a turn.
    radius = br.m.geom_size[ids, 0]
    z = high[2]
    mass = br.m.body_mass[br.m.geom_bodyid[ids]]
    return bool(np.average(centers[:, 2], weights=mass) < z
                and np.all(centers[:, 2] + extent[:, 2] < z + 2*radius)
                and np.all(centers[:, 2] - extent[:, 2] >= low[2] - COMPRESSION)
                and np.all(centers[:, :2] - extent[:, :2] >= low[:2] - radius[:, None] - COMPRESSION)
                and np.all(centers[:, :2] + extent[:, :2] <= high[:2] + radius[:, None]))


def contained(br, index):
    """Geometry only, also useful while the arm is withdrawing or the rover moves."""
    ids = _sections(br, index)
    return ids is not None and _inside(br, ids)


def centre(br, index):
    """Middle of the loop in chassis axes."""
    return capsule_bounds(br, _sections(br, index))[0].mean(axis=0)


def highest(br, index):
    """Highest section in chassis axes and its height above the rim, m."""
    ids = _sections(br, index)
    centers, extent, _, high = capsule_bounds(br, ids)
    k = int(np.argmax(centers[:, 2] + extent[:, 2]))
    return (float(centers[k, 0]), float(centers[k, 1]),
            float(centers[k, 2] + extent[k, 2] - high[2]))


def _settled(br, ids, bottom, twist):
    mj, m, d = br.mujoco, br.m, br.d
    velocities = np.empty((len(ids), 6))
    for i, gid in enumerate(ids):
        mj.mj_objectVelocity(m, d, mj.mjtObj.mjOBJ_GEOM, int(gid), velocities[i], 0)
    # In world coordinates the bin's velocity varies across its footprint
    # during a turn. Subtract its rigid motion at each capsule centre.
    offset = d.geom_xpos[ids] - d.geom_xpos[bottom]
    relative = velocities[:, 3:] - twist[3:] - np.cross(twist[:3], offset)
    return np.all(np.linalg.norm(relative, axis=1) < MAX_SPEED)


def in_bin(br, index, *, first_rest=False):
    """Require a released, stationary ring and a loaded path to the actual bottom."""
    mj, m, d = br.mujoco, br.m, br.d
    bottom = m.geom('reservoir_bottom').id
    up = d.geom_xmat[bottom, 2::3]
    twist = np.empty(6)
    mj.mj_objectVelocity(m, d, mj.mjtObj.mjOBJ_GEOM, bottom, twist, 0)
    floor = -1
    owner = {bottom: floor}
    for i in set(getattr(br, 'cargo', ())) | {index}:
        ids = _sections(br, i)
        inside = ids is not None and _inside(br, ids)
        if first_rest and not inside and i == index and br.cargo:
            # A loop may already be resting on the lower one before the
            # wrist presses its highest fold below the lip.
            inside = _on_stack(br, i) and any(contained(br, j) for j in br.cargo if j != i)
        if inside and _settled(br, ids, bottom, twist):
            owner.update(dict.fromkeys(ids, i))
        elif i == index:
            return False

    jaws = {m.body('jaw_l').id, m.body('jaw_r').id}
    held = set()
    supports = {}
    force = np.empty(6)
    for j, contact in enumerate(d.contact):
        g1, g2 = contact.geom
        a, b = owner.get(g1), owner.get(g2)
        if a == b:
            continue
        if m.geom_bodyid[g1] in jaws:
            held.add(b)
        if m.geom_bodyid[g2] in jaws:
            held.add(a)
        if a is None or b is None or contact.efc_address < 0:
            continue
        mj.mj_contactForce(m, d, j, force)
        # Positive normal force points from geom1 to geom2. A lateral
        # touch or an unloaded contact cannot support a second layer.
        normal_load = force[0] * (contact.frame[:3] @ up)
        if abs(normal_load) > 1e-6:
            lower, upper = (a, b) if normal_load > 0 else (b, a)
            supports.setdefault(lower, set()).add(upper)

    supported = {floor}
    pending = [floor]
    while pending:
        for upper in supports.get(pending.pop(), ()):
            if upper not in held and upper not in supported:
                supported.add(upper)
                pending.append(upper)
    return index in supported


def load_snapshot(br):
    """Stable order for the viewer. Keep the original scene indices."""
    return [dict(index=int(i), kind='flex') for i in sorted(getattr(br, 'cargo', ()))
            if 0 <= i < len(br.object_kinds) and br.object_kinds[i] == 'flex']
