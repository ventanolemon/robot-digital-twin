"""A closed, spring-loaded tube. No prescribed change of shape or attachment to the arm."""

import math
from xml.etree import ElementTree as ET

import numpy as np

from .suspension import vector

# Approximate centreline in mm, traced from the rectified photo. Local axes
# are forward and left. The straight side of the loop is on the right.
PATH = np.array(
    [
        (27.8, 0),
        (24.9, 10.3),
        (18.2, 18.2),
        (9.4, 22.7),
        (0, 23.9),
        (-9.1, 22),
        (-17.3, 17.4),
        (-23.5, 9.7),
        (-27.8, 0),
        (-26.9, -11.1),
        (-19.4, -19.3),
        (-8.8, -21.4),
        (0, -21.4),
        (8.9, -21.6),
        (18.2, -18),
        (25.6, -10.7),
    ]
)
FLEX = {
    'kind': 'flex',
    'tube_radius': 0.0105,
    'mass': 0.020,
    'bend': 0.007,
    'axial': 300.0,
    'friction': '1.3 0.005 0.001',
}
STIFFNESS = {'soft': (0.0025, 140.0), 'medium': (0.007, 300.0), 'firm': (0.018, 600.0)}
EXPERIMENTS = {'flex-' + key: key for key in STIFFNESS}


def rib_asset(root):
    """Rounded visual ridges. Contacts use the outer envelope, with no extra mass."""
    vertices = []
    for z, radius in [
        (-0.00135, 0.0092),
        (-0.0007, 0.01015),
        (0, 0.0105),
        (0.0007, 0.01015),
        (0.00135, 0.0092),
    ]:
        for a in np.arange(24) * math.tau / 24:
            vertices.extend((radius * math.cos(a), radius * math.sin(a), z))
    asset = root.find('asset')
    if asset.find("mesh[@name='tube_ridge']") is None:
        ET.SubElement(asset, 'mesh', name='tube_ridge', vertex=vector(vertices))


def add_loop(root, index, spec):
    """Ball springs model bending/twist. Short axial travel models the folds."""
    name = f'target_{index}'
    body = root.find(f"./worldbody/body[@name='{name}']")
    pts = np.column_stack([PATH, np.zeros(len(PATH))]) / 1000
    rib_asset(root)
    n = len(pts)
    edges = np.roll(pts, -1, axis=0) - pts
    lengths = np.linalg.norm(edges, axis=1)
    contact = root.find('contact')
    if contact is None:
        contact = ET.SubElement(root, 'contact')
    joint_home = []
    names = [name] + [f'{name}_fold_{i}' for i in range(1, n)]
    for i in range(n):
        start = pts[0] if i == 0 else np.zeros(3)
        if i:
            pos = pts[1] if i == 1 else edges[i - 1]
            body = ET.SubElement(body, 'body', name=names[i], pos=vector(pos))
            ET.SubElement(
                body,
                'joint',
                type='slide',
                name=names[i] + '_slide',
                axis=vector(edges[i - 1] / lengths[i - 1]),
                range='-.0018 .0018',
                stiffness=str(spec['axial']),
                damping='.55',
                armature='.0006',
                solreflimit='.004 1',
            )
            ET.SubElement(
                body,
                'joint',
                type='ball',
                name=names[i] + '_bend',
                stiffness=str(spec['bend']),
                damping='.00014',
                armature='3e-7',
                range='0 .8',
                solreflimit='.004 1',
            )
            joint_home.extend((0, 1, 0, 0, 0))
        ET.SubElement(
            body,
            'geom',
            name=f'{name}_geom_{i}',
            type='capsule',
            fromto=vector([*start, *(start + edges[i])]),
            size=str(spec['tube_radius']),
            mass=str(spec['mass'] * lengths[i] / lengths.sum()),
            rgba='0 0 0 0',
            condim='6',
            friction=spec['friction'],
            solref='.010 1',
            solimp='.85 .95 .002',
        )
        visual = {'mass': '0', 'contype': '0', 'conaffinity': '0'}
        ET.SubElement(
            body,
            'geom',
            type='capsule',
            name=f'{name}_sleeve_{i}',
            fromto=vector([*start, *(start + edges[i])]),
            size='.00945',
            rgba='.62 .01 .025 1',
            **visual,
        )
        for j in range(3):
            ET.SubElement(
                body,
                'geom',
                type='mesh',
                mesh='tube_ridge',
                name=f'{name}_rib_{i}_{j}',
                pos=vector(start + (j + 0.5) * edges[i] / 3),
                zaxis=vector(edges[i] / lengths[i]),
                rgba='.93 .022 .038 1',
                **visual,
            )
        # Neighbouring pieces overlap by design. Opposite sides can collide.
        for j in range(i):
            if min(i - j, n - i + j) <= 3:
                ET.SubElement(contact, 'exclude', body1=names[j], body2=names[i])
    # Enforce coincidence at the splice without fixing it to the world.
    ET.SubElement(
        root.find('equality'),
        'connect',
        name=name + '_seam',
        body1=names[-1],
        body2=name,
        anchor=vector(edges[-1]),
        solref='.004 1',
        solimp='.995 .999 .001',
    )
    return joint_home


def section_ids(m):
    return np.array([m.geom(f'target_0_geom_{i}').id for i in range(len(PATH))])


def endpoints(br):
    ids = br.sections
    half = br.d.geom_xmat[ids, 2::3] * br.m.geom_size[ids, 1:2]
    centers = br.d.geom_xpos[ids]
    # MuJoCo's capsule z-axis points from the second fromto point to the first.
    return centers + half, centers - half


def dimensions(br):
    """Spans along opposing diameters stay independent of rigid rotation."""
    start, end = endpoints(br)
    nodes = (start + np.roll(end, 1, axis=0)) / 2
    radius = br.m.geom_size[br.sections[0], 0]

    def span(i, j):
        return round(float((np.linalg.norm(nodes[i] - nodes[j]) + 2 * radius) * 1000), 2)

    base = br.d.body('chassis')
    local = (np.vstack((start, end)) - base.xpos) @ base.xmat.reshape(3, 3)
    size = (np.ptp(local, axis=0) + 2 * radius) * 1000
    normal = np.linalg.svd(nodes - nodes.mean(0), full_matrices=False)[2][-1]
    # A rolling local frame removes the rigid motion of the ring for the inset.
    x = nodes[0] - nodes[8]
    x /= max(1e-9, np.linalg.norm(x))
    y = nodes[4] - nodes[12]
    y -= x * (x @ y)
    y /= max(1e-9, np.linalg.norm(y))
    profile = (nodes - nodes.mean(0)) @ np.stack([x, y], axis=1) * 1000
    wall = br.m.geom('reservoir_wall_l')
    lip = wall.pos[2] + wall.size[2]
    return {
        'length': span(0, 8),
        'width': span(4, 12),
        'box': np.round(size, 2).tolist(),
        'outline': np.round(profile, 2).tolist(),
        'reference': PATH.tolist(),
        'atBin': bool(
            any(
                br.m.geom('reservoir_bottom').id in pair and any(g in br.sections for g in pair)
                for pair in br.d.contact.geom
            )
        ),
        'clearance': round(float(1000 * (lip - local[:, 2].max() - radius)), 2),
        'center': nodes.mean(0).round(5).tolist(),
        'tilt': round(math.degrees(math.acos(min(1.0, abs(normal[2])))), 1),
        'seam': round(float(np.linalg.norm(start[0] - end[-1]) * 1000), 3),
    }


def rim_offset(side):
    return 0.0214 if side > 0 else -0.0239


def grasp_offset(kind, side):
    """Lateral offset of the rim used by the driving arm, in metres."""
    if kind == 'flex':
        return rim_offset(side)
    return side * {'oval': .014, 'ring': .0375}[kind]
