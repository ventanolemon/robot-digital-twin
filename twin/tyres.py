"""Radially compliant tread for the driving stands. All lengths are in metres."""
import math
import xml.etree.ElementTree as ET

import numpy as np

MODES = ('rigid', 'tread')
SECTORS = 40  # two half pitches for every pair of rows, two blocks per sector
STIFFNESS = 950.0  # N/m per sector, provisional until a measured load/deflection curve is available
DAMPING = 1.3      # N s/m per sector
# Local effective inertia of a radial mode, separate from the translating
# rubber mass. Stabilises the 2 ms implicit step. Does not add vehicle weight.
RADIAL_INERTANCE = .006
TRAVEL = .006
BELT_FRACTION = .32


def _vec(*values):
    return ' '.join(f'{x:.12g}' for x in values)


def add_tread(wheel, mass, radius, half_width, side):
    """Spring-loaded strips share the wheel spin. No cylinder or artificial traction force."""
    name = wheel.get('name')
    belt = mass * BELT_FRACTION
    # Subtract the ring's parallel-axis and local terms from the original
    # cylinder. At rest the total mass, COM and three inertias are unchanged.
    r = radius * (33 / 36)
    radial, span, arc = radius / 9, half_width * 1.6, math.tau * r / SECTORS
    ixx = (span**2 + arc**2) / 12
    iyy = (radial**2 + arc**2) / 12
    izz = (radial**2 + span**2) / 12
    transverse = mass * (radius**2/4 + half_width**2/3) - belt * (r**2 + ixx + izz)/2
    axial = mass * radius**2/2 - belt * (r**2 + iyy)
    ET.SubElement(wheel, 'inertial', pos='0 0 0', mass=str(mass - belt),
                  diaginertia=_vec(transverse, axial, transverse))
    dm = belt/SECTORS
    for i in range(SECTORS):
        # X in the sector frame points outwards. In the wheel frame the
        # centreline sweeps X -> Z. Odd sectors reverse the two tread rows.
        label = f'{name}_sector_{i:02}'
        angle = math.tau * i/SECTORS
        piece = ET.SubElement(wheel, 'body', name=label, euler=_vec(0, -angle, 0))
        ET.SubElement(piece, 'inertial', pos=_vec(r, 0, 0), mass=str(dm),
                      diaginertia=_vec(dm*ixx, dm*iyy, dm*izz))
        ET.SubElement(piece, 'joint', name=label, type='slide', axis='-1 0 0',
                      stiffness=str(STIFFNESS), damping=str(DAMPING), armature=str(RADIAL_INERTANCE),
                      range=_vec(-.0003, TRAVEL), solreflimit='.004 1', solimplimit='.99 .999 .001')
        sign = side if i % 2 == 0 else -side
        # Round the edges of each block for rolling over sharp steps. Axial
        # offsets and half-pitch staggering follow twin.wheels.tyre_meshes.
        for row, y, crown, rad in (('centre', 4.1, 36., 3.55), ('shoulder', -11.7, 35.55, 3.7)):
            half = radius/36  # 2 mm straight portion at nominal scale
            x = math.sqrt(((crown-rad)*radius/36)**2 - half**2)
            offset = sign*y*half_width/17.5
            ET.SubElement(piece, 'geom', name=f'{name}_lug_{i:02}_{row}', type='capsule',
                          fromto=_vec(x, offset, -half, x, offset, half),
                          size=str(rad*radius/36), mass='0', rgba='0 0 0 0',
                          contype='1', conaffinity='0', priority='1', condim='3',
                          solref='.004 1', solimp='.9 .95 .001')


class TyreSensors:
    """Telemetry only. Never writes to the mechanical state or drive controller."""

    def __init__(self, m, wheels, mode):
        self.nodes = {}
        self.tags = [w['motor'][1:] for w in wheels]
        self.wheels = np.array([m.body(w['name']).id for w in wheels])
        self.index = np.full(m.ngeom, -1, dtype=int)
        for k, w in enumerate(wheels):
            name, tag = w['name'], self.tags[k]
            if mode == 'tread':
                self.nodes[tag] = np.array([m.joint(f'{name}_sector_{i:02}').qposadr[0]
                                            for i in range(SECTORS)])
                for i in range(SECTORS):
                    for row in ('centre', 'shoulder'):
                        self.index[m.geom(f'{name}_lug_{i:02}_{row}').id] = k
            else:
                self.index[m.geom(name+'_geom').id] = k

    def _contacts(self, br):
        # Only floor, terrain and static blocks. Never count wheel self-contact.
        m, d = br.m, br.d
        contacts = d.contact
        g0, g1 = contacts.geom.T
        first = self.index[g0] >= 0
        wheel = self.index[np.where(first, g0, g1)]
        other = m.geom_bodyid[np.where(first, g1, g0)]
        adr = contacts.efc_address
        hit = (wheel >= 0) & (adr >= 0) & ((other == 0) | (m.body_mocapid[other] >= 0))
        if not hit.any():
            return np.zeros(len(self.tags)), np.zeros(len(self.tags))

        k = wheel[hit]
        body = m.geom_bodyid[np.where(first, g0, g1)[hit]]
        if m.opt.cone == br.mujoco.mjtCone.mjCONE_ELLIPTIC:
            normal = d.efc_force[adr[hit]]
        else:
            # Pyramidal friction cones store separate edge reactions.
            normal = np.empty(len(k))
            wrench = np.zeros(6)
            for j, i in enumerate(np.flatnonzero(hit)):
                br.mujoco.mj_contactForce(m, d, i, wrench)
                normal[j] = wrench[0]

        # Use the loaded contact location and actual segment velocity, including
        # radial travel and suspension. No nominal-radius odometry is involved.
        v = d.cvel[body]
        offset = contacts.pos[hit] - d.subtree_com[m.body_rootid[body]]
        velocity = v[:, 3:] + np.cross(v[:, :3], offset)
        axis = d.xmat[self.wheels[k], 1::3]
        tangent = np.cross(axis, contacts.frame[hit, :3])
        norm = np.linalg.norm(tangent, axis=1)
        along = np.abs(np.sum(velocity*tangent, axis=1))
        slip = np.divide(along, norm, out=np.zeros_like(along), where=norm > 1e-8)
        load = np.bincount(k, weights=normal, minlength=len(self.tags))
        weighted = np.bincount(k, weights=normal * slip, minlength=len(self.tags))
        return load, weighted

    def read(self, br):
        load, weighted = self._contacts(br)
        result = {}
        for k, tag in enumerate(self.tags):
            profile = (1000*br.d.qpos[self.nodes[tag]]).round(4).tolist() if tag in self.nodes else []
            result[tag] = dict(compression_mm=max(0., max(profile, default=0.)),
                               load_n=round(float(load[k]), 5), radial_mm=profile,
                               slip_m_s=round(float(weighted[k]/load[k]), 6) if load[k] else 0.)
        return result
