"""4WD suspension. CAD coordinates in metres, centred on the underside of the lower plate."""
import math
from functools import lru_cache
import numpy as np
from pathlib import Path
import xml.etree.ElementTree as ET
from .wheels import add_wheel_visuals

CAD = Path(__file__).resolve().parents[1] / 'model' / '4wd'


def vector(values):
    return ' '.join(f'{v:.12g}' for v in values)


def relative(point, origin):
    return tuple(a - b for a, b in zip(point, origin))


@lru_cache(maxsize=64)
def mesh_data(file):
    """Embed the binary STL as indexed triangles. XML also works on non-ASCII Windows paths."""
    folder = 'camera_mount' if file in ('Fixed_66.stl', 'Fixed_68.stl', 'Fixed_70.stl') else 'meshes'
    data = (CAD / folder / file).read_bytes()
    dtype = [('normal', '<f4', 3), ('vertices', '<f4', (3, 3)), ('attr', '<u2')]
    triangles = np.frombuffer(data, dtype=dtype, offset=84)
    vertices, faces = np.unique(triangles['vertices'].reshape(-1, 3), axis=0, return_inverse=True)
    return vector(vertices.ravel()), ' '.join(map(str, faces.ravel()))


def add_platform(root, geo, motor, tyres='rigid'):
    """Attach the reference meshes to rigid links and close the four shock loops."""
    params = geo['params']
    chassis = root.find('./worldbody/body[@name="chassis"]')
    deck = params['tier1_z']['v'] - params['plate_th']['v'] / 2
    source = ET.parse(CAD / 'reference_pose.xml')
    assets = source.find('asset')
    root.insert(list(root).index(root.find('worldbody')), assets)
    overrides = {
        'pivot_bracket.stl': 'axle_saddle.stl',
        'shock_bracket_end.stl': 'axle_tower.stl',
        'lower_plate.stl': 'lower_plate_clearance.stl',
        'suspension_arm.stl': 'suspension_arm_clearance.stl',
    }
    for mesh in assets.findall('mesh'):
        file = mesh.attrib.pop('file')
        vertices, faces = mesh_data(overrides.get(file,file))
        mesh.set('vertex', vertices)
        mesh.set('face', faces)
    parts = {p['name']: p for p in geo['parts']}
    geometry = {g.get('name'): g for g in source.findall('./worldbody/body/geom')}

    plate_top = params['plate_th']['v']
    dz_pin = geo['shared']['wheel_d']/2 - deck + .038
    def position(name):
        x, y, z = map(float, geometry[name].get('pos', '0 0 0').split())
        if name.startswith(('arm_', 'pivot_pin_', 'shock_pin_lower_')):
            z += dz_pin
        elif name.startswith('shock_bracket_'):
            z = plate_top
        elif name.startswith(('shock_pin_upper_', 'shock_body_')):
            z = plate_top + params['eye_height']['v']
        return x, y, z + deck

    def mount(body, name, origin=(0, 0, 0), mass=0.0, local=False):
        attrs = dict(geometry[name].attrib)
        if local:
            # The body already carries the CAD frame.
            attrs.pop('xyaxes', None)
            attrs.pop('pos', None)
        else:
            attrs['pos'] = vector(relative(position(name), origin))
        # Bit 2 is reserved for terrain. Use CAD convex hulls for grounding,
        # without self-contacts at bearings or with the fingers and payload.
        terrain = name.startswith(('lower_plate', 'upper_plate', 'arm_', 'pivot_bracket_', 'shock_bracket_'))
        ET.SubElement(body, 'geom', attrs, mass=str(mass), contype='0', conaffinity='2' if terrain else '0')

    mount(chassis, 'lower_plate', mass=parts['tier1']['mass'])
    mount(chassis, 'upper_plate', mass=parts['tier2']['mass'])
    for name in geometry:
        if name.startswith('standoff_'):
            mount(chassis, name, mass=parts['standoff1']['mass'])
        elif name.startswith(('pivot_bracket_', 'shock_bracket_', 'pivot_pin_', 'shock_pin_upper_')):
            mount(chassis, name)

    equality = ET.SubElement(root, 'equality')
    limit = params['swing_limit']['v']
    for w in geo['wheels']:
        x, y, _ = w['pos']
        side = 1 if y > 0 else -1
        # The original CAD assembly retains station IDs 1 (rear) and 3 (front).
        suffix = ('3' if x > 0 else '1') + ('_left' if side > 0 else '_right')
        tag = w['motor'][1:]
        arm_name = 'arm_' + suffix
        shock_name = 'shock_body_' + suffix
        pivot = position(arm_name)
        top = position(shock_name)
        lower_pin = position('shock_pin_lower_' + suffix)
        bottom = (pivot[0], lower_pin[1], lower_pin[2])
        length = math.dist(top, bottom)

        arm = ET.SubElement(chassis, 'body', name='swing_' + tag, pos=vector(pivot))
        ET.SubElement(arm, 'joint', name='swing_' + tag, type='hinge', axis=f'{side} 0 0',
                      range=vector((-limit, limit)), solreflimit='0.005 1')
        mount(arm, arm_name, pivot, params['swing_mass']['v'])
        mount(arm, 'shock_pin_lower_' + suffix, pivot)
        drive = parts[w['motor']]
        # Existing contact and inertia primitives stay in the same frame.
        px, py, pz = relative(drive['pos'], pivot)
        for label, offset, radius, depth, fraction, asset, colour in (
                ('', .019, .0125, .018, .40, '370b', '.65 .67 .68 1'),
                ('_can', -.006, .012, .032, .53, 'can', '.44 .48 .51 1'),
                ('_hall_board', -.023, .011, .002, .04, 'hall', '.05 .42 .25 1'),
                ('_encoder', -.026, .006, .004, .03, 'magnet', '.10 .11 .13 1'),
                ('_shaft', .033, .002, .010, 0, 'shaft', '.76 .72 .52 1')):
            ET.SubElement(arm, 'geom', name=w['motor'] + label + '_proxy', type='cylinder',
                          rgba='0 0 0 0', size=vector((radius, depth/2)), euler='1.570796327 0 0',
                          mass=str(drive['mass']*fraction), pos=vector((px,py + side*offset,pz)),
                          contype='0', conaffinity='2')
            ET.SubElement(arm, 'geom', name=w['motor'] + label, type='mesh',
                          mesh='jga25_' + asset, rgba=colour, mass='0',
                          euler=vector((-side*math.pi/2,0,0)),
                          pos=vector((px,py + side*.028,pz)),contype='0',conaffinity='0')
        wheel = ET.SubElement(arm, 'body', name=w['name'], pos=vector(relative(w['pos'], pivot)))
        ET.SubElement(wheel, 'joint', motor, name=w['joint'], type='hinge', axis='0 1 0')
        radius, half_width = geo['shared']['wheel_d']/2, params['wheel_w']['v']/2
        if tyres == 'tread':
            from .tyres import add_tread
            add_tread(wheel, w['mass'], radius, half_width, side)
        else:
            # A multi-geom body makes MuJoCo reorder principal axes, even for
            # massless visuals. Preserve the original uniform cylinder's frame.
            transverse = w['mass'] * (radius**2/4 + half_width**2/3)
            axial = w['mass'] * radius**2/2
            ET.SubElement(wheel, 'inertial', pos='0 0 0', euler='1.570796327 0 0',
                          mass=str(w['mass']), diaginertia=vector((transverse, transverse, axial)))
            ET.SubElement(wheel, 'geom', name=w['name'] + '_geom', type='cylinder',
                          size=vector((radius, half_width)), euler='1.570796327 0 0',
                          mass=str(w['mass']), rgba='0 0 0 0')
        add_wheel_visuals(assets, wheel, side, radius*2, half_width*2)

        # The local +Z axis runs from the upper eye to the lower eye.
        dy, dz = (bottom[1]-top[1])/length, (bottom[2]-top[2])/length
        damper = ET.SubElement(chassis, 'body', name='damper_' + tag, pos=vector(top),
                               xyaxes=vector((1,0,0,0,dz,-dy)))
        ET.SubElement(damper, 'joint', name='eye_' + tag, type='hinge', axis='1 0 0',
                      damping='0', armature='0')
        mass = params['shock_mass']['v']
        mount(damper, shock_name, mass=mass * 0.5, local=True)
        mount(damper, 'spring_visual_' + suffix, mass=mass * 0.25, local=True)
        # Both eye centres stay on their pins. Compress only the visible coil.
        original = math.hypot(.058,.040)
        scale = (length-.022)/(original-.022)
        assets.find("mesh[@name='spring_visual']").set('scale',vector((.001,.001,.001*scale)))
        damper.find("geom[@name='spring_visual_"+suffix+"']").set('pos',vector((0,0,.011*(1-scale))))
        rod = ET.SubElement(damper, 'body', name='rod_' + tag)
        ET.SubElement(rod, 'joint', name='shock_' + tag, type='slide', axis='0 0 1',
                      damping='0', armature='0')
        # Axial spring and damper act on the two mounts, with leverage varying through travel.
        ET.SubElement(chassis, 'site', name='top_' + tag, pos=vector(top), size='0.001', rgba='0 0 0 0')
        ET.SubElement(arm, 'site', name='bottom_' + tag, pos=vector(relative(bottom, pivot)),
                      size='0.001', rgba='0 0 0 0')
        spring = ET.SubElement(root.find('tendon'), 'spatial', name='spring_' + tag,
                               stiffness=str(params['shock_k']['v']), damping=str(params['shock_c']['v']),
                               springlength=str(length + params['shock_preload']['v']), rgba='0 0 0 0')
        ET.SubElement(spring, 'site', site='top_' + tag)
        ET.SubElement(spring, 'site', site='bottom_' + tag)
        mount(rod, 'shock_rod_' + suffix, mass=mass * 0.25, local=True)
        rod.find('geom').set('pos', vector((0,0,length-original)))
        # One point constraint leaves the lower eye free to rotate about its pin.
        ET.SubElement(equality, 'connect', name='lower_eye_' + tag,
                      body1=rod.get('name'), body2=arm.get('name'), anchor=vector((0, 0, length)),
                      solref='0.004 1', solimp='0.999 0.9999 0.001')
