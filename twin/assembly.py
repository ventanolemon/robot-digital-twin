"""ServoMiniArm, cameras and 4WD mounting hardware. All transforms in metres."""
import math
import xml.etree.ElementTree as ET
from .suspension import mesh_data, vector

ORANGE = '0.94 0.46 0.10 1'
BLUE = '0.13 0.28 0.66 1'
METAL = '0.53 0.60 0.65 1'
DARK = '0.10 0.13 0.16 1'
XY = '-1 0 0 0 0 1'     # STL Y is vertical
FORE = '0 0 -1 -1 0 0'  # forearm extends along STL -X


def visual(body, name, kind, pos, color, mass=0, **attrs):
    return ET.SubElement(body, 'geom', name=name, type=kind, pos=vector(pos), rgba=color,
                         mass=str(mass), contype='0', conaffinity='0', **attrs)


def box(body, name, pos, dim, color, mass=0, **attrs):
    return visual(body, name, 'box', pos, color, mass, size=vector(v/2 for v in dim), **attrs)


def mesh(body, name, asset, pos, color, mass=0, **attrs):
    return visual(body, name, 'mesh', pos, color, mass, mesh=asset, **attrs)


def add_accessories(root, geo):
    assets = root.find('asset')
    for name in ('custom_base', 'base_attach', 'first_arm', 'second_arm', 'arm_gear',
                 'arm_servo_gear', 'custom_bin', 'Fixed_45', 'standoff_30', 'front_bridge', 'rear_bridge'):
        v, f = mesh_data(name + '.stl')
        ET.SubElement(assets, 'mesh', name=name, vertex=v, face=f, scale='0.001 0.001 0.001')
    parts = {p['name']: p for p in geo['parts']}
    chassis = root.find("./worldbody/body[@name='chassis']")
    for name, p in parts.items():
        if name.startswith('bin_post_'):
            x, y, z = p['pos']
            mesh(chassis, name, 'standoff_30', (x, y, z - p['size'][2]/2), vector(p['rgba']), p['mass'])
    p = parts['reservoir']
    x, y, z = p['pos']
    # KOMPAS bin floor is the z=0 face. The four mounting ears project past the walls.
    contacts = chassis.find("geom[@name='reservoir_bottom']") is not None
    mesh(chassis, 'bin_shell', 'custom_bin', (x+.048, y+.040, z-.025),
         vector(p['rgba']), 0 if contacts else p['mass'], xyaxes='1 0 0 0 -1 0')
    for geom in chassis.findall('geom'):
        if geom.get('name', '').startswith('reservoir_'):
            geom.set('rgba', '0 0 0 0')
    # The upper shock eyes remain at the designed station. The bridge stands on
    # the lower plate, sharing its four Ø3 holes with the lower pivot bracket.
    deck = geo['params']['tier1_z']['v'] + geo['params']['plate_th']['v']/2
    for station, x in enumerate((-.105, .105)):
        for i, dx in enumerate((-.0095, .0095)):
            for j, dy in enumerate((-.020, .020)):
                mesh(chassis, f'bridge_post_{station}_{i}_{j}', 'standoff_30',
                     (x+dx, dy, deck), METAL, euler='0 0 0.523598775598')
        bridge = 'front_bridge' if x > 0 else 'rear_bridge'
        mesh(chassis, bridge, bridge, (x, 0, deck+.030), METAL)
    mesh(chassis, 'cam_mount', 'Fixed_45', (.117,0,.106), DARK, parts['cam_mount']['mass'])
    cams = {c['name']: c for c in geo.get('cameras', ())}

    def lens(name, back, radius, half, color):
        """Объектив: цилиндр на оптической оси камеры, чуть позади оптического центра."""
        c = cams.get(name)
        if c is None:
            return
        t = math.radians(-c['pitch_deg'])
        visual(chassis, name[4:] + '_lens', 'cylinder',
               (c['pos'][0] - back * math.cos(t), c['pos'][1], c['pos'][2] + back * math.sin(t)), color,
               size='%g %g' % (radius, half), euler='0 %.6g 0' % (math.pi / 2 + t))

    p = parts['cam_near_body']
    box(chassis, 'cam_near_body', p['pos'], p['size'], '0.12 0.45 0.23 1', p['mass'],
        euler='0 %.6g 0' % math.radians(-cams['cam_near']['pitch_deg']))
    lens('cam_near', .004, .0042, .004, DARK)
    lens('cam_far', .001, .008, .0009, '0.12 0.20 0.29 1')
    add_arm(root, chassis, geo['arm'])


def add_arm(root, chassis, arm):
    b, l1, l2, g = (arm[k] for k in ('base','link1','link2','gripper'))
    x, y, z = b['pos']
    # Centre of the horn bore in the modified part: (128, 77.468) in the XZ plane.
    mesh(chassis, 'yaw_plate', 'custom_base', (x+.077468, y+.128, z-.1255),
         ORANGE, .010, xyaxes='0 -1 0 0 0 1')
    def link(parent, name, spec, pos):
        body = ET.SubElement(parent, 'body', name=name, pos=vector(pos))
        ET.SubElement(body, 'joint', name=spec['joint'], type='hinge',
                      axis=vector(spec['axis']), range=vector(spec['range']))
        return body
    base = link(chassis, 'arm_base', b, b['pos'])
    mesh(base, 'base_attach', 'base_attach', (0,0,.001), ORANGE, .004, xyaxes=XY)
    box(base, 'servo_base', (-.00525,0,.017), (.0225,.0122,.0228), BLUE,.005)
    box(base, 'servo_lower', (-.00525,-.00475,arm['shoulder_h']), (.0225,.022,.0122), BLUE,l1['servo_mass'])
    first = link(base, 'link1', l1, (0,0,arm['shoulder_h']))
    mesh(first, 'link1_geom', 'first_arm', (0,0,-.03995), ORANGE,l1['link_mass'],xyaxes=XY)
    second = link(first, 'link2', l2, (0,0,l1['len']))
    mesh(second, 'link2_geom', 'second_arm', (.153931,0,0), ORANGE,
         l2['link_mass']+g['palm_mass'],xyaxes=FORE)
    box(second, 'servo_middle', (0,-.00475,.00525), (.0122,.022,.0225), BLUE,l2['servo_mass'])
    box(second, 'servo_gripper', (.005,.00921,.07175), (.022,.0122,.0225), BLUE,g['servo_mass'])
    wrist = ET.SubElement(second,'body',name='gripper',pos=vector((g['offset_x'],0,l2['len'])))
    ET.SubElement(wrist,'site',name='grip_tip',pos=vector((0,0,g['jaw_len'])),size='0.001')
    # Mirrored positive joint coordinates, enforced 1:1 by the gear constraint.
    for name, side, asset in (('jaw_l',1,'arm_servo_gear'),('jaw_r',-1,'arm_gear')):
        y = side*g['pivot_y']
        jaw = ET.SubElement(wrist,'body',name=name,pos=vector((0,y,0)))
        ET.SubElement(jaw,'joint',name=name,type='hinge',axis=f'{-side} 0 0',
                      range=vector((0,g['angle_max'])),damping='0.00015')
        mesh(jaw,name+'_cad',asset,(.16498,-y,-l2['len']),ORANGE,g['jaw_mass'],xyaxes=FORE)
        # Contact strips cover the inner distal faces only. A single convex hull
        # of the gear would fill the concave space between the jaws.
        pad = box(jaw,name+'_geom',(0,-y+side*.00165,.0311),(.008,.0033,.0098),'0 0 0 0')
        if chassis.find("geom[@name='reservoir_bottom']") is not None:
            pad.attrib.update(contype='1',conaffinity='1',friction='1.0 0.005 0.0001')
    ET.SubElement(root.find('equality'),'joint',name='gear_pair',joint1='jaw_l',joint2='jaw_r',
                  polycoef='0 1 0 0 0',solref='0.004 1',solimp='0.999 0.9999 0.001')
    for joint in root.findall("./tendon/fixed[@name='grip']/joint"):
        joint.set('coef',str(g['open_max']/(2*g['angle_max'])))
