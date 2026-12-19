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
ARM_CONTACT = 8  # Independent of the payload, ground and sonar bumper bits.


def visual(body, name, kind, pos, color, mass=0, **attrs):
    return ET.SubElement(body, 'geom', name=name, type=kind, pos=vector(pos), rgba=color,
                         mass=str(mass), contype='0', conaffinity='0', **attrs)


def box(body, name, pos, dim, color, mass=0, **attrs):
    return visual(body, name, 'box', pos, color, mass, size=vector(v/2 for v in dim), **attrs)


def mesh(body, name, asset, pos, color, mass=0, **attrs):
    return visual(body, name, 'mesh', pos, color, mass, mesh=asset, **attrs)


def add_accessories(root, geo):
    assets = root.find('asset')
    cams = {c['name']: c for c in geo.get('cameras', ())}
    pitch = -cams.get('cam_near', {}).get('pitch_deg', -45.0)
    holder = f'Fixed_{int(pitch)}' if pitch in (66, 68, 70) else 'Fixed_45'
    for name in ('custom_base', 'base_attach', 'first_arm_gap5', 'second_arm', 'arm_gear',
                 'arm_servo_gear', 'custom_bin', holder, 'standoff_25', 'camera_shoe', 'servo_pivot_bolt',
                 'tray_uno','tray_pi','tray_pca','pcb_clamp','battery_saddle','sonar_fit','micro_servo',
                 'axle_bolt','camera_bolt','sonar_bolt','jga25_370b','jga25_shaft',
                 'jga25_can','jga25_hall','jga25_magnet'):
        v, f = mesh_data(name + '.stl')
        ET.SubElement(assets, 'mesh', name=name, vertex=v, face=f, scale='0.001 0.001 0.001')
    parts = {p['name']: p for p in geo['parts']}
    chassis = root.find("./worldbody/body[@name='chassis']")
    for name, p in parts.items():
        if name.startswith('bin_post_'):
            x, y, z = p['pos']
            mesh(chassis, name, 'standoff_25', (x, y, z - p['size'][2]/2), vector(p['rgba']), p['mass'],
                 euler='0 0 3.141592654' if x<0 else '0 0 0')
    p = parts['reservoir']
    x, y, z = p['pos']
    # KOMPAS bin floor is the z=0 face. The four mounting ears project past the walls.
    contacts = chassis.find("geom[@name='reservoir_bottom']") is not None
    mesh(chassis, 'bin_shell', 'custom_bin', (x+.048, y+.040, z-.025),
         vector(p['rgba']), 0 if contacts else p['mass'], xyaxes='1 0 0 0 -1 0')
    for geom in chassis.findall('geom'):
        if geom.get('name', '').startswith('reservoir_'):
            geom.set('rgba', '0 0 0 0')
    # Four fasteners per axle. The front pair also holds the independent camera shoe.
    deck = geo['params']['tier1_z']['v'] + geo['params']['plate_th']['v']/2
    for station in (1,3):
        x = float(chassis.find(f"geom[@name='pivot_bracket_{station}']").get('pos').split()[0])
        for i in (-1,1):
            for j in (-1,1):
                asset = 'camera_bolt' if station==3 and i==1 else 'axle_bolt'
                mesh(chassis,f'axle_bolt_{station}_{i}_{j}',asset,(x+.0095*i,.020*j,deck),METAL)
        if station==3:
            mesh(chassis,'camera_shoe','camera_shoe',(x,0,deck),DARK)
    mount_electronics(chassis,parts,deck)
    mesh(chassis, 'cam_mount', holder, (.117,0,.106), DARK, parts['cam_mount']['mass'])

    def behind(c, distance):
        angle = math.radians(-c['pitch_deg'])
        x, y, z = c['pos']
        return x - distance * math.cos(angle), y, z + distance * math.sin(angle)

    def lens(name, depth, radius, color):
        """Цилиндр от оптического центра вдоль оси объектива."""
        c = cams.get(name)
        if c is None:
            return
        t = math.radians(-c['pitch_deg'])
        visual(chassis, name[4:] + '_lens', 'cylinder', behind(c, depth / 2), color,
               size='%g %g' % (radius, depth / 2), euler='0 %.6g 0' % (math.pi / 2 + t))

    # Keep the original mass envelopes (including cables) separate from the visible PCBs.
    p = parts['cam_near_body']
    orientation = '0 %.6g 0' % math.radians(pitch)
    box(chassis, 'cam_near_mass', p['pos'], p['size'], '0 0 0 0', p['mass'], euler=orientation)
    if 'cam_near' in cams:
        depth = .0082 if holder == 'Fixed_45' else .0055
        center = behind(cams['cam_near'], depth + p['size'][0] / 2)
        box(chassis, 'cam_near_body', center, p['size'], '0.12 0.45 0.23 1', euler=orientation)
        lens('cam_near', depth, .0042, DARK)
    # The 28° simulation camera fits between the front bracket and the plate edge.
    tilted = cams.get('cam_far', {}).get('pitch_deg') == -28
    if tilted:
        p = parts['cam_far_body']
        inertia = chassis.find("geom[@name='cam_far_body']")
        inertia.set('name', 'cam_far_mass')
        inertia.set('rgba', '0 0 0 0')
        box(chassis, 'cam_far_body', p['pos'], (.012, *p['size'][1:]), vector(p['rgba']))
    lens('cam_far', .0058 if tilted else .001, .008, '0.12 0.20 0.29 1')
    add_arm(root, chassis, geo['arm'],geo['params']['pocket_gap']['v'])
    if contacts:
        arm_contacts(root, chassis)


def arm_contacts(root, chassis):
    """Stop the arm at solid surfaces without filling the bin or the jaw opening."""
    # Only the two distal pads interact with a loose target. Each arm mesh
    # contributes its own convex hull to contact with the bin and the deck.
    # There is no extra inertia and the meshing gear pair never repels itself.
    for geom in chassis.find(".//body[@name='link1']").iter('geom'):
        if geom.get('type') == 'mesh':
            geom.attrib.update(contype=str(ARM_CONTACT), conaffinity='0', priority='2',
                               condim='1', margin='0.0002', solref='0.004 1',
                               solimp='0.999 0.9999 0.0001')

    def solid(geom):
        geom.set('conaffinity', str(int(geom.get('conaffinity', '1')) | ARM_CONTACT))

    # The STL shell would become a solid convex block. Use the existing four
    # walls and floor instead, retaining the hole at the top for placement.
    for geom in chassis.findall('geom'):
        name = geom.get('name', '')
        if (name in ('yaw_plate', 'upper_plate', 'pi_pcb', 'pi_cpu', 'pi_gpio', 'pca9685_pcb', 'pca_chip')
                or name.startswith(('reservoir_', 'bin_post_', 'pi_port_', 'pca_out_', 'clip_', 'tray_'))):
            solid(geom)
    solid(chassis.find(".//geom[@name='servo_base']"))
    solid(root.find("./worldbody/geom[@name='floor']"))
    bump = root.find("./worldbody/body[@name='bump']/geom")
    if bump is not None:
        solid(bump)


def mount_electronics(body, parts, deck):
    # Mounts are included in the existing unassigned fastener/wiring mass budget.
    mount_color = '.18 .20 .23 1'
    mesh(body,'battery_saddle','battery_saddle',(.0485,0,deck),mount_color)
    mesh(body,'sonar_mount','sonar_fit',(.176,0,deck-.074),DARK,xyaxes='0 0 1 0 1 0')
    for y in (-24,-12,12,24):
        x=.131
        mesh(body,'sonar_bolt_'+str(y),'sonar_bolt',(x,y/1000,deck),METAL)
    for label, key, stops, rgba in [('uno','uno_shield',(-16,15),'.03 .31 .50 1'),
                                   ('pi','pi',(-27,27),'.05 .44 .23 1'),
                                   ('pca','pca9685',(-14,14),'.08 .29 .56 1')]:
        p=parts[key]
        x,y,z=p['pos']
        z-=p['size'][2]/2
        across=label=='pca'
        w=p['size'][0 if across else 1]
        yaw=1.570796327 if across else 0
        mesh(body,'tray_'+label,'tray_'+label,(x,y,z-.0049),mount_color,euler=f'0 0 {yaw}')
        for i,a in enumerate(stops):
            for side in (-1,1):
                dx,dy=a*.001,side*w/2
                if across:
                    dx,dy=-dy,dx
                mesh(body,f'clip_{label}_{i}_{side}','pcb_clamp',(x+dx,y+dy,z-.0014),DARK,
                     euler=f'0 0 {yaw+(3.141592654 if side<0 else 0)}')
                tx,ty=(-.006*side,0) if across else (0,.006*side)
                visual(body,f'clip_screw_{label}_{i}_{side}','cylinder',
                       (x+dx+tx,y+dy+ty,z+.002),METAL,size='.00235 .0008')
        box(body,key+'_pcb',(x,y,z+.0008),(*p['size'][:2],.0016),rgba)
        if label=='pi':
            for i,dy in enumerate((-.017,0,.017)):
                box(body,'pi_port_'+str(i),(x+.032,y+dy,z+.0095),(.021,.014,.0158),METAL)
            box(body,'pi_cpu',(x-.008,y,z+.0034),(.015,.015,.0036),DARK)
            box(body,'pi_gpio',(x-.013,y+.024,z+.0056),(.051,.005,.008),DARK)
        if label=='uno':
            box(body,'uno_usb',(x-.027,y+.012,z+.008),(.015,.012,.0128),METAL)
            for side in (-1,1):
                box(body,'uno_header_'+str(side),(x,y+.022*side,z+.010),(.050,.005,.0168),DARK)
            box(body,'motor_shield',(x,y,z+.019),(.067,.051,.002),'.06 .22 .28 1')
            for i in (-1,1):
                box(body,'uno_terminal_'+str(i),(x,y+.018*i,z+.025),(.044,.008,.010),'.11 .56 .47 1')
        if label=='pca':
            for i in range(16):
                box(body,'pca_out_'+str(i),(x-.006,y+.00254*(i-7.5),z+.006),
                    (.0075,.0021,.0088),DARK if i%4 else '.85 .61 .11 1')
            box(body,'pca_chip',(x+.003,0,z+.0031),(.006,.011,.003),DARK)


def add_arm(root, chassis, arm, pocket_gap):
    b, l1, l2, g = (arm[k] for k in ('base','link1','link2','gripper'))
    x, y, z = b['pos']
    # Centre of the horn bore in the modified part: (128, 77.468) in the XZ plane.
    mesh(chassis, 'yaw_plate', 'custom_base', (x+.077468, y+.128, z-.1255),
         ORANGE, .010, xyaxes='0 -1 0 0 0 1')
    def link(parent, name, spec, pos):
        body = ET.SubElement(parent, 'body', name=name, pos=vector(pos))
        joint = ET.SubElement(body, 'joint', name=spec['joint'], type='hinge',
                              axis=vector(spec['axis']), range=vector(spec['range']))
        if name in ('link1', 'link2'):
            # Adjacent bodies share an axle and cannot use their complete
            # convex hulls for self-contact. Use the measured angular stops.
            # Match MJCF keyframe precision at the fully folded elbow.
            joint.attrib.update(range='%.6g %.6g' % tuple(spec['range']),
                                solreflimit='0.004 1', solimplimit='0.999 0.9999 0.0001')
        return body
    base = link(chassis, 'arm_base', b, b['pos'])
    mesh(base, 'base_attach', 'base_attach', (0,0,.001), ORANGE, .004, xyaxes=XY)
    mesh(base,'servo_base','micro_servo',(0,0,.0295),BLUE,.005,xyaxes='1 0 0 0 -1 0')
    servo_back = -.01575 + pocket_gap
    mesh(base,'servo_lower','micro_servo',(0,servo_back,arm['shoulder_h']),DARK,l1['servo_mass'],xyaxes='1 0 0 0 0 -1')
    first = link(base, 'link1', l1, (0,0,arm['shoulder_h']))
    mesh(first, 'link1_geom', 'first_arm_gap5', (0,0,-.03995), ORANGE,l1['link_mass'],xyaxes=XY)
    for end,z in [('shoulder',0),('elbow',l1['len'])]:
        mesh(first,'servo_pivot_'+end,'servo_pivot_bolt',(0,0,z),METAL,xyaxes='1 0 0 0 0 -1')
    second = link(first, 'link2', l2, (0,0,l1['len']))
    mesh(second, 'link2_geom', 'second_arm', (.153931,0,0), ORANGE,
         l2['link_mass']+g['palm_mass'],xyaxes=FORE)
    mesh(second,'servo_middle','micro_servo',(0,servo_back,0),DARK,l2['servo_mass'],xyaxes='0 0 -1 -1 0 0')
    mesh(second,'servo_gripper','micro_servo',(.015,g['pivot_y'],l2['len']),DARK,g['servo_mass'],xyaxes='0 0 1 0 1 0')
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
