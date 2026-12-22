"""Стенды вождения. Оси и размеры заданы в метрах, X направлена вперёд."""
import math
from xml.etree import ElementTree as ET

from .suspension import vector

# Расчётные коэффициенты скольжения для пары резина / покрытие.
SURFACES = {'dry': .90, 'smooth': .40, 'slick': .16}
STANDS = ('empty', 'blocks', 'terrain')
LANES = {'hill': 0., 'stairs': .60, 'rough': -.60, 'curbs': 1.20, 'slope': -1.20}
DRIVE_HOME = [115., 35., 60., 55.]
# Независимые от перемещаемых кубиков стенки. Координаты центра, длина и ширина.
ROOM = (-1.20, 2.40, -1.55, 1.55)  # x_min, x_max, y_min, y_max
WALLS = (
    (.55, .49, .05, .48), (.79, .705, .43, .05),
    (1.10, -.36, .055, .79), (1.38, -.73, .505, .05),
    (1.69, .46, .05, .65), (-.55, -.55, .45, .05),
)
CUBES = ((.52, 0.), (.33, -.44), (.80, -.66), (1.39, .24), (1.96, -.26),
         (.13, .83), (-.46, .36), (.60, 1.08), (1.23, 1.02), (1.94, -.94))


def default_partitions(stand):
    return tuple((*wall, 0.) for wall in WALLS) if stand == 'blocks' else ()


def add_room(root, stand, partitions=None):
    """Стены и рельеф видны в тех же координатах и в камерах, и в MuJoCo."""
    if stand not in STANDS:
        raise ValueError('Неизвестный стенд')
    room = root.find('worldbody')
    def box(name, center, size, color, echo=False, paint=False, **attrs):
        ET.SubElement(room, 'geom', name=name, type='box', pos=vector(center),
                      size=vector(v / 2 for v in size), rgba=color + ' 1',
                      group='1' if echo else '0', mass='0',
                      contype='0' if paint else '7' if echo else '3',
                      conaffinity='0' if paint else '9', **attrs)

    def wall(name, spec, height, outside=False, z=0.):
        x, y, dx, dy = spec
        box(name, (x, y, z+height/2), (dx, dy, height),
            '.62 .69 .74' if outside else '.27 .39 .5', echo=True)
        box(name+'_edge', (x, y, z+height+.0006), (dx, dy, .0012),
            '.38 .5 .6' if outside else '.29 .70 .76', paint=True)

    # Внутренний размер комнаты 3,6 × 3,1 м. Модель стартует в (0, 0).
    left, right, bottom, top = ROOM
    x, y = (left+right)/2, (bottom+top)/2
    length, width = right-left+.08, top-bottom
    for i, shape in enumerate([(left-.02,y,.04,width), (right+.02,y,.04,width),
                               (x,top+.02,length,.04), (x,bottom-.02,length,.04)]):
        wall(f'perimeter_{i}', shape, .22, True)
    if partitions is None:
        partitions = default_partitions(stand)
    for i, shape in enumerate(partitions):
        if shape is not None:
            wall(f'partition_{i}', shape[:4], .145, z=shape[4])
    if stand != 'terrain':
        return

    width = .445
    teal, slate, blue, amber = '.15 .54 .54', '.31 .42 .52', '.28 .49 .69', '.92 .57 .18'

    def track(lane, samples, color):
        # Положение верхней грани рассчитывается по двум соседним отметкам профиля.
        # Лучи HC-SR04 фильтруют проезжую поверхность, контакты шин работают на всех гранях.
        y = LANES[lane]
        for i, ((x0,h0),(x1,h1)) in enumerate(zip(samples, samples[1:])):
            if x0 == x1 or (h0 == h1 == 0):
                continue
            a = math.atan2(h1-h0, x1-x0)
            length = math.hypot(x1-x0, h1-h0)
            depth = max(h0,h1) + .002
            pos = ((x1+x0)/2 + math.sin(a)*depth/2, y, (h0+h1)/2 - math.cos(a)*depth/2)
            box(f'{lane}_{i}', pos, (length,width,depth),
                color if i % 2 == 0 else slate, euler=vector((0.,-a,0.)))

    track('hill', [(.31,0),(.86,.075),(1.15,.075),(1.70,0)], teal)
    track('slope', [(.31,0),(1.03,.115),(1.37,.115),(2.09,0)], blue)
    for i, mm in enumerate([6,12,18,24,30,24,18,12,6]):
        box(f'stairs_{i}', (.4+i*.17,LANES['stairs'],mm/2000),
            (.17,width,mm/1000), blue if i%2 else slate)
    for i, mm in enumerate([4,7,10,13,16]):
        box(f'curbs_{i}', (.36+i*.35,LANES['curbs'],mm/2000), (.075,width,mm/1000), amber)
    for i, mm in enumerate([5,8,5,10,6,8,4,9,5,7]):
        side = 1 if i%2 else -1
        box(f'rough_{i}', (.34+i*.16,LANES['rough']+.105*side,mm/2000),
            (.075,.21,mm/1000), teal if side>0 else amber,
            euler=vector((0.,0.,side*.20)))


def approach_command(course, vl, vr):
    """Плавное снижение тяги перед срабатыванием защиты Uno."""
    if course.br.braking:
        return course.br.braking.command(vl, vr)
    # Замороженный регулятор предыдущей версии для сравнительных прогонов.
    if vl + vr <= 0:
        return vl, vr
    echo = course.br.tw.uno.sonar_mm
    gap = min((d - limit for d, limit in zip(echo, course.limits) if d > 0), default=9990)
    scale = min(1., (25 + max(0, gap) / 5) / max(abs(vl), abs(vr)))
    return vl * scale, vr * scale


def _surface(br, surface):
    # At equal priority MuJoCo takes the larger coefficient of the pair.
    # Set both roadway and rolling elements, including higher-priority lugs.
    mu = SURFACES[surface]
    br.surface = surface
    roads = tuple(lane + '_' for lane in LANES)
    for i in range(br.m.ngeom):
        name = br.m.geom(i).name
        if (name == 'floor' or name.startswith(roads) or
                (name.startswith('wheel_') and ('_lug_' in name or name.endswith('_geom')))):
            br.m.geom_friction[i, 0] = mu


def driving_scene(variant, stand, lane='hill', tyres='tread', surface='dry', adaptive=True, estimate_grip=True,
                  objects=(), blocks=None, partitions=None):
    # Импорт стека загружает штатные NavConfig и Mission для порогов полигона.
    from .stack13 import MuJoCoBridge
    from .sonars import Course
    from .braking import BrakeGuard
    if stand not in STANDS or lane not in LANES:
        raise ValueError('Неизвестный стенд или полоса')
    from .stand_objects import configure, specs
    targets = specs(objects)
    if partitions is None:
        partitions = default_partitions(stand)
    br = MuJoCoBridge(variant=variant, contacts=True, sonars=True, stand=stand, tyres=tyres,
                      partitions=partitions, targets=targets,
                      grip_kp=4000. if any(o['kind'] != 'cube' for o in objects) else 400.)
    from .motion import MotionEstimate
    _surface(br, surface)
    tw = br.tw
    scale = math.pi * tw.P('wheel.d') / (2 * tw.P('motor.ppr') * tw.P('motor.gear'))
    # At a steady in-place turn the default rover drifts laterally by
    # about 0.11 m/s at 1.65 rad/s. This is an odometry calibration.
    br.motion = MotionEstimate(scale, br.m.site('imu').pos, pivot=.065)
    tw.mpu.gyro_dps = (0., 0., 0.)
    br.tw.dynamic_brake = adaptive
    br.braking = BrakeGuard(br, None if estimate_grip else SURFACES[surface], stand == 'terrain') if adaptive else None
    if stand == 'terrain':
        br.d.qpos[1] = LANES[lane]
        br.mujoco.mj_forward(br.m, br.d)
    from .stand_obstacles import cube_base
    br.stand, br.partitions, br.stand_specs = stand, partitions, objects
    # Размеры площадки и место старта задаёт оператор. Карта начинается в точке старта.
    from .workspace import Fence, WorkArea
    br.area = WorkArea.around(ROOM, (0., LANES[lane] if stand == 'terrain' else 0.))
    br.fence = Fence(br.area, br.tw.P('v_max')) if adaptive else None
    configure(br, stand, objects)
    br.course = Course(br, 'clear', position_check=lambda x, y, h: cube_base(br, x, y, h))
    if blocks is None:
        blocks = CUBES if stand == 'blocks' else ()
    for i, xy in enumerate(blocks):
        if xy is not None:
            br.course.move(i, *xy)
    return br
