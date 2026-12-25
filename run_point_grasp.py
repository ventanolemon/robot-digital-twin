"""Захват по T/M в цифровом двойнике. Все порты и камеры только внутри симуляции."""
import argparse
from dataclasses import asdict
import json
import math
from pathlib import Path

from twin import stack13 as sim
from twin.geometry import angles_to_joints, arm_fk
from run_vision_grasp import FRONT, GRIP_KP, RING
from arm_feedback_ver_13 import CHANNELS, ArmFeedback
from control_points_ver_13 import ControlPoints
from point_grasp_ver_13 import (CameraLock, CameraPoint, PointCycle, Route, StablePose,
                                POINT_FLAG, POINT_FW, camera_point, select_route)

ROOT = Path(__file__).resolve().parent
PROFILE = ROOT / 'model/sim13'
OUTPUT = ROOT / 'out/point_grasp_twin'
# Для Sim13 нагрузка и трение дают до 3.3° отклонения привода при подъёме.
# Следующий шаг 4° требует сдвига измерения. У аппаратной станции отдельный допуск.
STEP_TOLERANCE = 3.5


def scene(forward_mm, left_mm, *, free_elbow=False, stock_contact=False):
    if not all(math.isfinite(v) for v in (forward_mm, left_mm)):
        raise ValueError('Нужны конечные координаты кольца')
    cameras = json.loads((PROFILE/'cameras.json').read_text(encoding='utf-8'))
    ring = dict(RING, pos=(FRONT+forward_mm/1000, left_mm/1000), rgba='0.9 0.06 0.06 1')
    br = sim.build_bridge('ont', [ring], **cameras, grip_kp=GRIP_KP)
    if not stock_contact:
        # Настройка расчёта трения из twin.collection для длительного
        # контакта. Масса, геометрия, трение и податливость RING сохранены.
        br.m.opt.impratio = 50.
    # Как в POINT_GRASP, ходовая выключена. Иначе ПИД колёс компенсирует
    # колебания энкодеров при перемещении руки даже с нулевым заданием.
    for key in ('pid.kp', 'pid.ki', 'pid.kd'):
        br.model['params'][key]['v'] = 0.
    br.tw.battery.soc = 1.
    br.m.vis.headlight.ambient[:] = .45
    if free_elbow:
        # Привод не развивает момент. Масса звена и трение шарнира сохранены.
        motor = br.m.actuator('servo_middle')
        motor.gainprm[:] = 0
        motor.biasprm[:] = 0
    return br


def routes(fb, size):
    data = json.loads((PROFILE/'point_grasps.json').read_text(encoding='utf-8'))
    if (data['source'] != 'simulation_only' or data['channels'] != list(CHANNELS)
            or list(size) != data['size']):
        raise ValueError('Неверная таблица контрольных точек Sim13')
    return [Route(r['name'], CameraPoint(**r['camera']), r['arm']).validate(size, fb)
            for r in data['routes']]


def position_mm(geo, angles):
    """Положение кончика руки относительно шасси по измеренным углам при неподвижной базе."""
    if angles is None:
        return None
    joints = angles_to_joints(geo, [sim.protocol.ROT_STOP, *angles])
    tip = arm_fk(geo, 0., joints['q1'], joints['q2'])['tip']
    return [round(x*1000, 2) for x in tip]


def jaw_contacts(br):
    """Независимая проверка. Обратная связь контроллера об этих контактах не знает."""
    touching = set()
    for c in br.d.contact:
        if c.efc_address < 0 or c.dist > 0:
            continue
        names = [br.m.geom(int(g)).name for g in c.geom]
        if any(n.startswith('target_0_geom_') for n in names):
            touching.update(n for n in names if n in ('jaw_l_geom','jaw_r_geom'))
    return len(touching)


class PointPort(sim.UnoPort):
    """Команды Pi через тот же Link и виртуальный Uno. Контроль постоянства CH8."""
    def __init__(self, br):
        super().__init__(br.tw, sim.app.Battery(str(PROFILE)))
        self.packet('B14h', 0x5D, POINT_FW, *([0]*13))
        self.commands = 0
        self.elbow = None

    def write(self, data):
        if data[0] == sim.protocol.CMD_START:
            if (data[1:4] != bytes((0,0,sim.protocol.ROT_STOP)) or data[7] != POINT_FLAG
                    or self.elbow is not None and self.elbow != data[5]):
                raise ValueError('Нарушен стационарный режим или изменено задание локтя')
            self.elbow = data[5]
            self.commands += 1
        return super().write(data)


class Experiment:
    def __init__(self, br, record=False, *, free_elbow=False, elbow=97):
        self.br = br
        self.port = PointPort(br)
        if free_elbow:
            del self.port.ads_channels[5]  # нет потенциометра CH8
        self.link = sim.protocol.Link(self.port, clock=lambda: br.t)
        self.fb = ArmFeedback(PROFILE, clock=lambda: br.t)
        self.points = ControlPoints(self.fb)
        self.vision = sim.create_vision(str(PROFILE), colors=['красный'],
                                        config=str(PROFILE/'detector_config_sim.yaml'))
        self.camera = self.vision.cam = sim.Camera(self.vision, clock=lambda: br.t)
        self.routes = [r for r in routes(self.fb, self.vision.size) if r.arm['start'][1] == elbow]
        if not self.routes:
            raise ValueError('Нет таблицы для указанной установки локтя')
        self.start_pose = self.routes[0].arm['start']
        self.frames = [] if record else None
        self.trace, self.stages, self.reached = [], [], {}
        self.hold_checks = []
        self.perc = sim.protocol.Perception(0.)
        self.index = 0

    def advance(self, check_hold=False):
        for _ in range(round(sim.PERIOD/self.br.mj_dt)):
            self.br.step()
            if check_hold:
                self.hold_checks.append((self.br.body_pos('target_0')[2], jaw_contacts(self.br)))

    def sense(self, check_hold=False):
        self.advance(check_hold)
        self.port.measure()
        self.link.poll()
        self.fb.poll(self.link)
        if self.index % 5 == 0:
            self.camera_qpos = self.br.d.qpos.copy()
            self.perc = self.camera.capture(self.br.m, self.camera_qpos)
            if self.vision.error:
                raise RuntimeError(self.vision.error)
        self.index += 1
        self.point = camera_point(self.perc, self.vision.size)
        self.arm, self.offsets = self.points.update(self.perc.t if self.point else None)
        self.angles = self.fb.pose()[0]

    def capture(self, phase, command, reference):
        """Телеметрия T и M отдельно от оценок по фактическим контактам и высоте."""
        t = round(self.br.t-self.started, 3)
        xy = [self.point.u, self.point.v] if self.point else None
        row = dict(t=t, phase=phase, target=xy, reference=[reference.u, reference.v] if reference else None,
                   camera_t=round(self.perc.t-self.started, 3), offset_ms=self.offsets,
                   mv=self.arm['mv'], paired_deg=self.arm['deg'] if self.offsets else None,
                   angles=[round(a, 2) for a in self.angles] if self.angles else None,
                   goal=list(command), tip_mm=position_mm(self.br.geo, self.angles),
                   height=round(self.br.body_pos('target_0')[2], 6), contact=jaw_contacts(self.br))
        if not self.stages or self.stages[-1]['phase'] != phase:
            self.stages.append(row)
            print(f"{t:5.2f} с  {phase:12}  T {xy}  M {row['angles']}  "
                  f"центр {1000*row['height']:.1f} мм  губок {row['contact']}", flush=True)
        self.trace.append(row)
        if self.frames is not None and self.index % 2 == 1:
            self.frames.append(dict(row, qpos=self.br.d.qpos.copy(), camera_qpos=self.camera_qpos))
        return row

    def acquire(self):
        # Исходная постановка сцены. Дальше только команды PointCycle через порт.
        self.br.tw.pi.angles = [sim.protocol.ROT_STOP, *self.start_pose]
        for _ in range(30):
            self.advance()
        self.started = self.br.t
        lock, stable = CameraLock(self.started), StablePose(self.started)
        target = None
        for _ in range(80):
            self.sense()
            if self.link.ads_errors:
                raise ValueError('CH8 без обратной связи, запуск захвата заблокирован'
                                 if 5 not in self.port.ads_channels else 'Ошибка АЦП')
            if self.perc.t != lock.last:
                target = lock.observe(self.perc, self.vision.size, self.br.t)
            pose = stable.observe(self.fb)
            row = self.capture('start', self.start_pose, None)
            aligned = self.arm['deg']
            if (pose and target and self.offsets and aligned
                    and all(abs(a-b) <= 2 for a,b in zip(pose,aligned))):
                route = select_route(self.routes, target)
                self.reached['start'] = row
                return route, pose
        raise ValueError(self.fb.pose()[1] or 'Нет устойчивой пары T + M')

    def run(self, hold_seconds=5):
        if type(hold_seconds) is not int or not 1 <= hold_seconds <= 60:
            raise ValueError('Время проверки удержания от 1 до 60 целых секунд')
        try:
            route, pose = self.acquire()
            cycle = PointCycle(self.link, self.fb, route, self.vision.size, pose,
                               step_tolerance=STEP_TOLERANCE)
        except ValueError as exc:
            self.capture('stop', self.start_pose, None)
            return self.result('stop', str(exc))
        completed = {'pick':'hover', 'grip':'pick', 'lift':'grip', 'check_hold':'lift'}
        while not cycle.finished:
            self.sense()
            cycle.tick(self.perc)
            row = self.capture(cycle.phase, cycle.command, route.camera)
            if cycle.phase in completed:
                self.reached.setdefault(completed[cycle.phase], row)
        if cycle.phase == 'stop':
            return self.result('stop', cycle.message)
        # Удержание после завершения маршрута. Последнее задание остаётся на PCA.
        samples = []
        for _ in range(round(hold_seconds/sim.PERIOD)):
            self.sense(check_hold=True)
            row = self.capture('check_hold', cycle.command, route.camera)
            samples.append(row)
        # Радиус описанной сферы даёт нижнюю границу просвета при любом наклоне кольца.
        height = min(z for z,_ in self.hold_checks)
        clearance = height-RING['ring_radius']-RING['tube_radius']
        contacts = sum(n == 2 for _,n in self.hold_checks)
        loss = next((i for i,(_,n) in enumerate(self.hold_checks) if n != 2), None)
        held = clearance > 0 and contacts == len(self.hold_checks) and all(r['angles']
                   and all(abs(a-b) <= 4 for a,b in zip(r['angles'], r['goal'])) for r in samples)
        return self.result('held' if held else 'miss',
                           'Кольцо удержано' if held else 'Контакты, высота или углы не подтвердили удержание',
                           clearance_lower_bound_mm=round(clearance*1000, 2),
                           min_height_mm=round(height*1000, 2),
                           contacts_both=contacts, physics_steps=len(self.hold_checks), samples=len(samples),
                           first_contact_loss_s=None if loss is None else round((loss+1)*self.br.mj_dt, 4),
                           hold_s=round(len(samples)*sim.PERIOD, 2), route=asdict(route))

    def result(self, status, message, **details):
        return dict(source='simulation_only', status=status, message=message,
                    impratio=self.br.m.opt.impratio, physics_step_s=self.br.mj_dt,
                    elapsed_s=round(self.br.t-self.started, 2), commands=self.port.commands,
                    elbow_command=self.port.elbow, frames=self.camera.count, ads_frames=self.link.adc_frames,
                    stages=self.stages, reached=self.reached,
                    warnings=[int(n) for n in self.br.d.warning.number], **details)


def run(forward_mm=60., left_mm=37.5, output=None, video=False, *, free_elbow=False,
        stock_contact=False, elbow=97, hold_seconds=5):
    br = scene(forward_mm, left_mm, free_elbow=free_elbow, stock_contact=stock_contact)
    trial = Experiment(br, record=video, free_elbow=free_elbow, elbow=elbow)
    try:
        result = trial.run(hold_seconds)
        result.update(scene_mm=[forward_mm,left_mm], free_elbow=free_elbow)
    finally:
        trial.camera.close()
    if output is not None:
        output = Path(output)
        output.mkdir(exist_ok=True, parents=True)
        for name, data in [('result', result), ('telemetry', trial.trace)]:
            (output/(name+'.json')).write_text(json.dumps(data, ensure_ascii=False, allow_nan=False,
                                                         indent=2)+'\n', encoding='utf-8')
        if video:
            from twin.point_video import render_video
            render_video(br, trial.frames, output/'grasp.mp4')
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--forward-mm', type=float, default=60., help='центр кольца от переднего края')
    parser.add_argument('--left-mm', type=float, default=37.5, help='смещение центра влево')
    parser.add_argument('--output', type=Path, default=OUTPUT)
    parser.add_argument('--video', action='store_true', help='сохранить видео именно этого прогона')
    parser.add_argument('--free-elbow', action='store_true', help='отключить привод и датчик CH8 в модели')
    parser.add_argument('--elbow', type=int, choices=(97,99), default=97,
                        help='начальная установка локтя двойника, постоянная в течение опыта')
    parser.add_argument('--stock-contact', action='store_true', help='проверка с исходным impratio=10 вместо 50')
    parser.add_argument('--hold-seconds', type=int, default=5, help='контроль удержания после подъёма, от 1 до 60 с')
    args = parser.parse_args()
    result = run(args.forward_mm, args.left_mm, args.output, args.video,
                 free_elbow=args.free_elbow, stock_contact=args.stock_contact,
                 elbow=args.elbow, hold_seconds=args.hold_seconds)
    if result['status'] == 'held':
        print(f"Кольцо удержано {result['hold_s']:g} с. Минимальная высота центра {result['min_height_mm']} мм.")
    else:
        print('Захват не подтверждён.', result['message'])
    return 0 if result['status'] == 'held' else 1


if __name__ == '__main__':
    raise SystemExit(main())
