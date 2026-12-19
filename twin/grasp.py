# -*- coding: utf-8 -*-
"""Сценарий захвата целевого объекта с контактами в MuJoCo.

Последовательность: подъезд → предзахват → захват → сжатие → подъём → поворот →
размещение над резервуаром → отпускание → возврат. Команды идут через всю цепочку
Pi → Uno → PCA9685 → сервоприводы; контакты губок с целью и резервуаром считает MuJoCo.
"""
import math

from .geometry import pose_for_target

STEPS = ('drive', 'pre', 'grasp', 'close', 'lift', 'rotate', 'place', 'release', 'retreat', 'done')
DURATION = {'pre': 1.0, 'grasp': 0.9, 'close': 0.9, 'lift': 1.3, 'place': 1.6, 'release': 1.0, 'retreat': 1.2}


class GraspScenario:
    def __init__(self, bridge, target_name='target_0', stop=0.10, length=0.05, yaw_gain=3.0):
        self.br = bridge
        self.tw = bridge.tw
        self.geo = bridge.geo
        self.target_name = target_name
        self.ring = bridge.m.body(target_name).geomnum[0] > 1
        self.stop, self.length, self.yaw_gain = stop, length, yaw_gain
        front = self.geo['params']['front_edge_x']['v']
        self.front = front
        self.x_obj = front + stop + length / 2.0            # центр цели в системе робота после остановки
        obj_x = bridge.body_pos(target_name)[0]
        self.s_stop = obj_x - self.x_obj                     # координата центра робота, при которой цель в плоскости руки
        resv = next(p for p in self.geo['parts'] if p['name'] == 'reservoir')
        self.resv = resv
        self.top = resv['pos'][2] + resv['size'][2] / 2.0
        self.home = list(self.geo['arm']['poses']['home']['angles'])
        self.pre = pose_for_target(self.geo, (self.x_obj, 0.0, 0.06))['angles'][:3] + [180]
        # When reaching farther, the jaws approach obliquely. Compensate for
        # the recessed contact pad (6 mm max) and leave room for the closing arc.
        # Linear interpolation between the two approach distances, in metres.
        pad_offset = 0.006 * min(1.0, max(0.0, (self.stop - 0.07) / 0.03))
        self.grasp = pose_for_target(self.geo, (self.x_obj + pad_offset, 0.0, 0.003 + pad_offset))['angles'][:3] + [180]
        self.carry = pose_for_target(self.geo, (front + 0.115, 0.0, self.top + 0.065))['angles'][:3] + [0]
        place = pose_for_target(self.geo, (resv['pos'][0], resv['pos'][1], self.top + 0.03))
        self.yaw_place = place['yaw_deg']
        self.place = place['angles'][:3] + [0]
        self.step = 'drive'
        self.t_step = 0.0
        self.t_done = 0.0
        self.finished = False
        self.log = []
        self.max_obj_z = 0.0
        self.max_squeeze = 0.0
        self.max_servo_i = 0.0
        self._gid = None
        self._tid = None
        self._wall = None
        self.per_step = {}
        self.carry_tilt = 0.0
        self.tilt_release = 0.0
        self.yaw_rotate_end = None
        self.tip_carry_z = 0.0
        self._apply()

    # ---- управление
    def _drive_cmd(self):
        e = self.s_stop - float(self.br.d.qpos[0])
        if abs(e) < 0.0015:
            return 0.0
        return max(-25.0, min(50.0, 150.0 * e + (4.0 if e > 0 else -4.0)))

    def _apply(self):
        pi, br = self.tw.pi, self.br
        yaw = math.degrees(br.d.qpos[br.qpos['base_yaw']])
        if self.step == 'drive':
            pi.vl = pi.vr = self._drive_cmd()
            pi.angles = list(self.home)
            return
        pi.vl = pi.vr = 0
        pose = {'pre': self.pre, 'grasp': self.grasp, 'close': self.grasp[:3] + [0], 'lift': self.carry,
                'rotate': self.carry, 'place': self.place, 'release': self.place[:3] + [180],
                'retreat': self.carry, 'done': self.home}[self.step]
        yaw_t = self.yaw_place if self.step in ('rotate', 'place', 'release') else 0.0
        th1 = max(0.0, min(180.0, 115.0 + self.yaw_gain * (yaw_t - yaw)))
        pi.angles = [th1] + list(pose[1:])

    def _next(self, step):
        self.step, self.t_step = step, 0.0
        self.log.append((step, round(self.br.t, 3)))

    def __call__(self, br, t):
        self.t_step += br.mj_dt
        self._track()
        st = self.step
        if st == 'drive':
            s = float(br.d.qpos[0])
            if (abs(self.s_stop - s) < 0.004 and abs(float(br.d.qvel[0])) < 0.02) or self.t_step > 10.0:
                self._next('pre')
        elif st == 'rotate':
            yaw = math.degrees(br.d.qpos[br.qpos['base_yaw']])
            if abs(self.yaw_place - yaw) < 2.0 or self.t_step > 4.0:
                self.yaw_rotate_end = yaw
                self._next('place')
        elif st == 'done':
            self.t_done += br.mj_dt
            if self.t_done > 1.0:
                self.finished = True
        elif self.t_step >= DURATION[st]:
            if st == 'lift':
                self.carry_tilt = self._tilt()
                self.tip_carry_z = self._tip_z()
            if st == 'place':
                self.tilt_release = self._tilt()
            self._next(STEPS[STEPS.index(st) + 1])
        self._apply()

    def _track(self):
        br = self.br
        z = br.body_pos(self.target_name)[2]
        self.max_obj_z = max(self.max_obj_z, z)
        self.max_squeeze = max(self.max_squeeze, abs(float(br.d.actuator_force[br.act['servo_gripper']])))
        st = self.per_step.setdefault(self.step, [99.0, 0.0, 0.0])      # минимум 5 В, максимум тока серво, сила на стенке
        if br.bus_min_step is not None:                                # двойник считает несколько подшагов на шаг MuJoCo
            st[0] = min(st[0], br.bus_min_step)
            st[1] = max(st[1], br.servo_i_sum_step)
            self.max_servo_i = max(self.max_servo_i, br.servo_i_peak_step)
        st[2] = max(st[2], self._wall_force())

    def _wall_force(self):
        """Наибольшая нормальная сила контакта цели со стенками резервуара на этом шаге, Н."""
        import mujoco
        import numpy as np
        br = self.br
        if self._wall is None:
            self._wall = [mujoco.mj_name2id(br.m, mujoco.mjtObj.mjOBJ_GEOM, n) for n in
                          ('reservoir_wall_f', 'reservoir_wall_b', 'reservoir_wall_l', 'reservoir_wall_r')]
            self._tgeom = set((br.m.geom_bodyid == br.m.body(self.target_name).id).nonzero()[0])
            self._f = np.zeros(6)
        best = 0.0
        for i in range(br.d.ncon):
            c = br.d.contact[i]
            if (c.geom1 in self._tgeom and c.geom2 in self._wall) or (c.geom2 in self._tgeom and c.geom1 in self._wall):
                mujoco.mj_contactForce(br.m, br.d, i, self._f)
                best = max(best, float(self._f[0]))
        return best

    def _axis(self):
        """Ось целевого цилиндра в мировых координатах (ось z геома)."""
        import mujoco
        if self._gid is None:
            self._gid = mujoco.mj_name2id(self.br.m, mujoco.mjtObj.mjOBJ_GEOM, self.target_name + '_geom')
        r = self.br.d.geom_xmat[self._gid]
        return [float(r[2]), float(r[5]), float(r[8])]

    def _tilt(self):
        """Угол между осью цели и горизонталью, градусы (0 — лежит плашмя, 90 — стоит торцом)."""
        if self.ring:
            return math.degrees(math.acos(min(1.,abs(self.br.d.body(self.target_name).xmat[8]))))
        return math.degrees(math.asin(max(-1.0, min(1.0, abs(self._axis()[2])))))

    def _tip_z(self):
        """Высота кончика захвата (site grip_tip), м."""
        import mujoco
        if self._tid is None:
            self._tid = mujoco.mj_name2id(self.br.m, mujoco.mjtObj.mjOBJ_SITE, 'grip_tip')
        return float(self.br.d.site_xpos[self._tid][2])

    # ---- итог
    def result(self):
        br = self.br
        pos = br.body_pos(self.target_name)
        vel = br.body_vel(self.target_name)
        rx, ry, rz = self.resv['pos']
        sx, sy, sz = self.resv['size']
        wall = 0.003
        ch = br.body_pos('chassis')
        # Measure in the pitched and rolled chassis frame on the sprung platform.
        local = br.d.body('chassis').xmat.reshape(3,3).T @ (br.d.body(self.target_name).xpos - ch)
        inside = (abs(local[0]-rx) < sx/2-wall and abs(local[1]-ry) < sy/2-wall
                  and rz-sz/2 < local[2] < self.top-0.004)
        line = self.tw.lines[0]
        rest_z = rz - sz / 2 + 0.013
        if self.ring:
            import numpy as np
            # Test the complete ring in the reservoir frame, not its empty centre.
            b=br.m.body(self.target_name)
            ids=range(int(b.geomadr[0])+1,int(b.geomadr[0]+b.geomnum[0]))
            rot=br.d.body('chassis').xmat.reshape(3,3)
            half=br.d.geom_xmat[ids,2::3]*br.m.geom_size[ids,1:2]
            ends=np.vstack((br.d.geom_xpos[ids]+half,br.d.geom_xpos[ids]-half))
            p=(ends-ch)@rot
            radius=self.geo['params']['target_d']['v']/2
            inside=(max(abs(p[:,0]-rx))+radius<=sx/2-wall and max(abs(p[:,1]-ry))+radius<=sy/2-wall
                    and min(p[:,2])-radius>=rz-sz/2 and max(p[:,2])+radius<=self.top)
            rest_z=rz-sz/2+wall+radius
        tilt = self._tilt()
        flat = bool(inside and abs(local[2] - rest_z) <= 0.004 and tilt <= 10.0)
        return {'step': self.step, 'object_pos': [round(v, 4) for v in pos], 'inside_reservoir': bool(inside),
                'placed_flat': flat, 'object_tilt_deg': round(tilt, 1), 'carry_tilt_deg': round(self.carry_tilt, 1),
                'release_tilt_deg': round(self.tilt_release, 1),
                'yaw_rotate_end_deg': None if self.yaw_rotate_end is None else round(self.yaw_rotate_end, 1),
                'tip_carry_z': round(self.tip_carry_z, 4),
                'steps': {k: {'min_5v': round(v[0], 3), 'max_servo_i_a': round(v[1], 3), 'max_wall_n': round(v[2], 3)}
                          for k, v in self.per_step.items()},
                'object_speed': round(math.sqrt(sum(v * v for v in vel)), 4),
                'max_object_z': round(self.max_obj_z, 4), 'max_squeeze_n': round(self.max_squeeze, 3),
                'max_servo_current_a': round(self.max_servo_i, 3),
                'min_5v': round(self.tw.peak.get('v_' + line, (0, 0))[0], 3),
                'robot_x': round(float(br.d.qpos[0]), 4),
                'stop_error_m': round(float(br.d.qpos[0]) - self.s_stop, 4),
                'energy_wh': round(self.tw.energy_j / 3600.0, 5), 'pi_brownout_ever': bool(self.tw.pi_brownout_ever),
                'diag': sorted(self.tw.uno.diag), 'log': self.log}


def run_case(model, variant='v6', stop=0.10, length=0.05, axis='x', start_gap=0.40, t_max=30.0,kind='ring'):
    """Собрать сцену с одной целью и прогнать сценарий до конца."""
    from .mujoco_bridge import MuJoCoBridge
    front = load_front(model)
    x_obj = front + stop + length / 2.0
    br = MuJoCoBridge(model, variant, contacts=True,
                      targets=[{'pos': (x_obj + start_gap, 0.0), 'length': length, 'axis': axis,'kind':kind}])
    sc = GraspScenario(br, stop=stop, length=length)
    while br.t < t_max and not sc.finished:
        sc(br, br.t)
        br.step()
    return br, sc, sc.result()


def load_front(model):
    from .geometry import load_geometry
    return load_geometry()['params']['front_edge_x']['v']
