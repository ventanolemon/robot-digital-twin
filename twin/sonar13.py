"""Виртуальные HC-SR04 и обратная связь для пяти опытов 13_3 с жёстким кольцом."""
import math
from pathlib import Path

import cv2
import numpy as np

from .stack13 import Stack13, UnoPort, app, i16, protocol
from .sonar13_vision import SonarVision
from .logic import drive_allowed
from .sonars import blocked, directions, request_drive, set_zones

CALIB = Path(__file__).resolve().parents[1] / 'model' / '13_3_сонары_вкл'
PROFILES = ('sonar', 'original', 'tight', 'contact', 'loaded')


def configure_camera(v, br):
    # Ideal pinhole, fixed extrinsics in the initial chassis frame.
    w, h = v.size = (640, 480)
    v.maps = None
    d = br.d
    cam = br.m.camera('cam_near').id
    focal = .5*h / math.tan(math.radians(br.m.cam_fovy[cam])/2)
    origin = d.cam_xpos[cam]
    points = np.float32([[0,0],[w-1,0],[w-1,h-1],[0,h-1]])
    floor = []
    for u, y in points:
        ray = d.cam_xmat[cam].reshape(3,3) @ [(u-w/2)/focal,(h/2-y)/focal,-1]
        p = origin - origin[2] * ray/ray[2]
        floor.append([-100*p[1],100*p[0]])
    v.H = cv2.getPerspectiveTransform(points, np.float32(floor))
    v.inverse_H = np.linalg.inv(v.H)
    v.hull = cv2.convexHull(points)
    v.floor_hull = cv2.perspectiveTransform(v.hull,v.H)


class SonarPort(UnoPort):
    """Виртуальные датчики 13_3. Вход в мм, команды порогов и телеметрия в см."""

    def __init__(self, tw, battery, sensors):
        super().__init__(tw, battery)
        self.sensors = sensors
        self.ads_gain = 0
        self.ranges = [protocol.NO_ECHO] * 3
        self.slot = 0
        self.blocked = False
        self.denied_zones = None

    def _interlock(self):
        side = self.stops[protocol.PAR_STOP_S]
        zones = blocked(self.ranges, (self.stops[protocol.PAR_STOP_C], side, side))
        previous = self.tw.uno.manual_drive
        set_zones(self.tw, zones)
        self.blocked = any(zones)
        if previous and self.tw.uno.drive_locked:
            self.denied_zones = zones

    def request_drive(self, vl, vr):
        accepted = request_drive(self.tw, vl, vr)
        self.denied_zones = None if accepted else self.tw.uno.sonar_stop
        return accepted

    def write(self, data):
        count = super().write(data)
        if data[0] == protocol.CMD_START:
            # The Pi repeats even unchanged commands every 50 ms. A repeat
            # can't release the interlock after a disappearing echo.
            pi = self.tw.pi
            if self.denied_zones and not drive_allowed(self.denied_zones, pi.vl, pi.vr):
                pi.vl = pi.vr = 0
            else:
                self.request_drive(pi.vl, pi.vr)
        elif data[1] in self.stops:
            self._interlock()
        return count

    def ping(self, now):
        if now < self.slot * .033:
            return
        i = (0, 1, 0, 2)[self.slot % 4]
        self.slot += 1
        mm = self.sensors.get(('sonar_c', 'sonar_l', 'sonar_r')[i], -1)
        self.ranges[i] = max(1, round(mm / 10)) if 0 < mm < 4000 else protocol.NO_ECHO
        self._interlock()

    def _sonars(self, status, bad):
        if self.blocked:
            status |= protocol.ST_OBSTACLE
        if self.tw.uno.sonar_stop[1]:
            status |= protocol.ST_OBST_L
        if self.tw.uno.sonar_stop[2]:
            status |= protocol.ST_OBST_R
        return self.ranges, status, bad | 0x60

    def _adc(self):
        # Виртуальные датчики 0,6…4,2 В из arm_feedback.json, только в этих опытах.
        volts = .6 + .02 * self.tw.servos[self.ads_mux - 3].angle
        raw = i16(volts * 32768 / protocol.ADS_GAIN_FS[self.ads_gain])
        self.packet('BhBBB', protocol.ADC_START, raw, 1, self.ads_mux, self.ads_gain)


class LoadedArm(app.Robot):
    """Feed-forward only. Compare the measured shoulder with the original goal."""
    loaded = False
    correction = 0

    def step_arm(self, dt):
        goal = self.arm_target
        self.correction = 0
        if (self.loaded and self.mode == 'АВТО' and goal[1:3] == [90,90]
                and goal[3] == protocol.GRIP_CLOSED and self.mission.sub != 'Аварийный останов'):
            self.correction = -5
            self.arm_target = [goal[0],goal[1]+self.correction,*goal[2:]]
        try:
            super().step_arm(dt)
        finally:
            self.arm_target = goal


class ContactLink(protocol.Link):
    """Only for the separate MuJoCo experiment. Raw feedback remains unchanged."""
    def __init__(self, port, br, robot):
        super().__init__(port)
        self.br, self.robot = br, robot
        self.pads = {br.m.geom('jaw_'+side+'_geom').id for side in ('l','r')}
        self.bilateral = False
        self.since = None

    def state(self, arm, arrived):
        state = super().state(arm,arrived)
        br,robot = self.br,self.robot
        contacts = {}
        for c in br.d.contact:
            a,b = map(int,c.geom)
            if b in self.pads:
                a,b = b,a
            if a in self.pads and c.efc_address >= 0 and br.d.efc_force[c.efc_address] > 0:
                body = int(br.m.geom_bodyid[b])
                if body and br.m.body_dofnum[body] == 6:
                    contacts.setdefault(body,set()).add(a)
        self.bilateral = any(touched == self.pads for touched in contacts.values())
        robot.loaded = self.bilateral
        if not self.bilateral:
            self.since = None
        elif self.since is None:
            self.since = br.t
        normal = state.at_pose

        def at_pose(goal):
            from arm_feedback_ver_13 import TOLERANCE, CHANNELS
            if robot.auto.state != 'ЗАХВАТ' or goal[2] != robot.auto.grasp.calib.grip_closed:
                return normal(goal)
            return (len(arm)==4 and self.since is not None and br.t-self.since >= .15
                    and robot.arm[3] <= goal[2]+TOLERANCE
                    and arm[3] > goal[2] + TOLERANCE
                    and all(robot.feedback.samples[ch][0] >= robot.target_since for ch in CHANNELS)
                    and all(abs(v-g) <= TOLERANCE for v,g in zip(arm[1:3],goal[:2])))
        state.at_pose = at_pose
        return state


class SonarStack(Stack13):
    """Отдельные калибровки. Счётчик миссии ещё не подтверждает укладку в контейнер."""

    test = True
    vision_type = SonarVision
    clock_offset = 100.  # Нулевое время в 13_3 — признак отсутствия свежих данных.

    def __init__(self, br, profile='sonar'):
        if profile not in PROFILES:
            raise ValueError('Неизвестный профиль 13_3')
        if not br.rangefinders or len(br.sonar_adr) != 3:
            raise ValueError('Нужны виртуальные сонары 13_3')
        self.profile = profile
        self.compensate = profile == 'loaded'
        self.contact = profile in ('contact', 'loaded')
        self.pre_m = .25 if profile == 'original' else .05
        self.robot_type = LoadedArm if self.compensate else app.Robot
        super().__init__(br, folder=str(CALIB), pre_m=self.pre_m, sim_clock=True, sync_frames=True)
        configure_camera(self.vision, br)
        if self.contact:
            self.robot.auto.grasp.calib.grip_closed = protocol.GRIP_CLOSED
        elif profile == 'tight':
            self.robot.auto.grasp.calib.grip_closed = 118

    def _make_link(self, battery):
        port = SonarPort(self.br.tw, battery, self.br.sonar_mm)
        link = ContactLink(port, self.br, self.robot) if self.contact else protocol.Link(port)
        return port, link

    def step(self, manual):
        self.port.ping(self.br.t)
        if self.manual and self.br.tw.uno.drive_locked:
            manual.update(vl=0, vr=0)
        super().step(manual)

    def status(self):
        result = super().status()
        r, link = self.robot, self.link
        result.update(allowed=directions(self.br.tw.uno.sonar_stop), locked=self.br.tw.uno.drive_locked,
                      contact=self.contact, compensate=self.compensate, correction=getattr(r, 'correction', 0),
                      pre_mm=round(self.pre_m * 1000), bilateral=getattr(link, 'bilateral', False),
                      stage=r.auto.state, collected=self.mission.collected(),
                      distances=[link.dist, link.dist_l, link.dist_r], measured=r.feedback.pose()[0])
        return result
