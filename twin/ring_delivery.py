"""Use the calibrated lab motion after grasping a corrugated loop on a stand."""
import math

from .cargo import centre, contained, highest, in_bin
from .oval import Transfer
from .ring_pickup import RingPickup
from .stands import DRIVE_HOME


# Shoulder and elbow angles of a press, from the rear wall of the bin to the front.
# The finger lands about 14 and 8 mm behind the chassis centre, then 9, 24 and 53 mm ahead.
PRESSES = ((-.008, (72, 75)), (.005, (75, 68)), (.025, (69, 55)), (.045, (62, 42)), (math.inf, (44, 38)))
# Degrees around the aimed point. Repeating one press exactly changes nothing.
AROUND = (0, 0, -8, 4, 0, 8, -4, -8, 4, 0, 8, -4, 0, -8, 4, 8, 0, -4, 0, 4)
RELEASES = 3
BIN = (.024, -.001)  # m, where the centre of a loop should be at the release
FORWARD = .031  # m, centre of a loop that leans on the front wall
MARGIN = .001  # m below the rim, so that the loop does not rise over it on the move


class RingDelivery:
    """One physical grasp, transfer, release, return and stable-load check."""

    def __init__(self, forward, left):
        self.pick = RingPickup('flex', forward, left)
        self.index = self.transfer = self.result = None
        self.phase = None
        self.presses = self.releases = 0
        self.extra = 0.  # seconds added by corrections

    def cancel(self, br):
        self.pick.cancel(br)
        self.result = 'failed'

    def start_transfer(self, br):
        self.index = self.pick.index
        side = 1 if self.pick.left >= 0 else -1
        # The second loop used to get a fixed series of presses tuned for one
        # grasp. From other grasps it pushed the loop onto a side wall, so both
        # layers are now corrected by the result, see `correct`.
        self.transfer = Transfer(self.pick.poses[-1], side,
                                 lambda: tuple(s.angle for s in br.tw.servos[1:]))
        # The driving position differs from the lab camera pose.
        self.transfer.plan[-1] = ('Возврат в походное положение', 26, tuple(DRIVE_HOME[1:]), 0)
        self.next_tick = br.k
        self.started = br.t
        self.samples = 0

    def aim(self, br):
        """Lower the loop over the middle of the bin, whatever its turn in the jaws.

        The lab pose moves the arm 30 mm ahead before the release. That suits
        a loop hanging behind the fingers. A loop gripped with another turn was
        already centred and landed on the front wall.
        """
        move = self.transfer
        if move.i >= len(move.plan) or move.k or move.plan[move.i][0] != 'Центрирование':
            return
        chassis = br.d.body('chassis')
        tip = (br.d.site('grip_tip').xpos-chassis.xpos) @ chassis.xmat.reshape(3, 3)
        x, y = centre(br, self.index)[:2]
        # These two poses put the fingers 17 and 37 mm ahead of the chassis centre.
        share = min(1., max(0., (BIN[0] - (x-tip[0]) - .017)/.020))
        shoulder = (round(47 - 11*share), round(62 - 7*share))
        yaw = move.plan[move.i][3] + max(-6., min(6., math.degrees((y-BIN[1])/.107)))
        for k in range(move.i, move.i+2):
            phase, ticks, pose, _ = move.plan[k]
            move.plan[k] = phase, ticks, (*shoulder, pose[2]), yaw

    def hanging(self, br):
        """The opened fingers still carry the loop."""
        jaws = {br.m.geom('jaw_l_geom').id, br.m.geom('jaw_r_geom').id}
        roots = br.m.body_rootid[br.m.geom_bodyid]
        return any((a in jaws and roots[b] == br.targets[self.index]) or
                   (b in jaws and roots[a] == br.targets[self.index]) for a, b in br.d.contact.geom)

    def correct(self, br):
        """Before the arm leaves the bin, unhook or press a badly seated loop.

        The fixed sequence was tuned for one grasp. A few millimetres of
        approach error left the loop on a finger or on a wall of the bin.
        The acceptance test itself, cargo.in_bin, is the same as before.
        """
        move = self.transfer
        if move.k or move.i >= len(move.plan) or move.plan[move.i][0] != 'Возврат руки':
            return
        side = 1 if self.pick.left >= 0 else -1
        if self.hanging(br):
            if self.releases >= RELEASES:
                return
            self.releases += 1
            self.insert('Повторный разжим', [
                (14, (36, 55, 110), 171*side), (11, (55, 70, 124), (174 + 2*self.releases)*side),
                (14, (45, 80, 124), 172*side)])
        elif not contained(br, self.index) or highest(br, self.index)[2] > -MARGIN:
            if self.presses >= (4 if contained(br, self.index) else len(AROUND)):
                return
            # Nearly closed jaws work as one blunt finger and cannot catch the rim.
            shoulder = br.geo['arm']['base']['pos'][0]
            ahead, aside, _ = centre(br, self.index)
            x, y, _ = highest(br, self.index)
            if ahead > FORWARD or (ahead > .024 and x > .045):
                # The loop leans on the front wall, a press would push it out.
                # Lower the finger into its hole and pull the rear rim back.
                yaw = 180 - math.degrees(math.atan2(aside, shoulder-.036))
                self.presses += 1
                self.insert('Сдвиг кольца к середине', [
                    (10, (45, 80, 55), yaw), (14, (56, 40, 55), yaw), (12, (75, 68, 55), yaw),
                    (8, (75, 68, 55), yaw), (10, (45, 80, 55), yaw)])
                return
            # Inside of the raised part, so that the finger pushes it off the wall.
            yaw = 180 - math.degrees(math.atan2(.75*y, shoulder-min(x, .053))) + AROUND[self.presses]
            low = next(pose for limit, pose in PRESSES if x < limit)
            self.presses += 1
            self.insert('Повторный прижим', [(10, (45, 80, 55), yaw), (16, (*low, 55), yaw),
                                             (10, (47, 62, 55), yaw), (8, (45, 80, 55), yaw)])

    def insert(self, phase, rows):
        """Extra motions at 20 Hz before the arm leaves the bin."""
        i = self.transfer.i
        self.transfer.plan[i:i] = [(phase, *row) for row in rows]
        self.extra += .05*sum(row[0] for row in rows)

    def tick(self, br):
        if self.result:
            return None, self.result
        if self.transfer is None:
            angles, status = self.pick.tick(br)
            if status != 'ok':
                self.result = status
                return angles, status
            # No drive-home frame between grasp and transfer: keep the pads loaded.
            self.start_transfer(br)
        if br.k < self.next_tick:
            return None, None
        self.next_tick = br.k + round(.05/br.mj_dt)
        if br.t - self.started > 22. + self.extra:
            self.result = 'unseated'
            return [115., *br.tw.pi.angles[1:]], self.result
        self.aim(br)
        self.correct(br)
        if self.transfer.i < len(self.transfer.plan):
            self.phase, pose, rotation = self.transfer.advance(br)
            return [rotation, *pose], None
        self.phase = 'Проверка укладки в резервуар'
        if all(in_bin(br, i) for i in br.cargo | {self.index}):
            self.samples += 1
        else:
            self.samples = 0
        if self.samples >= 12:
            self.result = 'ok'
        return DRIVE_HOME.copy(), self.result
