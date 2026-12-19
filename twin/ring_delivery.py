"""Use the calibrated lab motion after grasping a corrugated loop on a stand."""
from .cargo import in_bin
from .oval import Transfer
from .ring_pickup import RingPickup
from .stands import DRIVE_HOME


class RingDelivery:
    """One physical grasp, transfer, release, return and stable-load check."""

    def __init__(self, forward, left):
        self.pick = RingPickup('flex', forward, left)
        self.index = self.transfer = self.result = None
        self.phase = None

    def cancel(self, br):
        self.pick.cancel(br)
        self.result = 'failed'

    def start_transfer(self, br):
        self.index = self.pick.index
        side = 1 if self.pick.left >= 0 else -1
        # Unhook the inner finger, level the upper layer, then take the
        # pressure off. Rows are (phase, ticks at 20 Hz, servo angles, yaw).
        settle = [
            ('Освобождение обода', 11, (55, 70, 124), 174*side),
            ('Выравнивание кольца', 7, (54, 66, 104), 180*side),
            ('Выравнивание кольца', 10, (73, 58, 87), 180*side),
            ('Укладка второго слоя', 10, (62, 40, 103), 180*side),
            ('Укладка второго слоя', 10, (37, 47, 107), 179*side),
            ('Укладка второго слоя', 8, (35, 58, 111), 178*side),
            ('Прижим обода', 10, (69, 55, 96), 180*side),
            ('Снятие прижима', 10, (47, 62, 104), 179*side),
        ] if br.cargo else []
        self.transfer = Transfer(self.pick.poses[-1], side,
                                 lambda: tuple(s.angle for s in br.tw.servos[1:]),
                                 before_withdraw=settle)
        # The driving position differs from the lab camera pose.
        self.transfer.plan[-1] = ('Возврат в походное положение', 26, tuple(DRIVE_HOME[1:]), 0)
        self.next_tick = br.k
        self.started = br.t
        self.samples = 0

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
        if br.t - self.started > 22.:
            self.result = 'unseated'
            return [115., *br.tw.pi.angles[1:]], self.result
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
