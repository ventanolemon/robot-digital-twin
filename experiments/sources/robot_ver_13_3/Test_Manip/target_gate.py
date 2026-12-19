"""Frame-based target confirmation; deliberately uses no distance model."""
import math


class TargetGate:
    def __init__(self, cfg):
        self.cfg = cfg
        self.reset()

    def reset(self):
        self.samples = []
        self.last_t = None

    def update(self, target, captured, now):
        if target is None or now < captured or now-captured > self.cfg['max_frame_age_s']:
            self.reset()
            return None
        xy = (target['u'], target['v'])
        if not all(math.isfinite(v) and 0 <= v <= 1 for v in xy):
            self.reset()
            return None
        if self.last_t is not None:
            if captured <= self.last_t:
                return None
            if captured-self.last_t > self.cfg['max_frame_age_s']:
                self.reset()
        self.last_t = captured
        if self.samples and any(math.dist(xy, (p['u'], p['v'])) > self.cfg['max_shift'] for _, p in self.samples):
            self.samples = []
        self.samples.append((captured, dict(target)))
        if len(self.samples) >= self.cfg['stable_frames'] and captured-self.samples[0][0] >= self.cfg['stable_time_s']:
            return dict(target)
        self.samples = self.samples[-300:]
        return None
