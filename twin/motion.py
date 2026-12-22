"""Wheel / IMU dead reckoning. Inputs are portable sensor samples only."""
from collections import deque
import math

G = 9.81
PRIOR = .16  # conservative starting assumption for the three test surfaces


class MotionEstimate:
    """X forward, Y left, Z up. Wheel counts LF, RF, LR, RR, signed forward."""

    def __init__(self, metres_per_count, imu=(-.008, -.015, .1365), pivot=0.):
        self.scale = metres_per_count
        self.imu = tuple(map(float, imu))
        self.pivot = pivot
        self.t = None
        self.velocity = self.wheel_speed = self.yaw_rate = 0.
        self.x = self.y = self.yaw = 0.
        self.up = (0., 0., 1.)
        self.mu, self.confidence = PRIOR, 0.
        self.slip = self.grade = self.rest = self.rolling = 0.
        self.wheel_slip = [0.] * 4
        self.history = deque()
        self.traction = self.mean_v = self.spin = 0.
        self.valid = False

    def sample(self, t, accel_mg, gyro_dps, counts):
        """Use interval means at the encoder cadence, integrate IMU at its own rate."""
        if self.t is not None and t <= self.t:
            return
        if not all(math.isfinite(v) for v in (*accel_mg, *gyro_dps, *counts)):
            self.valid = False
            self.confidence, self.mu = 0., PRIOR
            self.t = None
            return
        wx, wy, wz = (math.radians(value) for value in gyro_dps)
        self.yaw_rate = wz
        rx, ry, rz = self.imu
        lever = wy * rz - wz * ry
        if self.t is None or t - self.t > .075:
            self.t = self.start = t
            self.prev = tuple(counts)
            self.lever = lever
            self.history.clear()
            self.traction = self.mean_v = self.spin = 0.
            self.mu, self.confidence = PRIOR, 0.
            self.valid = False
            return
        dt = t - self.t
        self.t = t
        ax, ay, az = (a / 1000 for a in accel_mg)
        # Transport the gravity direction in body axes. Re-level only at rest.
        a, b, c = self.up
        u, v, w = a + dt*(wz*b-wy*c), b + dt*(wx*c-wz*a), c + dt*(wy*a-wx*b)
        if self.rest > .15 and abs(wy) < .05 and abs(wz) < .05 and .9 < az < 1.1:
            k = min(.15, dt / .12)
            u, v, w = u + k*(ax-u), v + k*(ay-v), w + k*(az-w)
        norm = math.sqrt(u*u + v*v + w*w)
        self.up = u/norm, v/norm, w/norm
        self.grade += min(1., dt/.10) * (-self.up[0] - self.grade)
        # Remove centripetal acceleration and integrate angular acceleration
        # as a change of velocity at the displaced IMU (no noisy derivative).
        radial = wx * (wy*ry + wz*rz) - rx * (wy*wy + wz*wz)
        impulse = (G*ax - radial) * dt - (lever - self.lever)
        self.lever = lever
        before = self.velocity
        # In rotating body axes a sideways slide v_y changes the forward speed
        # by w_z * v_y. The skid-steer centre slides at -pivot * w_z.
        self.velocity += impulse - (G * self.up[0] + self.pivot * wz * wz) * dt
        self.velocity = min(1.6, max(-1.6, self.velocity))
        delta = .5 * (self.velocity + before) * dt
        self.mean_v += delta
        self.traction += impulse
        self.spin += abs(wz) * dt
        # On a slope the body Z axis is not vertical. Project the rates onto the
        # true vertical for the heading and the path onto the floor plan.
        level = math.sqrt(max(.05, 1 - self.up[0]**2))
        turn = (wy*self.up[1] + wz*self.up[2]) / level**2 * dt
        delta *= level
        angle = self.yaw + .5 * turn
        # The estimated centre of rotation of this skid-steer chassis is
        # ahead of its origin. Keep this calibration out of braking.
        sideways = -self.pivot * wz * dt
        self.x += delta * math.cos(angle) - sideways * math.sin(angle)
        self.y += delta * math.sin(angle) + sideways * math.cos(angle)
        self.yaw = math.remainder(self.yaw + turn, math.tau)
        if t - self.start >= .020 - 1e-9:
            self._fuse(t, counts)

    def _fuse(self, t, counts):
        dt = t - self.start
        speeds = [self.scale * (a - b) / dt for a, b in zip(counts, self.prev)]
        wheel = sum(speeds) / 4
        self.start, self.prev = t, tuple(counts)
        predicted = self.mean_v / dt
        effort = self.traction / (dt * G)
        turning = self.spin / dt
        self.mean_v = self.traction = self.spin = 0.
        if max(map(abs, speeds)) > 2.:
            self.valid = False
            self.mu, self.confidence = PRIOR, 0.
            return
        self.valid = True
        self.wheel_speed = wheel
        residual = wheel - predicted
        weight = min(1., dt / .04)
        self.slip += weight * (abs(residual) - self.slip)
        for i, speed in enumerate(speeds):
            longitudinal = predicted + (.090 if i % 2 else -.090) * self.yaw_rate
            self.wheel_slip[i] += weight * (abs(speed - longitudinal) - self.wheel_slip[i])
        # Correct slow inertial drift only while rolling. A locked wheel
        # must not force the estimated chassis speed to zero.
        # Sliding tyres always carry friction. With almost no longitudinal
        # force the wheels must be rolling, so a persistent mismatch is an
        # error of the inertial speed. Without this the gate never reopens.
        # A single spinning wheel is no evidence, compare the axles of each side.
        paired = max(abs(speeds[0]-speeds[2]), abs(speeds[1]-speeds[3])) < .075
        coasting = paired and abs(effort + self.grade) < .05 and abs(effort) < .10
        self.rolling = self.rolling + dt if coasting else 0.
        if abs(residual) < .075 or self.rolling > .10:
            self.velocity += .24 * residual
        if abs(wheel) < .012 and abs(effort + self.grade) < .06 and turning < .07:
            self.rest += dt
            if self.rest > .12:
                self.velocity = 0.
        else:
            self.rest = 0.
        self.history.append((t, effort, abs(residual), turning))
        while self.history[0][0] < t - .079:
            self.history.popleft()
        self.confidence *= math.exp(-dt / 6.)
        if self.mu > PRIOR:
            self.mu = PRIOR + (self.mu - PRIOR) * math.exp(-dt / 12.)
        if len(self.history) < 3:
            return
        # A traction event supplies a lower bound on available friction;
        # at sustained slip the measured longitudinal force is near saturation.
        n = len(self.history)
        demand = abs(sum(r[1] for r in self.history)) / n
        slip = sum(r[2] for r in self.history) / n
        if max(r[3] for r in self.history) > .40 or abs(self.grade) > .08:
            return
        if slip > .095:
            self.mu = min(.65, max(.12, demand * .95))
            self.confidence = .85 if demand > .065 else .25
        elif slip < .06 and demand > max(.20, self.mu):
            self.mu = min(.75, demand)
            self.confidence = .55
