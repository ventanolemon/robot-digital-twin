"""Прогноз остановки на ручных стендах. Внутри расчёта единицы СИ."""
import math

NO_ECHO = 9990  # мм, как sonars.NO_ECHO_MM


# Запас от акустического окна до препятствия и гистерезис при отходе, мм.
CLEARANCE_MM = (150, 125, 125)
RELEASE_MM = 25
MOTOR_TIME = .100


def stopping_path(speed, mu, delay, downhill=0.):
    """Дистанция при торможении, ограниченном приводом и сцеплением.

    При малой скорости противо-ЭДС падает, a ~ v / MOTOR_TIME. Выше
    скорости перехода замедление ограничивает контакт. Интегрируем v/a
    по скорости по обе стороны перехода. Параметры сверены с заездами
    tools/compare_braking.py. Уклон задан синусом, спуск положителен.
    """
    v = max(0., speed)
    grade = max(0., min(1., downhill))
    grip = 9.81 * (.85 * mu * math.sqrt(1 - grade**2) - grade)
    # При крутом спуске одной электрической нагрузки для удержания мало.
    # Оценка ограничена снизу по замедлению для конечного горизонта.
    decel = max(.25, grip)
    transition = min(v, MOTOR_TIME * decel)
    return v * delay + transition * MOTOR_TIME + (v*v - transition**2) / (2 * decel)


class BrakeGuard:
    """Один расчёт для ограничителя команды, локальной блокировки и панели."""

    def __init__(self, br, mu, terrain):
        self.sensor_mode = mu is None
        self.mu, self.terrain = br.motion.mu if self.sensor_mode else mu, terrain
        self.info = {}
        self.active = CLEARANCE_MM
        self.k = br.k
        self.hold_pwm = 0.
        self.crest_limit = False
        # За вершиной может начаться спуск. На наиболее крутой рампе
        # отводим на замедление одну колёсную базу, включая плоскую вершину.
        axles = [wheel['pos'][0] for wheel in br.geo['wheels']]
        self.wheelbase = max(axles) - min(axles)
        # Резерв на кадр Pi, транспорт, период ПИД и один шаг механики.
        # Защита Uno действует локально, без искусственной паузы.
        self.delay = br.tw.pi.period + br.tw.link_down.delay + br.tw.P('pid.dt') + br.mj_dt
        self.v_max = br.tw.P('v_max')
        self.grade = 0.
        self.hold_integral = 0.
        self.release = [0, 0, 0]
        self.phase = 'free'
        self.slow = False
        self.trigger = None
        self.last_mm = None
        self.previous_xy = None
        self.quiet = 0.
        self.driving = False
        # Ближний и дальний край кольца, к которому робот подъезжает по камерам, мм.
        self.payload = None

    def command(self, vl, vr):
        self.slow = False
        if vl + vr <= 0:
            return vl, vr
        # Снижаем скорость заранее. Сохраняем кривизну дуги, а на малой
        # скорости оставляем возможность подъехать до границы защиты.
        comfortable = min(.95, .32 * self.mu * 9.81)
        if self.sensor_mode and self.terrain:
            # On a descent reserve most of the available longitudinal
            # deceleration for the hard stop. Start reducing torque earlier.
            available = 9.81 * (.85 * self.mu - max(0., self.grade))
            comfortable = min(comfortable, max(.25, .35 * available))
        crest_decel = max(.25, 9.81 * (.85 * self.mu - .115 / .72))
        crest_speed = math.sqrt(2 * crest_decel * self.wheelbase) if self.terrain else math.inf
        if self.sensor_mode and not self.crest_limit:
            crest_speed = math.inf
        speed = min(crest_speed, math.sqrt(.20**2 + 2 * comfortable * self.room))
        cap = speed / self.v_max * 100
        scale = min(1., cap / max(abs(vl), abs(vr)))
        self.slow = scale < 1.
        return vl * scale, vr * scale

    def limits(self, br, mm):
        self.elapsed = (br.k - self.k) * br.mj_dt
        self.k = br.k
        if self.sensor_mode:
            obs = br.motion
            v, yaw, self.mu = obs.velocity, obs.yaw_rate, obs.mu
            self.grade = obs.grade
            # While taking up drive below the lowest terrain speed cap,
            # observe available traction. Apply the cap on the first slip,
            # once moving, or on a grade. Hysteresis avoids oscillation.
            if abs(v) > .22 or obs.slip > .06 or abs(self.grade) > .035:
                self.crest_limit = True
            elif abs(v) < .03 and obs.rest > .15:
                self.crest_limit = False
            self.info = dict(mu=round(obs.mu, 4), confidence=round(obs.confidence, 3),
                             velocity_m_s=round(v, 5), slip_m_s=round(obs.slip, 5),
                             wheel_m_s=round(obs.wheel_speed, 5), valid=obs.valid,
                             wheel_slip_m_s=dict(zip(('lf','rf','lr','rr'),
                                                     (round(s,5) for s in obs.wheel_slip))))
        else:
            # Frozen reference only for experiments with known ground truth.
            d = br.d
            rotation = d.body('chassis').xmat.reshape(3, 3)
            v = float(d.qvel[:3] @ rotation[:, 0])
            yaw = float(d.qvel[5])
            self.grade += (float(-rotation[2, 0]) - self.grade) * self.elapsed / .10
        # При почти нулевой противо-ЭДС на спуске остаётся скатывание.
        # ПИ-регулятор нулевой скорости может создать только момент назад.
        # Ограничение 12% оставляет большую часть периода под замыкание.
        if (self.terrain and br.tw.uno.braking and self.grade > .025 and abs(v) < .09
                and br.tw.uno.manual_drive is None):
            feedback = v
            if self.sensor_mode and abs(v) < .05 and abs(obs.wheel_speed) < .05 and obs.slip < .05:
                # The small velocity of a rolling wheel can be hidden by a
                # pitch bias in the IMU. Use encoder feedback near rest.
                feedback = obs.wheel_speed
            self.hold_integral = min(.12, max(0., self.hold_integral + 8 * feedback * self.elapsed))
            self.hold_pwm = -min(.12, max(0., self.hold_integral + .8 * feedback))
        else:
            self.hold_integral = self.hold_pwm = 0.
        br.tw.hill_hold = self.hold_pwm
        # Продольная скорость центра и двух внешних краёв бампера.
        speeds = (v, v - .112 * yaw, v + .112 * yaw)
        # На рельефе нижний край луча видит кольцо, лежащее на полу. Подъезд
        # разрешён только к эху, которое лежит в пределах кольца по камере.
        # Робот останавливается перед центром кольца, поэтому предмет сразу
        # за ним недостижим. Любое другое эхо по-прежнему вызывает торможение.
        if self.payload is not None:
            low, high = self.payload
            mm = [NO_ECHO if low <= dist <= high else dist for dist in mm]
        self.checked = tuple(mm)
        paths = [1000 * stopping_path(vi, self.mu, self.delay, self.grade) for vi in speeds]
        thresholds = [base + math.ceil(path) for base, path in zip(CLEARANCE_MM, paths)]
        self.room = max(0, min(dist - base for dist, base in zip(mm, CLEARANCE_MM))) / 1000
        # Минимальный запас может оказаться у другого датчика, чем минимум мм.
        i = min(range(3), key=lambda j: mm[j] - thresholds[j])
        self.current = dict(sensor='CLR'[i], speed_mm_s=round(1000 * max(0., speeds[i])),
                            distance_mm=mm[i], threshold_mm=thresholds[i], path_mm=round(paths[i], 1))
        # Падение скорости не открывает путь снова. Для снятия зоны нужно
        # фактическое увеличение расстояния или исчезновение препятствия.
        for j, dist in enumerate(mm):
            thresholds[j] = max(thresholds[j], self.release[j])
            if 0 < dist <= thresholds[j]:
                release = max(CLEARANCE_MM[j], dist) + RELEASE_MM
                self.release[j] = min(self.release[j] or release, release)
            else:
                self.release[j] = 0
        self.active = tuple(thresholds)
        return self.active

    def record(self, br):
        uno = br.tw.uno
        if uno.manual_drive is not None and not uno.drive_locked:
            self.driving = True
            self.previous_xy = None
            self.phase = 'escape' if uno.front_blocked else 'slow' if self.slow else 'free'
            return
        xy = tuple(br.d.qpos[:2])
        if self.driving:
            self.driving = False
            self.trigger = dict(self.current, **self.info)
            self.trigger['automatic'] = uno.drive_locked
            self.previous_xy = xy
            self.last_mm = 0.
            self.quiet = 0.
        if self.previous_xy is not None:
            self.last_mm += 1000 * math.dist(xy, self.previous_xy)
            self.quiet = self.quiet + self.elapsed if math.hypot(*br.d.qvel[:2]) < .01 else 0.
            self.previous_xy = xy if self.quiet < .12 else None
        self.phase = 'brake' if self.previous_xy else 'hold' if uno.drive_locked else 'free'

    def status(self):
        # Во время выбега видны исходный прогноз и живое расстояние до цели.
        state = self.current.copy()
        if self.trigger and self.phase in ('brake', 'hold'):
            for key in ('threshold_mm', 'path_mm'):
                state[key] = self.trigger[key]
        state.update(phase=self.phase, mu=self.mu, delay_ms=round(self.delay * 1000),
                     last_mm=None if self.last_mm is None else round(self.last_mm, 1),
                     hold_pwm=round(self.hold_pwm, 5), trigger=self.trigger)
        state.update(self.info)
        return state
