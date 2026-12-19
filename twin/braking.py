"""Прогноз остановки на ручных стендах. Внутри расчёта единицы СИ."""
import math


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
        self.mu, self.terrain = mu, terrain
        self.active = CLEARANCE_MM
        self.k = br.k
        self.hold_pwm = 0.
        # За вершиной может начаться спуск. На наиболее крутой рампе
        # отводим на замедление одну колёсную базу, включая плоскую вершину.
        axles = [wheel['pos'][0] for wheel in br.geo['wheels']]
        crest_decel = max(.25, 9.81 * (.85 * mu - .115 / .72))
        self.crest_speed = math.sqrt(2 * crest_decel * (max(axles) - min(axles))) if terrain else math.inf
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

    def command(self, vl, vr):
        self.slow = False
        if vl + vr <= 0:
            return vl, vr
        # Снижаем скорость заранее. Сохраняем кривизну дуги, а на малой
        # скорости оставляем возможность подъехать до границы защиты.
        comfortable = min(.95, .32 * self.mu * 9.81)
        speed = min(self.crest_speed, math.sqrt(.20**2 + 2 * comfortable * self.room))
        cap = speed / self.v_max * 100
        scale = min(1., cap / max(abs(vl), abs(vr)))
        self.slow = scale < 1.
        return vl * scale, vr * scale

    def limits(self, br, mm):
        d = br.d
        rotation = d.body('chassis').xmat.reshape(3, 3)
        # В симуляторе измеряем скорость корпуса, в том числе при юзе.
        # Угловая скорость свободного сустава MuJoCo задана в осях корпуса.
        v = float(d.qvel[:3] @ rotation[:, 0])
        yaw = float(d.qvel[5])
        # Перемещение кубиков обновляет эхо и в паузе. Не интегрируем
        # наклон, удержание и время покоя повторно на одном шаге.
        self.elapsed = (br.k - self.k) * br.mj_dt
        self.k = br.k
        self.grade += (float(-rotation[2, 0]) - self.grade) * self.elapsed / .10
        # При почти нулевой противо-ЭДС на спуске остаётся скатывание.
        # ПИ-регулятор нулевой скорости может создать только момент назад.
        # Ограничение 12% оставляет большую часть периода под замыкание.
        if (self.terrain and br.tw.uno.braking and self.grade > .025 and abs(v) < .09
                and br.tw.uno.manual_drive is None):
            self.hold_integral = min(.12, max(0., self.hold_integral + 8 * v * self.elapsed))
            self.hold_pwm = -min(.12, max(0., self.hold_integral + .8 * v))
        else:
            self.hold_integral = self.hold_pwm = 0.
        br.tw.hill_hold = self.hold_pwm
        # Продольная скорость центра и двух внешних краёв бампера.
        speeds = (v, v - .112 * yaw, v + .112 * yaw)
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
            self.trigger = self.current.copy()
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
        return state
