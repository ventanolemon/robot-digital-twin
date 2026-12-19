"""
arm_kinematics_ver_13.py — геометрия двухзвенной руки: прямая кинематика и подгонка параметров по замерам линейкой.

Комплекс 13_2: перенесено из версии Егора (planning/manipulation/arm_kinematics.py) без изменений в расчётах.

Рука (common/robot_common_ver_13.py): поворот основания — серво 360° БЕЗ датчика угла, поэтому рука работает только в
вертикальной плоскости вдоль оси робота; боковой промах убирает корпус (common/frames_ver_13.py: Frames).
Два сустава (нижний CH4, средний CH8) + захват (CH6), кисти нет.

Система координат руки (см): начало — вертикаль через ось плеча; r — вперёд, z — вверх от пола.
Углы: θ1 — звено 1 над горизонталью (0° — вперёд, + — вверх); θ2 — изгиб звена 2 относительно звена 1
(0° — рука прямая, + — вверх). Серво: q = q_zero + q_sign·θ. Нули и знаки НЕ угаданы — их находит fit_geometry()
(calib/manipulator/calibrate_arm_ver_13.py делает это интерактивно). Файл: calib/data/arm_geometry.json.
"""
import json
import math
import os
from dataclasses import asdict, dataclass

import numpy as np

from robot_common_ver_13 import CALIB_DATA as CALIB_DIR


class GeometryNotCalibrated(RuntimeError):
    pass


@dataclass
class ArmGeometry:
    """Все числа ниже — ЗАГЛУШКИ, пока calibrated=False. Замерьте на роботе (см. fit_geometry)."""
    l1: float = 12.0              # см, ось плеча → ось локтя
    l2: float = 14.0              # см, ось локтя → точка захвата (середина между сомкнутыми губками)
    shoulder_h: float = 8.0       # см, высота оси плеча над полом
    q1_zero: float = 90.0         # серво°, при котором звено 1 горизонтально вперёд
    q1_sign: int = 1              # +1: рост угла серво поднимает звено 1; −1: опускает
    q2_zero: float = 90.0         # серво°, при котором рука прямая (звено 2 — продолжение звена 1)
    q2_sign: int = 1              # +1: рост угла загибает звено 2 вверх
    calibrated: bool = False

    @staticmethod
    def load(path=None):
        path = path or os.path.join(CALIB_DIR, 'arm_geometry.json')
        if os.path.exists(path):
            with open(path, encoding='utf-8') as f:
                d = json.load(f)
            return ArmGeometry(**{k: d[k] for k in d if k in ArmGeometry.__dataclass_fields__})
        return ArmGeometry()

    def save(self, path=None):
        path = path or os.path.join(CALIB_DIR, 'arm_geometry.json')
        os.makedirs(os.path.dirname(path) or '.', exist_ok=True)
        with open(path, 'w', encoding='utf-8') as f:
            json.dump(asdict(self), f, ensure_ascii=False, indent=2)

    # --- прямая кинематика ---
    def thetas(self, q1, q2):
        return self.q1_sign * (q1 - self.q1_zero), self.q2_sign * (q2 - self.q2_zero)

    def fk(self, q1, q2):
        """(нижний°, средний°) → ((r, z) локтя, (r, z) точки захвата, φ — направление губок, °)."""
        t1, t2 = (math.radians(a) for a in self.thetas(q1, q2))
        ex, ez = self.l1 * math.cos(t1), self.shoulder_h + self.l1 * math.sin(t1)
        phi = t1 + t2
        return (ex, ez), (ex + self.l2 * math.cos(phi), ez + self.l2 * math.sin(phi)), math.degrees(phi)


def fit_geometry(samples, base=None, verbose=True):
    """samples — [(q1, q2, r_см, z_см)]: поза серво и ЗАМЕРЕННАЯ линейкой точка между сомкнутыми губками
    (r — вперёд от вертикали через ось плеча, z — высота над полом). Нужно ≥ 6 разных поз, лучше 8–10:
    рука вытянута, согнута, высоко, низко. Находит l1, l2, shoulder_h, q1_zero, q2_zero; знаки —
    перебором четырёх вариантов (берётся лучший). Возвращает ArmGeometry(calibrated=True) и остаток, см."""
    S = np.array(samples, float)
    if len(S) < 6:
        raise ValueError('Нужно хотя бы 6 замеров.')
    base = base or ArmGeometry()
    best = None
    for s1 in (1, -1):
        for s2 in (1, -1):
            for q1z0, q2z0 in ((90, 90), (0, 90), (90, 0), (45, 90), (90, 135), (135, 90)):
                p0 = np.array([base.l1, base.l2, base.shoulder_h, q1z0, q2z0], float)
                p, res = _lm(S, s1, s2, p0)
                if best is None or res < best[0]:
                    best = (res, p, s1, s2)
    res, p, s1, s2 = best
    g = ArmGeometry(l1=float(p[0]), l2=float(p[1]), shoulder_h=float(p[2]), q1_zero=float(p[3]), q1_sign=s1,
                    q2_zero=float(p[4]), q2_sign=s2, calibrated=True)
    if verbose:
        print(f'подгонка: l1={g.l1:.2f} l2={g.l2:.2f} h={g.shoulder_h:.2f} q1_0={g.q1_zero:.1f}({s1:+d}) '
              f'q2_0={g.q2_zero:.1f}({s2:+d})  средняя ошибка {res:.2f} см')
    return g, res


def _model(p, S, s1, s2):
    l1, l2, h, z1, z2 = p
    t1 = np.radians(s1 * (S[:, 0] - z1))
    ph = t1 + np.radians(s2 * (S[:, 1] - z2))
    return np.column_stack([l1 * np.cos(t1) + l2 * np.cos(ph), h + l1 * np.sin(t1) + l2 * np.sin(ph)])


def _lm(S, s1, s2, p0, iters=80):
    p, lam = p0.copy(), 1e-2
    target = S[:, 2:4]

    def cost(pp):
        e = (_model(pp, S, s1, s2) - target).ravel()
        return float(e @ e), e

    c, e = cost(p)
    for _ in range(iters):
        J = np.empty((len(e), 5))
        for j in range(5):
            dp = np.zeros(5)
            dp[j] = 1e-4
            J[:, j] = ((_model(p + dp, S, s1, s2) - target).ravel() - e) / 1e-4
        A, b = J.T @ J, J.T @ e
        for _ in range(8):
            try:
                step = np.linalg.solve(A + lam * np.eye(5), -b)
            except np.linalg.LinAlgError:
                lam *= 10
                continue
            c2, e2 = cost(p + step)
            if c2 < c:
                p, c, e, lam = p + step, c2, e2, max(lam / 3, 1e-9)
                break
            lam *= 4
        else:
            break
    return p, math.sqrt(c / len(S))
