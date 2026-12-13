# -*- coding: utf-8 -*-
"""Движок электрической цепи: метод узловых потенциалов (MNA).

Вектор неизвестных x: потенциалы узлов (узел 0 — земля, в x не входит)
и токи ветвей источников напряжения. Каждый элемент сам формирует свою
часть матрицы и правой части на шаге dt (схему замещения) и обновляет
состояние после решения. Нелинейности (диоды, ограничение тока) берутся
с предыдущего шага — при dt << характерного времени это устойчиво.
"""
import math
import numpy as np


def stamp_g(A, n1, n2, g):
    """Проводимость g между узлами n1 и n2."""
    if n1:
        A[n1 - 1, n1 - 1] += g
    if n2:
        A[n2 - 1, n2 - 1] += g
    if n1 and n2:
        A[n1 - 1, n2 - 1] -= g
        A[n2 - 1, n1 - 1] -= g


def stamp_i(b, n1, n2, i):
    """Источник тока: ток i течёт от n1 к n2 внутри элемента."""
    if n1:
        b[n1 - 1] -= i
    if n2:
        b[n2 - 1] += i


def stamp_v(A, b, n1, n2, k, v):
    """Источник напряжения: v(n1) - v(n2) = v; ток ветви k течёт от n1 к n2 внутри источника."""
    if n1:
        A[n1 - 1, k] += 1.0
        A[k, n1 - 1] += 1.0
    if n2:
        A[n2 - 1, k] -= 1.0
        A[k, n2 - 1] -= 1.0
    b[k] += v


def stamp_vcvs(A, b, n1, n2, k, c1, c2, mu, offset=0.0):
    """Источник напряжения, управляемый напряжением:
    v(n1) - v(n2) = mu * (v(c1) - v(c2)) + offset."""
    if n1:
        A[n1 - 1, k] += 1.0
        A[k, n1 - 1] += 1.0
    if n2:
        A[n2 - 1, k] -= 1.0
        A[k, n2 - 1] -= 1.0
    if c1:
        A[k, c1 - 1] -= mu
    if c2:
        A[k, c2 - 1] += mu
    b[k] += offset


def stamp_cccs(A, n1, n2, k, gain):
    """Источник тока, управляемый током ветви k: ток gain * i_k течёт от n1 к n2."""
    if n1:
        A[n1 - 1, k] += gain
    if n2:
        A[n2 - 1, k] -= gain


class Element:
    n_branches = 0

    def __init__(self, name):
        self.name = name
        self.c = None
        self._jo = []

    def bind(self, circuit):
        self.c = circuit
        self._jo = list(range(circuit.n_branches, circuit.n_branches + self.n_branches))
        circuit.n_branches += self.n_branches

    @property
    def j(self):
        """Индексы ветвей в векторе неизвестных (пересчитываются при добавлении узлов)."""
        base = len(self.c.node_ids) - 1
        return [base + o for o in self._jo]

    def stamp(self, A, b, x, dt):
        pass

    def update(self, x, dt):
        pass

    def branch_current(self, k=0):
        return float(self.c.x[self.j[k]])


class Circuit:
    def __init__(self):
        self.node_ids = {'0': 0}
        self.elements = []
        self.n_branches = 0
        self.x = None

    def node(self, name):
        if name not in self.node_ids:
            self.node_ids[name] = len(self.node_ids)
        return self.node_ids[name]

    def add(self, element):
        element.bind(self)
        self.elements.append(element)
        return element

    def size(self):
        return len(self.node_ids) - 1 + self.n_branches

    def solve(self, dt=None, max_iter=8, tol=1e-7):
        """Решить цепь на шаге dt (dt=None — режим постоянного тока).

        Нелинейные элементы (ограничение тока, диоды) линеаризуются по текущему
        приближению x; итерации Ньютона повторяются до сходимости.
        """
        n = self.size()
        x = self.x if self.x is not None else np.zeros(n)
        for _ in range(max_iter):
            A = np.zeros((n, n))
            b = np.zeros(n)
            for el in self.elements:
                el.stamp(A, b, x, dt)
            x_new = np.linalg.solve(A, b)
            if np.max(np.abs(x_new - x)) <= tol * (1.0 + np.max(np.abs(x_new))):
                x = x_new
                break
            x = x_new
        for el in self.elements:
            el.update(x, dt)
        self.x = x
        return x

    def v(self, node, x=None):
        """Потенциал узла (по имени или индексу)."""
        i = node if isinstance(node, int) else self.node_ids[node]
        if i == 0:
            return 0.0
        return float((self.x if x is None else x)[i - 1])


class Resistor(Element):
    def __init__(self, name, n1, n2, r):
        super().__init__(name)
        self.n1, self.n2, self.r = n1, n2, r

    def stamp(self, A, b, x, dt):
        stamp_g(A, self.n1, self.n2, 1.0 / self.r)


class VarResistor(Resistor):
    """Резистор с изменяемым сопротивлением (ключи, предохранители)."""


class VSource(Element):
    n_branches = 1

    def __init__(self, name, n1, n2, v):
        super().__init__(name)
        self.n1, self.n2, self.v = n1, n2, v

    def stamp(self, A, b, x, dt):
        stamp_v(A, b, self.n1, self.n2, self.j[0], self.v)


class ISource(Element):
    """Источник тока; ток задаётся полем i0 (может меняться каждый шаг)."""

    def __init__(self, name, n1, n2, i):
        super().__init__(name)
        self.n1, self.n2, self.i0 = n1, n2, i

    def stamp(self, A, b, x, dt):
        stamp_i(b, self.n1, self.n2, self.i0)


class Capacitor(Element):
    """Конденсатор с последовательным ESR: обратный Эйлер (L-устойчиво, без «звона» при dt >> RC)."""

    def __init__(self, name, n1, n2, c, esr=0.0, v0=0.0):
        super().__init__(name)
        self.na, self.n2, self.cap, self.esr = n1, n2, c, esr
        self.v_prev, self.i_prev, self.first = v0, 0.0, True

    def bind(self, circuit):
        super().bind(circuit)
        self.nx = circuit.node(self.name + '.x') if self.esr > 0 else self.na

    def stamp(self, A, b, x, dt):
        if self.esr > 0:
            stamp_g(A, self.na, self.nx, 1.0 / self.esr)
        if dt is None:
            return
        g, i0 = self._companion(dt)
        stamp_g(A, self.nx, self.n2, g)
        stamp_i(b, self.nx, self.n2, -i0)

    def _companion(self, dt):
        return self.cap / dt, self.cap * self.v_prev / dt

    def update(self, x, dt):
        if dt is None:
            return
        g, i0 = self._companion(dt)
        vc = self.c.v(self.nx, x) - self.c.v(self.n2, x)
        self.i_prev = g * vc - i0
        self.v_prev = vc
        self.first = False



class RLBackEMF(Element):
    """Ветвь R–L с противо-ЭДС. Точная схема замещения на шаге (экспоненциальный
    интегратор): i(t+dt) = G_eq*(v - E) + i_prev*exp(-dt*R/L), G_eq = (1 - exp(-dt*R/L))/R.
    Содержит амперметр — нулевой источник напряжения, ток которого доступен как current."""

    n_branches = 1

    def __init__(self, name, n1, n2, r, l, emf):
        super().__init__(name)
        self.na, self.n2, self.r, self.l, self.emf = n1, n2, r, l, emf
        self.i_prev = 0.0

    def bind(self, circuit):
        super().bind(circuit)
        self.nx = circuit.node(self.name + '.x')

    def stamp(self, A, b, x, dt):
        if dt is None or self.l <= 0:
            g, k = 1.0 / self.r, 0.0
        else:
            k = math.exp(-dt * self.r / self.l)
            g = (1.0 - k) / self.r
        stamp_v(A, b, self.na, self.nx, self.j[0], 0.0)
        stamp_g(A, self.nx, self.n2, g)
        stamp_i(b, self.nx, self.n2, k * self.i_prev - g * self.emf())

    def update(self, x, dt):
        self.i_prev = float(x[self.j[0]])

    @property
    def current(self):
        return self.i_prev
