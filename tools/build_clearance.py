"""STL со свободным ходом пружин, двигателей и осей. Исходные обмеры сохранены."""
from build_fittings import M, read, save, block, cyl


def plate():
    part = read('lower_plate')
    for x in (-105, 105):
        for sign in (-1, 1):
            # Боковая выборка выходит в существующее окно. Между краем
            # выборки и отверстиями M3 с шагом 19 мм остаётся перемычка.
            slot = block(x, sign * 23, -1, 14.4, 12, 4)
            part -= slot
    save('lower_plate_clearance', part)


def arm():
    part = read('suspension_arm')
    # Перепад между центром станции и осью вала 1 мм. В противоположных
    # углах одинаковая вилка ставится в зеркальном положении.
    def bore_y(radius, y0, y1):
        return M.batch_hull([cyl(0, 0, 0, 2*radius, y1-y0, 64)
                             .rotate((-90, 0, 0)).translate((x, y0, -12))
                             for x in (-1, 1)])
    part -= bore_y(12.7, 6.7, 57.3)  # корпус и крышка редуктора
    part -= bore_y(11.3, 4.7, 7.1)  # плата Холла
    part -= bore_y(6.4, 2.5, 5.1)   # магнит энкодера
    part -= bore_y(3.9, 57, 61)     # выходной вал
    for y, z, r in [(0, 0, 2.1), (56, 10, 1.65)]:
        part -= cyl(0, 0, 0, 2*r, 40, 48).rotate((0,90,0)).translate((-20, y, z))
    # Фаска в окне нижней проушины при полностью разжатом амортизаторе.
    part -= block(0, 56, 4.7, 6.5, 8, 10)
    save('suspension_arm_clearance', part)


if __name__ == '__main__':
    plate()
    arm()
