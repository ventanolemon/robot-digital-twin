# -*- coding: utf-8 -*-
"""Экспорт усреднённой модели в SPICE (для проверки в TINA-TI).

Модель линейная при фиксированном заполнении ШИМ: мост — источник ЭДС с
последовательным сопротивлением и зависимым источником тока шины, двигатель —
R, L, противо-ЭДС (E) и «механический» конденсатор (момент инерции) с резистором
(трение). Сопротивление качению не учитывается (tau_roll = 0), поэтому ожидаемые
значения из движка считаются тоже без него. Падение на диодах в фазе выключения
при D = 1 отсутствует; при D < 1 берётся постоянное падение (режим двигателя, i > 0).
"""
import csv
import os
from .twin import Twin


def build_netlist(model, variant='v6', duty=(1.0, 1.0), forward=(True, False), soc=0.5, vbus_op=11.0):
    P = lambda n: model['params'][n]['v']
    devs = set(model['variants'][variant]['devices'])
    L = []
    add = L.append
    add('* Цифровой двойник робота — вариант %s — усреднённая модель' % variant)
    add('* ШИМ: D_L = %.2f, D_R = %.2f; SOC = %.2f; сопротивление качению не учитывается' % (duty[0], duty[1], soc))
    add('* Правый борт включён с обратным знаком (INVERT_R: моторы установлены зеркально)')
    add('* Ожидаемые значения из движка: см. файл checks.csv рядом с этим netlist')
    ocv = 3.0 * (3.72 if abs(soc - 0.5) < 1e-9 else 3.0 + 1.2 * soc)
    add('Vbat_oc vbus bneg %.6g' % ocv)
    add('Rbat_int vbus bneg %.6g' % P('battery.r_int'))
    add('Rbms bneg 0 %.6g' % P('bms.r_on'))
    n_vmot = 'vbus'
    if 'fuse_mot' in devs:
        add('Rfuse vbus vmot_f %.6g' % P('fuse.r'))
        add('Rsw vmot_f vmot_sw %.6g' % P('switch.r_on'))
        n_vmot = 'vmot_sw'
    g_buck = P('buck.v_out') / (P('buck.eta') * vbus_op)
    lines = [('buck', 'v5v1')]
    if 'buck_servo' in devs:
        lines = [('buck', 'v5v1_ctrl'), ('buck_servo', 'v5v1_servo'), ('buck_sens', 'v5v1_sens')]
    for name, net in lines:
        add('V%s_out %s_x 0 %.6g' % (name, name, P('buck.v_out')))
        add('R%s_out %s_x %s %.6g' % (name, name, net, P('buck.r_out')))
        add('F%s_in vbus 0 V%s_out %.6g' % (name, name, -g_buck))
    add('Ibuck_q vbus 0 %.6g' % P('buck.i_q'))
    pi_net = lines[0][1]
    add('Rpi_in %s pi5 %.6g' % (pi_net, P('pi.r_in')))
    add('Ipi pi5 0 %.6g' % P('pi.i_typ'))
    add('Iweb pi5 0 %.6g' % P('webcam.i'))
    add('Irx pi5 0 %.6g' % P('rx.i'))
    add('Rusb pi5 usb1 %.6g' % P('usb.cable_r'))
    add('Rpf usb1 v5vu %.6g' % P('uno.polyfuse_r'))
    add('Iuno v5vu 0 %.6g' % P('uno.i'))
    enc_net = 'v5vu' if variant == 'v6' else lines[2][1]
    for k in range(4):
        add('Ienc%d %s 0 %.6g' % (k, enc_net, P('encoder.i')))
    sens_net = pi_net if variant == 'v6' else lines[2][1]
    add('Ipca %s 0 %.6g' % (sens_net, P('pca9685.i_logic')))
    add('Impu %s 0 %.6g' % (sens_net, P('mpu6050.i')))
    servo_net = pi_net if variant == 'v6' else lines[1][1]
    for k in range(4):
        add('Isv%d %s 0 %.6g' % (k, servo_net, P('servo.i_idle')))
    add('Resr_vplus %s vplus_c %.6g' % (servo_net, P('cap.esr')))
    add('Cvplus vplus_c 0 %.6g' % P('cap.pca_vplus'))
    if 'ads1115' in devs:
        add('Iadc %s 0 %.6g' % (sens_net, P('ads1115.i')))
        for k in range(4):
            add('Rpot%d %s 0 %.6g' % (k, sens_net, P('pot.r')))
    j_extra = (P('chassis.mass') / 4.0) * (P('wheel.d') / 2.0) ** 2 / P('motor.gear') ** 2
    j = P('motor.j') + j_extra
    rb = 1.0 / P('motor.b')
    for ch, (net_p, net_n, names) in enumerate((('m1p', 'm1n', ('mlf', 'mlr')), ('m2p', 'm2n', ('mrf', 'mrr')))):
        d = duty[ch]
        s = 1.0 if forward[ch] else -1.0
        off = -s * 2.0 * d * P('hbridge.v_ce0') - 2.0 * (1.0 - d) * P('hbridge.v_f')
        r_th = 2.0 * d * P('hbridge.r_ce') + (1.0 - d) * 0.05
        tag = 'm%d' % (ch + 1)
        add('E%s %s_x %s vbus 0 %.6g' % (tag, tag, net_n, s * d))
        add('Vsense_%s %s_x %s_x1 0' % (tag, tag, tag))
        add('Voff_%s %s_x2 %s_x1 %.6g' % (tag, tag, tag, off))
        add('Rth_%s %s_x2 %s %.6g' % (tag, tag, net_p, r_th))
        add('F%s %s 0 Vsense_%s %.6g' % (tag, n_vmot, tag, -s))
        for m in names:
            add('Vs_%s %s %s_0 0' % (m, net_p, m))
            add('R%s %s_0 %s_1 %.6g' % (m, m, m, P('motor.r')))
            add('L%s %s_1 %s_2 %.6g' % (m, m, m, P('motor.l')))
            add('Eemf_%s %s_2 %s w_%s 0 %.6g' % (m, m, net_n, m, P('motor.k_e')))
            add('Fmech_%s 0 w_%s Vs_%s %.6g' % (m, m, m, P('motor.k_e')))
            add('Cj_%s w_%s 0 %.6g' % (m, m, j))
            add('Rb_%s w_%s 0 %.6g' % (m, m, rb))
    add('.options reltol=1e-5 abstol=1e-9 vntol=1e-7')
    add('.op')
    add('.tran 0.5m 1.0 uic')
    for m in ('mlf', 'mlr', 'mrf', 'mrr'):
        add('.ic v(w_%s)=0' % m)
    add('.ic v(vplus_c)=%.6g' % P('buck.v_out'))
    add('.end')
    return '\n'.join(L) + '\n'


def expected_values(model, variant='v6', duty=(1.0, 1.0), forward=(True, False), soc=0.5):
    """Установившийся режим и пуск из покоя в собственном движке при тех же параметрах."""
    tw = Twin(model, variant, dt=0.0005, soc0=soc)
    for m in tw.motors.values():
        m.tau_roll = 0.0
    tw.force_bridge = [(duty[0], forward[0]), (duty[1], forward[1])]
    rows = []
    times = (0.01, 0.05, 0.1, 0.2, 0.5, 3.0)
    k = 0
    while tw.t < times[-1] - 1e-9:
        tw.step()
        if k < len(times) and tw.t >= times[k] - 1e-9:
            rows.append({
                't': round(tw.t, 4), 'V(vbus)': tw.c.v(tw.n_vbus), 'V(v5v1)': tw.c.v(tw.bucks[0].line),
                'V(pi5)': tw.c.v('PI_5V'), 'V(v5vu)': tw.c.v(tw.n_5vu),
                'I(Vbat_oc)': -tw.battery.i_dis, 'I(Em1)': -tw.bridges[0].i_out, 'I(Em2)': -tw.bridges[1].i_out,
                'V(w_mlf)': tw.motors['mlf'].omega, 'V(w_mrf)': tw.motors['mrf'].omega,
                'v_mlf': tw.motors['mlf'].wheel_speed, 'v_mrf': tw.motors['mrf'].wheel_speed,
            })
            k += 1
    return rows


def export(model, out_dir, variant='v6', duty=(1.0, 1.0), forward=(True, False), soc=0.5):
    os.makedirs(out_dir, exist_ok=True)
    rows = expected_values(model, variant, duty, forward, soc)
    net = build_netlist(model, variant, duty, forward, soc, vbus_op=rows[-1]['V(vbus)'])
    base = os.path.join(out_dir, 'robot_%s_D%02d' % (variant, int(round(duty[0] * 100))))
    with open(base + '.cir', 'w', encoding='utf-8') as f:
        f.write(net)
    with open(base + '_checks.csv', 'w', newline='', encoding='utf-8') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        for r in rows:
            w.writerow({k: ('%.6g' % v) for k, v in r.items()})
    return base + '.cir', rows
