"""Full graphical MuJoCo trials. Run with python tools/check_sonars.py."""
from pathlib import Path
import math
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from run_viewer import Sim
from twin.oval import in_bin
from twin.sonars import SCENES


class Route:
    """Evaluator only. Never give positions or clearances to the controller."""

    def __init__(self, br):
        self.br = br
        self.last = tuple(br.d.qpos[:2])
        self.length = 0.
        self.gap = math.inf
        self.time = None
        self.rear = [br.m.geom(name+'_geom').id for name in ('wheel_lr', 'wheel_rr')]
        self.half = br.course.h

    def sample(self, blocks):
        br = self.br
        xy = tuple(br.d.qpos[:2])
        self.length += math.dist(xy, self.last)
        self.last = xy
        # Separating axis along the shortest vector from wheel centre to
        # the box in plan. Project the *actual* tilted tyre cylinder onto
        # this axis. A positive gap is a lower bound on 3-D clearance.
        for i in self.rear:
            x, y, _ = br.d.geom_xpos[i]
            r, half_width, _ = br.m.geom_size[i]
            ux, uy = br.d.geom_xmat[i, 2], br.d.geom_xmat[i, 5]
            for bx, by, _ in blocks:
                dx = x-bx
                dy = y-by
                dx -= max(-self.half, min(self.half, dx))
                dy -= max(-self.half, min(self.half, dy))
                d = math.hypot(dx, dy)
                dot = abs(dx*ux + dy*uy)/d if d else 0.
                extent = half_width*dot + r*math.sqrt(max(0., 1-dot*dot))
                self.gap = min(self.gap, d-extent)

    def report(self):
        gap = f'{1000*self.gap:.1f} мм' if math.isfinite(self.gap) else 'нет блоков'
        print(f'  путь {self.length:.4f} м, время {self.time:.3f} с, '
              f'нижняя оценка зазора сзади {gap}', flush=True)


def trial(sim, preset):
    insert = preset == 'insert'
    # Rebuild the user's wall through editor commands. The evaluator knows
    # where we left the exit, the controller only receives its sensor data.
    cut = {'opening-right': (3, 7), 'opening-five': (1, 5), 'narrow': (1, 3)}
    rear = preset in ('rear', 'rear-mirror', 'rear-only')
    if preset == 'moving':
        # The mirrored second block is inserted only as the return starts.
        sim._apply(dict(cmd='course', preset='stagger'))
        first, second = sim.br.course.layout()['blocks'][:2]
        sim._apply(dict(cmd='course', layout={'blocks': [first]}, demo=True))
    elif rear or preset == 'sealed-post':
        sim._apply(dict(cmd='course', preset='trap' if preset == 'rear-only' else 'opening'))
        if preset != 'rear-only':
            # Block 1 moved with the mouse, from the 8788 snapshot (metres).
            sim._apply(dict(cmd='block', index=0, x=.00928643508694655, y=.42663311480623145))
        if preset != 'sealed-post':
            for i in (14, 18, 22, 26, 30, 34):
                sim._apply(dict(cmd='block', index=i, remove=True))
        if sim.br.course.status()['scene'] != 'custom':
            raise RuntimeError('Изменённая сцена не переключилась в редактор')
        if preset == 'rear-mirror':
            layout = sim.br.course.layout()
            layout['blocks'] = [[p[0], -p[1]] if p else None for p in layout['blocks']]
            sim._apply(dict(cmd='course', layout=layout, demo=True))
        else:
            sim._apply(dict(cmd='collect'))
    elif preset in cut:
        wall, width = cut[preset]
        sim._apply(dict(cmd='course', preset='trap'))
        mid = sim.br.m.nmocap // 8
        for j in range(mid-width//2, mid+width//2+1):
            sim._apply(dict(cmd='block', index=4*j+wall, remove=True))
        sim._apply(dict(cmd='course', layout=sim.br.course.layout(), demo=True))
    elif preset == 'late':
        sim._apply(dict(cmd='course', preset='front'))
        for _ in range(round(10/sim.br.mj_dt)):
            sim.step()
        if sim.br.k:
            raise RuntimeError('Сцена изменилась до старта')
        sim._apply(dict(cmd='collect'))
    else:
        sim._apply(dict(cmd='course', preset='clear' if insert else preset, demo=True))
    br, controller = sim.br, sim.collection
    expected = {'insert': 0, 'late': 0, 'front': 0, 'swap': 0, 'stagger': 0, 'moving': 0,
                'left': 1, 'right': 2}.get(preset)
    initial = br.d.mocap_pos.copy()
    blocks = {br.m.geom(f'block_{i}').id for i in range(br.m.nmocap)}
    seen = set()
    passed = False
    route = Route(br)
    visible = initial[initial[:, 2] > 0]
    exit_side = {'fork': -1, 'opening': 1, 'opening-five': 1, 'opening-right': -1}.get(preset)
    nav = controller.detour
    while controller.active and br.t < 64:
        if preset == 'moving' and nav.stage == 'return' and second is not None:
            sim._apply(dict(cmd='block', index=1, x=second[0], y=-second[1]))
            initial = br.d.mocap_pos.copy()
            visible = initial[initial[:, 2] > 0]
            second = None
            print(f'  добавлен второй блок на возврате в {br.t:.3f} с')
        if insert and br.t >= 2:
            if max(controller.wheels) <= 0:
                raise RuntimeError('Ровер не двигался перед постановкой блока')
            sim._apply(dict(cmd='block', ahead=True))
            initial = br.d.mocap_pos.copy()
            visible = initial[initial[:, 2] > 0]
            insert = False
        sim.step()
        if br.tw.uno.drive_locked:
            if (any(h.duty for h in br.tw.bridges)
                    or any(o['u'] or o['duty'] for o in br.tw.uno.out)):
                raise RuntimeError('Ненулевой ШИМ при заблокированном приводе')
        if route.time is None:
            route.sample(visible)
            if controller.pick or not controller.active:
                route.time = br.t
                route.report()
                if not math.isclose(route.length, br.course.travel):
                    raise RuntimeError('Расхождение с длиной пути на панели')
        if sim.command_error or br.d.warning.number.any():
            raise RuntimeError(sim.command_error or str(br.d.warning.number))
        if any(blocks.intersection(pair) for pair in br.d.contact.geom):
            raise RuntimeError('Контакт с блоком')
        if not (br.d.mocap_pos == initial).all():
            raise RuntimeError('Расстановка изменилась во время заезда')
        if nav.stage not in seen:
            seen.add(nav.stage)
            if nav.stage == 'look':
                print(f'  начало {br.t:.3f} с, Ц/Л/П {nav.last} мм', flush=True)
        # World coordinates are used by the evaluator only.
        if rear:
            passed |= br.d.qpos[0] < min(visible[:, 0]) - route.half - nav.rear
        if exit_side:
            passed |= exit_side * br.d.qpos[1] > max(abs(visible[:, 1])) + route.half + nav.rear
        if expected is not None and not insert and br.d.qpos[0] >= initial[0, 0]:
            side = -1 if preset in ('left', 'swap', 'stagger') else 1
            # Lateral separation of the chassis and the first block.
            passed |= side * (br.d.qpos[1] - initial[0, 1]) > nav.half_width + route.half
    if controller.transfer and controller.transfer.open_delay:
        print(f'  ожидание суставов перед разжимом, тактов {controller.transfer.open_delay}')
    if nav.last:
        print(f'  углы плана {nav.angle:.1f}° и {nav.in_angle:.1f}°')
    if route.gap <= 0 or br.course.contact:
        return False
    if preset in ('trap', 'narrow', 'sealed-post'):
        return ('rear_scan' in seen and nav.rear_checked and 'exit' not in seen
                and nav.attempts == 2 and nav.stage == 'help'
                and controller.wheels == (0, 0) and not controller.pick)
    if preset == 'moving' and not (second is None and nav.revised and 'restore' in seen):
        return False
    if preset == 'fork' and not (nav.options and nav.options[0] < nav.options[1]
                                 and 'rear_scan' in seen and 'exit' not in seen):
        return False
    if preset == 'stagger' and not (nav.keep > 0 and nav.side == -1):
        return False
    if preset == 'insert':
        if insert or controller.phase != 'Защитный стоп' or not br.tw.uno.drive_locked:
            return False
        for remove in (False, True):
            if remove:
                sim._apply(dict(cmd='block', index=0, remove=True))
            for _ in range(round(1/br.mj_dt)):
                sim.step()
                if (controller.active or controller.wheels != (0, 0)
                        or any(h.duty for h in br.tw.bridges)
                        or any(o['u'] or o['duty'] for o in br.tw.uno.out)
                        or sim.command_error or br.d.warning.number.any()):
                    return False
        return not br.course.contact and not br.tw.uno.front_blocked and br.tw.uno.drive_locked
    if preset == 'swap' and not ('retry' in seen and nav.attempts == 1 and nav.side == -1):
        return False
    if rear:
        if not (passed and nav.rear_checked and nav.rear_exit and
                {'rear_scan', 'exit', 'flank', 'return'} <= seen):
            return False
    elif exit_side:
        if not (passed and nav.wall and nav.side == exit_side and 'return' in seen):
            return False
        if preset == 'opening-five' and not nav.adjusted:
            return False
    elif expected is not None:
        if not (passed and 'return' in seen and nav.last.index(min(nav.last)) == expected):
            return False
    elif nav.count:
        return False
    return controller.inside and in_bin(br)


def main():
    presets = sys.argv[1:] or [p for p in SCENES if p != 'custom']
    sim = Sim(sonars=True)
    ok = 0
    try:
        for preset in presets:
            print(preset, flush=True)
            passed = trial(sim, preset)
            ok += int(passed)
            print(preset, 'OK' if passed else 'FAIL', sim.collection.phase, sim.collection.message, flush=True)
    finally:
        sim.collection.close()
    print(f'{ok}/{len(presets)}')
    return int(ok != len(presets))


if __name__ == '__main__':
    raise SystemExit(main())
