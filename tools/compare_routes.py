"""Matched trials for the virtual HC-SR04 course. JSON Lines on stdout."""
import argparse
import json
import math
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from tools.check_sonars import Route
from run_viewer import Sim
from twin.oval import in_bin
from twin.sonars import SIDE


def layouts(sim):
    """Arrange existing course parts. Numbers of cubes are exercise choices."""
    def scene(preset):
        sim._apply(dict(cmd='course', preset=preset))
        return sim.br.course.layout()['blocks']

    wall = scene('trap')
    mid = SIDE // 2

    def cut(left, right, rear=False, post=False):
        blocks = wall.copy()
        for j in range(SIDE):
            for side, width in ((1, left), (3, right)):
                if 2*abs(j-mid) < width:
                    blocks[4*j+side] = None
        if rear:
            for i in (14, 18, 22, 26, 30, 34):
                blocks[i] = None
        if post:
            # Same dragged block as the rear test in check_sonars.py.
            blocks[0] = [.00928643508694655, .42663311480623145]
        return blocks

    def mirror(blocks):
        return [[p[0], -p[1]] if p else None for p in blocks]

    x, y = scene('swap')[1]
    d = 2*sim.br.course.h
    elbow = [[x, 0], [x, y], [x+d, y]]
    stagger = [[x, 0], [x+y, 2*d]]
    fork = cut(7, 7, rear=True, post=True)
    return {
        'equal': cut(7, 7),
        'small-left': cut(5, 7),
        'small-right': cut(7, 5),
        'rear-right': fork,
        'rear-left': mirror(fork),
        'post': cut(7, 7, post=True),
        'elbow-left': elbow,
        'elbow-right': mirror(elbow),
        'stagger-left': stagger,
        'stagger-right': mirror(stagger),
    }


def run(sim, blocks, alternate):
    sim._apply(dict(cmd='course', layout={'blocks': blocks}, demo=True))
    br, control = sim.br, sim.collection
    nav = control.detour
    if alternate:
        # Intervene once, after the real packet has been processed. Preserve
        # all later decisions, safety checks and camera/arm computations.
        original = nav.plan

        def opposite_first():
            del nav.plan
            nav.side *= -1
            original()

        nav.plan = opposite_first

    route = Route(br)
    initial = br.d.mocap_pos.copy()
    visible = initial[initial[:, 2] > 0]
    events, path = [], []
    previous = None
    first = None
    packet = None
    pick = None
    while control.active:
        tick = br.k == control.next_tick
        sim.step()
        if sim.command_error or br.d.warning.number.any():
            raise RuntimeError(sim.command_error or str(br.d.warning.number))
        if not (initial == br.d.mocap_pos).all():
            raise RuntimeError('Blocks moved during the trial')
        if pick is None:
            route.sample(visible)
            if tick:
                path.append([round(float(v), 5) for v in br.d.qpos[:2]])
            if control.pick:
                pick = br.t
        if nav.last and first is None:
            first, packet = nav.side, nav.last
        if nav.stage != previous:
            events.append((round(br.t, 3), nav.stage, nav.side))
            previous = nav.stage
    if not math.isclose(route.length, br.course.travel) and pick is None:
        raise RuntimeError('Path length does not match the course')
    inside = bool(control.inside and in_bin(br))
    return dict(options=nav.options, revised=nav.revised, first=first, packet=packet, events=events, path=path,
                length=round(route.length, 5), until=round(pick or br.t, 3),
                total=round(br.t, 3), rear_mm=round(route.gap*1000, 2),
                contact=br.course.contact, pickup=pick is not None, inside=inside,
                phase=control.phase, message=control.message)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('cases', nargs='*')
    parser.add_argument('--mode', choices=['auto', 'other', 'both'], default='both')
    args = parser.parse_args()
    sim = Sim(sonars=True)
    try:
        cases = layouts(sim)
        for name in args.cases or cases:
            blocks = cases[name]
            for mode in (['auto', 'other'] if args.mode == 'both' else [args.mode]):
                result = run(sim, blocks, mode == 'other')
                print(json.dumps(dict(case=name, mode=mode, blocks=blocks, **result),
                                 ensure_ascii=False, allow_nan=False), flush=True)
    finally:
        sim.collection.close()


if __name__ == '__main__':
    main()
