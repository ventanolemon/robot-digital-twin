"""Search by camera and sonar. World coordinates are used only for scoring."""
import argparse
import json
import math
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from run_viewer import Sim

CASES = dict(start=(.34, .0214), left=(.12,.72), behind=(-.4,.68), far=(1.2,0), empty=None)


def run(name):
    truth = CASES[name]
    objects = [dict(kind='flex', x=truth[0], y=truth[1])] if truth else []
    s = Sim(stand='blocks' if name == 'start' else 'empty', objects=objects)
    b = s.br
    wall_ids = {b.m.geom(f'perimeter_{i}').id for i in range(4)}
    phases = []
    contact = False
    try:
        s._apply(dict(cmd='explore'))
        nav = s.explorer
        while b.t < 12 and nav.active:
            s.step()
            contact |= any(i in wall_ids for i in b.d.contact.geom.flat)
            if not phases or phases[-1] != nav.phase:
                phases.append(nav.phase)
            if s.command_error:
                raise RuntimeError(s.command_error)
            if not truth and math.hypot(*b.d.qpos[:2]) > .22 and nav.phase == 'К границе карты':
                # A manual frame preempts the mission even away from an obstacle.
                s._apply(dict(cmd='drive', vl=0., vr=0.))
                break
        decision = b.t
        assert not nav.active, (name, phases)
        assert not s.manual['vl'] and not s.manual['vr']
        if truth:
            assert nav.target and nav.phase == 'ЦО найден', (name, phases)
            error = math.dist(nav.target, truth)
            assert error < .13, error
        else:
            assert not nav.target and 'К границе карты' in phases
            error = None
        for _ in range(round(.6/b.mj_dt)):
            s.step()
            contact |= any(i in wall_ids for i in b.d.contact.geom.flat)
        assert not b.d.warning.number.any() and b.course.contact is None and not contact
        assert math.hypot(*b.d.qvel[:2]) < .01
        return dict(case=name, ring_m=truth, target_m=nav.target, decision_s=round(decision,3),
                    error_mm=round(1000*error,1) if truth else None, coverage_m2=nav.status()['coverage'],
                    pose_error_mm=round(math.dist(nav.pose[:2], b.d.qpos[:2])*1000,1),
                    travel_m=round(b.course.travel,3), contact=False, phases=phases)
    finally:
        if s.monitor:
            s.monitor.close()


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--out', type=Path, default=ROOT/'out/grip/navigation.json')
    args = ap.parse_args()
    results = []
    for name in CASES:
        row = run(name)
        print(row, flush=True)
        results.append(row)
    args.out.parent.mkdir(exist_ok=True, parents=True)
    args.out.write_text(json.dumps(results, ensure_ascii=False, indent=2)+'\n',encoding='utf8')


if __name__ == '__main__':
    main()
