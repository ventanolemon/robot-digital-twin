"""Save MuJoCo demos and the three matched corrugation trials, including misses."""

import argparse
import gzip
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
import run_near_pick
import run_vision_grasp
from twin.collection import Collection, Recording, build_scene, place_on_floor
from twin.corrugation import EXPERIMENTS, STIFFNESS, dimensions

OUT = ROOT / 'viewer' / 'replays'


def record(name):
    sample = Recording()
    frames = sample.frames
    if name == 'oval' or name in EXPERIMENTS:
        flex = name in EXPERIMENTS
        stiffness = EXPERIMENTS.get(name, 'medium')
        br = build_scene(oval=True, flex=flex, stiffness=stiffness)
        run = Collection(br)
        try:
            place_on_floor(br, *((0.201, 0.0214) if flex else (-0.38, 0.19)))
            run.restart()
            while run.active:
                run.tick({'vl': 0, 'vr': 0})
                if not run.frozen:
                    br.step()
            if not run.inside and not flex:
                raise RuntimeError(run.phase + ' ' + run.message)
            sample = run.recording
            frames = sample.frames
            result = {'held': bool(run.verify >= 12 and run.holding), 'inside_reservoir': bool(run.inside)}
            title = 'Поиск и укладка красного овала'
            if flex:
                title = 'Упругая гофра'
                result.update(
                    delivered=bool(run.inside),
                    phase=run.phase,
                    stiffness=stiffness,
                    springs=STIFFNESS[stiffness],
                    final=dimensions(br),
                )
        finally:
            run.close()
    elif name == 'near':
        result = run_near_pick.run(record=sample)
        title = 'Захват с места · 6 см'
    else:
        spot = run_vision_grasp.SPOTS[int(name)]
        result = run_vision_grasp.run_spot(spot, 150, tol_x=0.006, record=sample)
        title = f'Подъезд · {spot[0]} см' + (f' · {spot[1]:+d} см сбоку' if spot[1] else ' · прямо')
    if not result.get('held') and name not in EXPERIMENTS:
        raise RuntimeError(f'{name}: {result}')
    data = {'title': title, 'dt': sample.dt, 'frames': frames, 'result': result}
    OUT.mkdir(exist_ok=True)
    (OUT / f'{name}.json.gz').write_bytes(
        gzip.compress(
            json.dumps(data, ensure_ascii=False, separators=(',', ':'), allow_nan=False).encode(), mtime=0
        )
    )
    print(title, len(frames), 'кадров', flush=True)


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('names', nargs='*', default=['near', '0', '1', '2', 'oval', *EXPERIMENTS])
    for name in p.parse_args().names:
        record(name)
