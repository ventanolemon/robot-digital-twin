"""Контрпример для первого импульса. Только MuJoCo, без USB и сети."""
import csv
import json
import runpy
import tempfile
from pathlib import Path
from unittest.mock import patch

from run_mv_twin import BAND, ROOT, PANEL, Robot, Jog, Profile, acquire, sim, stable, current

OUT=ROOT/'out/start_check'


def experiment(delta):
    profile=Profile.load(json.loads((ROOT/'out/servo_rehearsal/nominal/profile_sim.json').read_bytes()),
                         simulation=True)
    with tempfile.TemporaryDirectory() as tmp, patch.object(
            sim.protocol.Link,'open_real',side_effect=AssertionError('USB запрещён')):
        rig=Robot(Path(tmp),start=profile.start)
        a,b,c=profile.start
        raw=stable(rig.fixture((a,b+delta,c),4))
        # Две сборки имеют разные нули. Совмещаем показания с одним и тем же
        # виртуальным профилем. Геометрия и отклик на движение не подменяются.
        offsets=[v-u for v,u in zip(profile.hold,raw)]
        sample=rig.port.measure
        def measure():
            for i,offset in enumerate(offsets,1):
                rig.br.tw.adc.vin[i]+=offset/1000
            sample()
        rig.port.measure=measure
        scans=acquire(rig.link,rig.fb,rig.advance)
        initial=stable(scans)
        assert max(abs(a-b) for a,b in zip(initial,profile.hold))<=1
        ui=runpy.run_path(str(PANEL))['Active'](Jog(rig.link,rig.fb,profile,scans))
        start=rig.br.t
        elbow=rig.br.tw.servos[2]
        angle=elbow.angle
        trace=[]
        reason=None
        count=None
        for _ in range(50):
            rig.poll()
            mv=current(rig.fb,rig.br.t)[0]
            if reason is None:
                try:
                    ui.tick()
                except ValueError as e:
                    reason=str(e)
                    assert 'CH8' in reason or 'вне измеренной стартовой позы' in reason
                    assert abs(mv[1]-initial[1])>BAND and rig.port.commands>0
                    count=rig.port.commands
            trace.append(dict(s=round(rig.br.t-start,3),elbow_deg=round(elbow.angle-angle,3),
                               mv8=mv[1],packets=rig.port.commands,stopped=reason is not None))
        assert rig.port.commands and all(r['packets']==count for r in trace if r['stopped'])
        assert not any(w.number for w in rig.br.d.warning)
        assert not rig.link.pwm_l and not rig.link.pwm_r
        stop=next((r for r in trace if r['stopped']),None)
        max_mv=max(abs(r['mv8']-initial[1]) for r in trace)
        assert (not delta and not reason and max_mv<=BAND) or (delta and reason and max_mv>BAND)
        with (OUT/f'twin_{delta}.csv').open('w',encoding='utf8',newline='') as f:
            w=csv.DictWriter(f,fieldnames=trace[0].keys())
            w.writeheader()
            w.writerows(trace)
        return dict(source='simulation_only',setup_delta_q=delta,initial_mv=initial,offsets_mv=offsets,
                    stop=stop,reason=reason,last=trace[-1],max_mv8_change=max_mv)


if __name__=='__main__':
    if not __debug__:
        raise SystemExit('Требуется Python без -O')
    OUT.mkdir(exist_ok=True,parents=True)
    results=[experiment(d) for d in (0,4)]
    assert results[0]['initial_mv']==results[1]['initial_mv']
    text=json.dumps(results,ensure_ascii=False,indent=2)
    (OUT/'twin.json').write_text(text,encoding='utf8')
    print(text)
