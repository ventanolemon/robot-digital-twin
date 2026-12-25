"""Замкнутый захват 1010 в MuJoCo. Вбросы только в копии отсчётов виртуального АЦП."""
from run_mv_twin import ROOT, Robot, sim, Replay, PANEL, Profile, acquire, jaw_contacts, stable
from pathlib import Path
from unittest.mock import patch
import runpy
import tempfile
import json
import csv
import sys

def trial(folder,case):
    with tempfile.TemporaryDirectory() as tmp,patch.object(sim.protocol.Link,'open_real',side_effect=AssertionError):
        rig=Robot(Path(tmp),ring=(60,39.5 if case=='offset' else 35.5),start=(157,97,104),limit=(163,97,90))
        p=Profile.load(dict(version=1,source='simulation_only',channels=[4,8,6],
                    CH4=[[157,4493],[163,4660]],CH8=[[97,2742]],CH6=[[104,2931],[90,2545]]),simulation=True)
        goal=json.loads((ROOT/'out/mv_twin/grip/result.json').read_bytes())['recorded']
        rig.fixture((145,97,120),4)
        scans=rig.fixture(rig.start,3)
        c=Replay(rig.link,rig.fb,p,goal,scans)
        ui=runpy.run_path(str(PANEL))['Active'](c)
        start=rig.br.t
        reason=''
        rows=[]
        hold=0
        injected=[]
        freeze=0
        original=None
        for i in range(300):
            if original:
                rig.fb.samples[ch]=original
            rig.poll()
            ctrl=ui.control
            t=round(rig.br.t-start,3)
            raw=rig.fb.samples
            true=[round(raw[ch][1]*1000) for ch in (4,8,6)]
            ch={'single8':8,'double8':8,'single4':4,'single6':6}.get(case)
            phase=getattr(ctrl,'phase','hold')
            input_mv=true[:]
            if ch:
                stamp,v=raw[ch]
                original=(stamp,v)
                if ((not injected and phase==('CH6' if ch==4 else 'CH4') and t>=.8)
                        or (case=='double8' and len(injected)==1 and stamp>injected[0])) and abs(stamp-rig.br.t)<1e-5:
                    injected.append(stamp)
                if stamp in injected:
                    raw[ch]=(stamp,v+{4:-.020,6:-.020,8:.075}[ch])
                input_mv=[round(raw[k][1]*1000) for k in (4,8,6)]
            before=tuple(ctrl.cmd)
            try:
                ui.tick()
            except ValueError as exc:
                reason=str(exc)
            after=tuple(ctrl.cmd)
            if ctrl.spikes.paused:
                assert before==after
                freeze+=1
            assert after[1]==97 and not rig.link.pwm_l and not rig.link.pwm_r
            rows.append(dict(t=t,phase=phase,raw4=true[0],raw8=true[1],raw6=true[2],
                    input4=input_mv[0],input8=input_mv[1],input6=input_mv[2],
                    q4=after[0],q8=after[1],q6=after[2],contacts=jaw_contacts(rig.br),
                    paused=ctrl.spikes.paused,packets=rig.port.commands))
            if reason:break
            if phase=='hold':
                hold+=1
                if hold==40:break
        count=rig.port.commands
        if reason:
            for _ in range(40):
                rig.poll()
                if c.finished:c.tick()
            assert count==rig.port.commands
        rec=dict(source='simulation_only',case=case,initial=stable(scans),target=goal,phase=c.phase,reason=reason,
                 readings_injected=len(injected),pause_seconds=round(freeze*.05,3),
                 last=rows[-1],hold_samples=hold,both_jaws=sum(r['contacts']==2 and r['phase']=='hold' for r in rows),
                 after_stop=rig.port.commands-count if reason else None,
                 events=[(round(t-start,3),*a) for t,*a in c.spikes.events])
        with (folder/(case+'.csv')).open('w',encoding='utf8',newline='') as f:
            writer=csv.DictWriter(f,fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)
        (folder/(case+'.json')).write_text(json.dumps(rec,indent=2,ensure_ascii=False),encoding='utf8')
        print(rec,flush=True)
        assert not any(w.number for w in rig.br.d.warning)
        if case in ('double8','offset'):
            assert 'CH8' in reason and c.phase=='stop'
        else:
            assert not reason and rec['both_jaws']==40 and c.phase=='reached'
        if ch:assert len(injected)==(2 if case=='double8' else 1) and c.spikes.events

if __name__=='__main__':
    dest=Path(sys.argv[1])
    dest.mkdir(exist_ok=True,parents=True)
    for case in sys.argv[2:]:
        trial(dest,case)
