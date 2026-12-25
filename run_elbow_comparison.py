"""Только виртуальная механика MuJoCo. Никаких подключений к пульту или GPIO."""
import csv
import json
from pathlib import Path
import tempfile
from unittest.mock import patch
from run_mv_twin import ROOT, Robot, sim, jaw_contacts, current

def experiment(name,folder):
    good=name!='offset'
    ref=json.loads((ROOT/'out/mv_twin'/('grip' if good else 'ring')/'result.json').read_bytes())
    if ref['source']!='simulation_only':raise ValueError('Нужна запись модели')
    # Из ранее выполненного опыта берём только последовательность целей в модели.
    # Две оси отслеживают положение. CH8 логируется независимо, без подмены напряжения.
    rows=[]
    with tempfile.TemporaryDirectory() as tmp,patch.object(sim.protocol.Link,'open_real',side_effect=AssertionError):
        rig=Robot(Path(tmp),ring=(60,35.5 if name=='grip' else 39.5),start=(157,97,104 if good else 108))
        rig.fixture((145,97,120),4)
        rig.fixture(rig.start,3)
        q=list(rig.start)
        baseline=current(rig.fb,rig.br.t)[0]
        start=rig.br.t
        last=changed=start
        phase='CH4'
        hit=0
        reason=''
        h=0
        goal=ref['recorded']
        for i in range(300):
            rig.poll()
            # Измеренные углы, касания и напряжение локтя — только для сверки результата.
            m=rig.fb.samples
            t=rig.br.t
            mv4,mv6=[round(m[ch][1]*1000) for ch in (4,6)]
            mv8=round(m[8][1]*1000)
            rows.append(dict(time=round(t-start,3),phase=phase,q4=q[0],q8=q[1],q6=q[2],
                             mv4=mv4,mv8=mv8,mv6=mv6,contacts=jaw_contacts(rig.br),
                             elbow_deg=round(rig.br.tw.servos[2].angle,4)))
            if phase=='hold':
                h+=1
                if h==40:break
            elif min(m[4][0],m[6][0])>last:
                last=t
                axis=0 if phase=='CH4' else 2
                err=goal[axis]-mv4 if axis==0 else mv6-goal[axis]
                if abs(err)<=12:
                    hit+=1
                    if hit==2:
                        phase='CH6' if axis==0 else 'hold'
                        hit=0
                elif err<0 or (abs(q[axis]-rig.start[axis])>=4 and t-changed>=1.8):
                    reason='goal_outside_test_window_'+phase
                    break
                elif abs(q[axis]-rig.start[axis])<4:
                    q[axis]+=1 if axis==0 else -1
                    changed=t
                    last=t+.12
                    hit=0
            rig.br.tw.pi.angles=[sim.protocol.ROT_STOP,*q]
        assert not rig.link.pwm_l and not rig.link.pwm_r and not any(w.number for w in rig.br.d.warning)
        assert len(set(r['q8'] for r in rows))==1
        held=[r for r in rows if r['phase']=='hold']
        report=dict(source='simulation_only',mode='two_axis_model',case=name,ring_mm=rig.ring,
                    initial_mv=baseline,goal_4_6=[goal[0],goal[2]],end=rows[-1],
                    max_deviation_mv8=max(abs(x['mv8']-baseline[1]) for x in rows),
                    max_elbow_change_deg=round(max(abs(x['elbow_deg']-rows[0]['elbow_deg']) for x in rows),3),
                    hold_samples=len(held),both_jaws=sum(x['contacts']==2 for x in held),
                    end_reason=reason or ('end_of_observation' if h==40 else 'timeout'))
        with (folder/(name+'.csv')).open('w',newline='',encoding='utf8') as f:
            w=csv.DictWriter(f,fieldnames=list(rows[0]))
            w.writeheader()
            w.writerows(rows)
        (folder/(name+'.json')).write_text(json.dumps(report,indent=2),encoding='utf8')
        print(report,flush=True)

if __name__=='__main__':
    import sys
    dest=Path(sys.argv[1])
    dest.mkdir(exist_ok=True,parents=True)
    for scene in ['grip','shifted','offset']:
        experiment(scene,dest)
