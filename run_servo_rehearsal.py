"""Учебная калибровка MG90S. Только локальная модель, без портов оборудования."""
import argparse
import csv
import hashlib
import json
import runpy
import tempfile
from pathlib import Path
from statistics import linear_regression
from unittest.mock import patch

from run_mv_twin import BAND, PANEL, ROOT, Jog, Profile, Replay, Robot, Teach, sim, stable

OUT = ROOT/'out'/'servo_rehearsal'
AXES = (4,8,6)
CASES = ('nominal','archive_gain','mg90s','unloaded')


def read_csv(rel):
    with (ROOT/rel).open(encoding='utf-8-sig',newline='') as f:
        return list(csv.reader(f,delimiter=';'))[1:]


def gains():
    # Разные монтажи. Сохраняем только наклон на локальном участке.
    shoulder = read_csv('out/ch49_load_20261221_1530/measurements.csv')
    grip = read_csv('out/grip_20261217_1613/commands.csv')
    series = {
        4: [(int(r[5]),int(r[10])) for r in shoulder if r[3]=='4'],
        6: [(int(r[3]),int(r[7])) for r in grip if r[0]=='g06' and r[7]]
    }
    result={}
    for ch,pairs in series.items():
        ticks,mv=zip(*pairs)
        k,b=linear_regression(ticks,mv)
        result[ch]=dict(samples=len(pairs),tick_range=[min(ticks),max(ticks)],
                        mv_per_tick=k,mv_per_q=k*410/180,
                        max_residual_mv=max(abs(y-k*x-b) for x,y in pairs))
    assert result[4]['mv_per_tick']>0>result[6]['mv_per_tick']
    return result


def sensor_variant(rig,fit):
    # В этом сценарии только чувствительность и знак берутся из старых опытов.
    # Ноль условный. Положение берётся с серв модели механики, не с команды.
    sample=rig.port.measure
    tw=rig.br.tw
    def measure():
        for axis,ch in ((1,4),(3,6)):
            tw.adc.vin[axis]=(2500+(tw.servos[axis].angle-90)*fit[ch]['mv_per_q'])/1000
        sample()
    rig.port.measure=measure


class Unloaded(Robot):
    """Механические связи с рычагами сняты. Работают собственные модели Servo."""
    def __init__(self,folder):
        super().__init__(folder,start=(90,90,90))
        for servo in self.br.tw.servos:
            servo.external=False

    def advance(self,dt=.05):
        tw=self.br.tw
        for _ in range(round(dt/tw.dt)):
            tw.step()
        self.br.t=tw.t
        self.port.measure()


def save(path,obj):
    path.write_text(json.dumps(obj,ensure_ascii=False,indent=2),encoding='utf8')


def archive_check():
    folder=ROOT/'out/point_grasp_13/captured'
    draft=json.loads((folder/'grasp_01_M_draft.json').read_bytes())
    rows=[]
    for e in draft['evidence']:
        raw=(folder/e['file']).read_bytes()
        assert hashlib.sha256(raw).hexdigest()==e['sha256']
        rows.extend(json.loads(raw))
    # HTTP может несколько раз вернуть один кадр. Не считать это новыми обходами АЦП.
    first=[]
    for r in rows:
        x=r['data']
        v=x['points']['arm']['mv']
        if None not in v and (not first or x['t']-first[-1][0]>=.30):
            first.append((x['t'],v))
        if len(first)==5:
            break
    assert len(first)==5
    observations=[x[1] for x in first]
    result=dict(source='archive_monitor',series=observations,frames=len(rows))
    try:
        stable(observations)
    except ValueError as e:
        result.update(status='rejected',reason=str(e))
    else:
        result.update(status='stable_window_only')
    return result


def test_profile(raw):
    p=Profile.load(raw,simulation=True)
    try:
        Profile.load(raw)
    except ValueError:
        return p
    raise AssertionError('Учебный профиль принят без флага симуляции')


def run(case,folder):
    folder.mkdir(parents=True,exist_ok=True)
    free=case in ('unloaded','mg90s')
    fit=gains() if case=='archive_gain' else {}
    panel=runpy.run_path(str(PANEL))
    report=dict(case=case,source='simulation_only',status='incomplete',gains=fit)
    rigs=[]
    def create():
        rig=Unloaded(work) if free else Robot(work)
        if case=='mg90s':
            # TowerPro MG90S, 4.8 V, 0.10 s/60°, полная полоса нечувствительности 1 мкс.
            # Принята линейная шкала двойника 500–2500 мкс. Servo.db — полуширина.
            for servo in rig.br.tw.servos[1:]:
                servo.db=0.5*180/2000
                servo.slew=60/.10
        if fit:
            sensor_variant(rig,fit)
        rigs.append(rig)
        return rig

    with tempfile.TemporaryDirectory() as temp, \
         patch.object(sim.protocol.Link,'open_real',side_effect=AssertionError('USB запрещён')), \
         patch.dict(panel['point_path'].__globals__,{'DIR':Path(temp)}):
        work=Path(temp)
        rig=create()
        report['servo_deadband_half_deg']=rig.br.tw.servos[1].db
        report['slew_deg_s']=rig.br.tw.servos[1].slew
        try:
            scan=rig.fixture(rig.start,4)
            ctrl=Teach(rig.link,rig.fb,rig.start,scan,free=free)
            ui=panel['Active'](ctrl)
            rig.wait(ui,lambda:ctrl.ready)
            sequence=[]
            report['sequence']=sequence
            def record(key):
                sequence.append(dict(key=key,cmd=list(ctrl.cmd),mv=ctrl.base,scans=ctrl.window.read()))
            record('CAL')
            for key in 'wwwwwssssscccccooooo':
                try:
                    rig.jog(ui,key)
                except ValueError as exc:
                    if not (case=='unloaded' and len(sequence)==6 and key=='s'
                            and 'CH4: шаг не подтверждён' in str(exc) and ctrl.stopped):
                        raise
                    before=sequence[-1]
                    after=stable(list(ctrl.window.rows))
                    assert before['mv'][0]==after[0] and tuple(ctrl.cmd)==(94,90,90)
                    assert not (work/'profile.json').exists()
                    report.update(status='protective_stop',reason=str(exc),before=before['mv'],
                                  after=after,from_q=before['cmd'],to_q=ctrl.cmd)
                    print('Контрольный опыт',report['reason'],before['mv'],after)
                    return
                record(key.upper())
            assert tuple(ctrl.cmd)==rig.start
            rig.tick(ui,'save')
            assert ui.done==free
            raw=json.loads((work/'profile.json').read_bytes())
            raw['source']='simulation_only'
            p=test_profile(raw)
            assert p.start==rig.start and p.end==(p.start[0]+5,p.start[1],p.start[2]-5)
            save(folder/'profile_sim.json',raw)
            report.update(profile=raw,return_mv=ctrl.base)
            if not free:
                # Используем идентификатор учебного профиля и заново запускаем всю модель.
                rig=create()
                initial=rig.fixture(rig.start,4)
                ui=panel['Active'](Jog(rig.link,rig.fb,p,initial))
                for key in 'wwwwcccc':
                    rig.jog(ui,key)
                target=rig.settle(ui)
                rig.tick(ui,'k опыт')
                assert panel['load_point']('опыт',p)==target
                for key in 'oooossss':
                    rig.jog(ui,key)
                manual=rig.settle(ui)
                assert tuple(ui.control.cmd)==p.start
                rig.tick(ui,'check опыт')
                rig.tick(ui,'go опыт')
                assert ui.confirm
                rig.tick(ui,'yes')
                replay=ui.control
                assert isinstance(replay,Replay)
                rig.wait(ui,lambda:replay.finished,500)
                assert replay.phase=='reached' and isinstance(ui.control,Jog)
                errors=[x-y for x,y in zip(replay.mv,target)]
                assert max(map(abs,errors))<=BAND
                for _ in range(40):
                    rig.tick(ui)
                hold=max(abs(r['mv'+str(ch)]-m) for r in rig.log[-40:] for ch,m in zip(AXES,target))
                assert hold<=BAND
                report.update(recorded=target,replayed=replay.mv,error_mv=errors,
                              hold_s=2,hold_error_mv=hold,manual_return=manual)
            assert all(not any(w.number for w in r.br.d.warning) for r in rigs)
            report['status']='passed'
        except Exception as err:
            report.update(status='failed',reason=str(err))
            raise
        finally:
            save(folder/'result.json',report)
            with (folder/'telemetry.csv').open('w',newline='',encoding='utf-8-sig') as f:
                writer=csv.DictWriter(f,fieldnames='session t phase key mv4 mv8 mv6 q4 q8 q6 contacts'.split())
                writer.writeheader()
                for ix,r in enumerate(rigs):
                    for row in r.log:
                        writer.writerow(dict(row,session=ix+1))
    print(case,report['status'],report['profile'],report.get('error_mv'))


def report_html():
    data={case:json.loads((OUT/case/'result.json').read_bytes()) for case in CASES}
    data['archive']=json.loads((OUT/'archive.json').read_bytes())
    for case in CASES:
        trial=data[case]
        assert trial['source']=='simulation_only'
        assert trial['status']==('protective_stop' if case=='unloaded' else 'passed')
        for step in trial['sequence']:
            assert stable(step['scans'])==tuple(step['mv'])
        if 'profile' in trial:
            test_profile(trial['profile'])
    assert data['archive']['status']=='rejected'
    template=(ROOT/'tools/servo_rehearsal_report.html').read_text(encoding='utf8')
    page=template.replace('__TRIALS__',json.dumps(data,ensure_ascii=False).replace('<',r'\u003c'))
    (OUT/'index.html').write_text(page,encoding='utf8')


def practice():
    """Тот же пульт, что на Pi. Тренировочные измерения живут только в сеансе."""
    panel=runpy.run_path(str(PANEL))
    print('MuJoCo · тренировка калибровки MG90S. Нет USB и сети. Ввод приостанавливает время.')
    print('Только модель. Файлы сеанса будут удалены при выходе.')
    with tempfile.TemporaryDirectory() as tmp, \
         patch.object(sim.protocol.Link,'open_real',side_effect=AssertionError('USB запрещён')), \
         patch.dict(panel['point_path'].__globals__,{'DIR':Path(tmp)}):
        rig=Robot(Path(tmp))
        initial=rig.fixture(rig.start,4)
        print('В модели известен старт',rig.start,'мВ',stable(initial))
        if input('Для начала тренировки введите CAL > ').strip().lower()!='cal':
            return
        ui=panel['Active'](Teach(rig.link,rig.fb,rig.start,initial))
        print('Вводите по одной команде с Enter. По пять W, S, C, O, затем SAVE. X завершает.')
        while not ui.done:
            ctrl=ui.control
            if isinstance(ctrl, Replay):
                rig.wait(ui,lambda:ui.done or isinstance(ui.control,Jog),500)
                continue
            if isinstance(ctrl,Teach):
                rig.wait(ui,lambda:ctrl.ready)
                print('Сдвиг от старта',tuple(q-q0 for q,q0 in zip(ctrl.cmd,rig.start)))
            else:
                rig.settle(ui)
            rig.tick(ui,input('MuJoCo > ').strip())
            if isinstance(ctrl,Teach) and isinstance(ui.control,Jog):
                print('Запишите позу. По одному W и C, K проба, O и S, CHECK проба, GO проба, YES.')


if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--case',choices=[*CASES,'archive','report','all'],default='all')
    ap.add_argument('--practice',action='store_true')
    args=ap.parse_args()
    if not __debug__:
        ap.error('Используйте Python без -O')
    if args.practice:
        try:
            practice()
        except (KeyboardInterrupt,EOFError):
            print('Тренировка завершена')
        raise SystemExit
    OUT.mkdir(exist_ok=True,parents=True)
    if args.case in ('all','archive'):
        check=archive_check()
        print(check)
        save(OUT/'archive.json',check)
    for case in CASES:
        if args.case in ('all',case):
            run(case,OUT/case)
    if args.case in ('all','report'):
        report_html()
