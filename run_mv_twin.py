"""Ручной пульт и воспроизведение M на MuJoCo. Без сети, камеры и USB."""
import argparse
import csv
import json
from pathlib import Path
import runpy
import tempfile
from unittest.mock import patch

from run_point_grasp import PointPort, jaw_contacts, scene, sim
from arm_feedback_ver_13 import ArmFeedback
from point_mv_ver_13 import BAND, Jog, Profile, Replay, Teach, acquire, current, stable

ROOT = Path(__file__).resolve().parent
PANEL = ROOT/'sources/robot_ver_13_3/manual'
START = (130,97,114)
LIMIT = (136,97,108)


class VirtualPort(PointPort):
    def reset_input_buffer(self):
        self.rx.clear()


class Robot:
    def __init__(self, folder, *, ring=None, start=START, limit=LIMIT):
        self.folder, self.ring = folder, ring
        self.start, self.limit = start, limit
        self.br = scene(*(ring or (200,0)))
        self.br.tw.uno.point_1010 = True
        self.port = VirtualPort(self.br)
        self.link = sim.protocol.Link(self.port, clock=lambda: self.br.t)
        self.fb = ArmFeedback(folder,clock=lambda: self.br.t)
        self.log = []

    def advance(self,dt=.05):
        for _ in range(round(dt/self.br.mj_dt)):
            self.br.step()
        self.port.measure()

    def poll(self):
        self.advance()
        self.link.poll()
        self.fb.poll(self.link)

    def fixture(self, q, seconds=2.5):
        # Имитируем внешнюю установку для измерения опорных пар до запуска пульта.
        assert self.port.commands == 0
        self.br.tw.pi.angles = [sim.protocol.ROT_STOP,*q]
        for _ in range(round(seconds/.05)):
            self.poll()
        return acquire(self.link,self.fb,self.advance)

    def calibrate(self):
        start,limit=self.start,self.limit
        if self.ring:
            # Рабочий диапазон измеряется без препятствия. Загруженная сцена независима.
            empty=Robot(self.folder,start=start,limit=limit)
            profile,_=empty.calibrate()
            self.fixture((145,97,120),4)
            return profile,self.fixture(start,3)
        self.fixture(start,4)
        a = stable(self.fixture((limit[0],start[1],start[2])))
        b = stable(self.fixture((start[0],start[1],limit[2])))
        initial = self.fixture(start)
        ref = stable(initial)
        raw = dict(version=1,source='simulation_only',channels=[4,8,6],
                   CH4=[[start[0],ref[0]],[limit[0],a[0]]],
                   CH8=[[start[1],ref[1]]],
                   CH6=[[start[2],ref[2]],[limit[2],b[2]]])
        print('Стенд двойника',raw,flush=True)
        return Profile.load(raw,simulation=True),initial

    def tick(self,ui,key=None):
        self.poll()
        ctrl=ui.control
        mv=current(self.fb,self.br.t)[0] if len(self.fb.samples)==3 else (None,)*3
        row=dict(t=round(self.br.t,3),phase=getattr(ctrl,'phase','jog'),key=key or '',
                 mv4=mv[0],mv8=mv[1],mv6=mv[2],contacts=jaw_contacts(self.br))
        self.log.append(row)
        ui.tick(key)
        q=tuple(ui.control.cmd)
        row.update(q4=q[0],q8=q[1],q6=q[2])
        if len(self.log)>1:
            prev=self.log[-2]
            assert abs(prev['q4']-q[0])+abs(prev['q6']-q[2])<=1
        assert q[1]==self.start[1] and self.port.elbow==self.start[1]
        assert not self.link.pwm_l and not self.link.pwm_r

    def wait(self,ui,predicate,n=70):
        for _ in range(n):
            if predicate():return
            self.tick(ui)
        raise AssertionError(('Таймаут',self.log[-1]))

    def jog(self,ui,key):
        jog = ui.control
        self.wait(ui,lambda: jog.ready)
        q=tuple(jog.cmd)
        self.tick(ui,key)
        assert tuple(jog.cmd)!=q
        self.wait(ui,lambda: jog.ready)

    def settle(self,ui):
        self.wait(ui,lambda: len(ui.control.window.rows)==5)
        return stable(ui.control.capture())

    def dropout(self, ui):
        c=ui.control
        old=tuple(c.cmd)
        pin=self.port.ads_channels.pop(5)
        self.wait(ui,lambda:ui.gap.since is not None,12)
        self.port.ads_channels[5]=pin
        started=self.br.t
        self.tick(ui,'w' if isinstance(c,Jog) else None)
        self.wait(ui,lambda:ui.gap.since is None,35)
        duration=round(self.br.t-started,3)
        assert tuple(c.cmd)==old and not ui.done
        if isinstance(c,Replay):
            assert ui.gap.resume_until is not None
            for _ in range(10):
                self.tick(ui)
            assert tuple(c.cmd)==old
            self.tick(ui,'r')
            assert ui.gap.resume_until is None
        return duration


def teach(rig,panel,steps):
    initial=rig.fixture(rig.start,4)
    c=Teach(rig.link,rig.fb,rig.start,initial)
    ui=panel['Active'](c)
    for key in 'w'*steps+'s'*steps+'c'*steps+'o'*steps:
        rig.jog(ui,key)
    assert tuple(c.cmd)==rig.start
    rig.tick(ui,'save')
    assert isinstance(ui.control,Jog) and not ui.done
    p=panel['profile']()
    assert p.start==rig.start and p.end==(rig.start[0]+steps,rig.start[1],rig.start[2]-steps)
    assert not rig.link.pwm_l and not rig.link.pwm_r
    return p,ui


def exercise(rig,folder,steps,onboard=False):
    panel=runpy.run_path(str(PANEL))
    with patch.dict(panel['point_path'].__globals__,{'DIR':folder}):
        if onboard:
            # Файл испытания создаётся только во временной папке и удаляется после теста.
            p,ui=teach(rig,panel,steps+1)
            jog=ui.control
        else:
            p,initial=rig.calibrate()
            jog=Jog(rig.link,rig.fb,p,initial)
            ui=panel['Active'](jog)
        for key in 'w'*steps+'c'*steps:
            rig.jog(ui,key)
        target=rig.settle(ui)
        rig.tick(ui,'k проба')
        assert panel['load_point']('проба',p)==target
        for key in 'o'*steps+'s'*steps:
            rig.jog(ui,key)
        returned=rig.settle(ui)
        assert tuple(jog.cmd)==p.start
        rig.tick(ui,'check проба')
        rig.tick(ui,'go проба')
        assert ui.confirm and not ui.done
        rig.tick(ui,'yes')
        assert isinstance(ui.control, Replay)
        replay = ui.control
        rig.wait(ui,lambda:replay.finished,500)
        assert replay.phase=='reached' and isinstance(ui.control,Jog)
        error=[a-b for a,b in zip(replay.mv,target)]
        assert max(map(abs,error))<=BAND
        # Удержание на пульте и ручное раскрытие после достижения точки.
        hold=[]
        for _ in range(40):
            rig.tick(ui)
            hold.append(current(rig.fb,rig.br.t)[0])
        worst=max(abs(a-b) for mv in hold for a,b in zip(mv,target))
        contacts=sum(r['contacts']==2 for r in rig.log[-40:])
        assert worst<=BAND,('Уход после остановки',worst)
        elapsed=rig.log[-1]['t']-rig.log[0]['t']
        for key in 'o'*steps+'s'*steps:
            rig.jog(ui,key)
        returned2=rig.settle(ui)
        p.check(target,returned2)
        assert tuple(ui.control.cmd)==p.start
        short_jog=rig.dropout(ui)
        rig.settle(ui)
        # Повторный GO по явной команде. Потеря AIN1 в процессе, запрет автоповтора.
        rig.tick(ui,'go проба')
        rig.tick(ui,'yes')
        failed=ui.control
        rig.wait(ui,lambda:failed.pending is not None)
        short_go=rig.dropout(ui)
        rig.wait(ui,lambda:failed.pending is not None)
        del rig.port.ads_channels[5]
        try:
            for _ in range(42):
                rig.tick(ui)
        except ValueError as exc:
            assert 'АЦП' in str(exc),str(exc)
        else:
            raise AssertionError('Не обнаружена потеря AIN1')
        assert failed.phase=='stop'
        last=rig.port.commands
        for _ in range(40):
            rig.poll()
            failed.tick()
        assert rig.port.commands==last
        assert not any(w.number for w in rig.br.d.warning)
        return dict(source='simulation_only',status='passed',steps=steps,start=p.hold,onboard=onboard,
                    recorded=target,manual_return=returned,replayed=replay.mv,
                    error_mv=error,hold_s=2,max_hold_error_mv=worst,
                    released=returned2,ain1_stop=failed.reason,commands_after_fault=rig.port.commands-last,
                    ring_mm=rig.ring,hold_samples=40,both_jaws=contacts,
                    jog_recovery_s=short_jog,go_recovery_s=short_go,
                    commands=last,elbow_command=rig.port.elbow,elapsed_s=round(elapsed,3))


def blocked(rig):
    p,initial=rig.calibrate()
    c=Jog(rig.link,rig.fb,p,initial)
    ui=runpy.run_path(str(PANEL))['Active'](c)
    try:
        for _ in range(4):
            rig.jog(ui,'w')
    except ValueError as exc:
        assert c.stopped and 'Сдвиг CH8' in str(exc)
        count=rig.port.commands
        for _ in range(40):
            rig.poll()
        assert rig.port.commands==count
        return dict(source='simulation_only',status='protective_stop',ring_mm=rig.ring,
                    reason=str(exc),initial=p.hold,actual=current(rig.fb,rig.br.t)[0],
                    trigger=rig.log[-1],commands_after_fault=rig.port.commands-count)
    raise AssertionError('Требовалась остановка при сдвиге CH8')


def run(output,steps=4,case='free'):
    assert 1<=steps<=6
    output.mkdir(parents=True,exist_ok=True)
    with patch.object(sim.protocol.Link,'open_real',side_effect=AssertionError('USB запрещён')), \
         tempfile.TemporaryDirectory() as tmp:
        if case in ('free','teach'):
            rig=Robot(Path(tmp))
        elif case=='grip':
            rig=Robot(Path(tmp),ring=(60,35.5),start=(157,97,104),limit=(163,97,90))
        else:
            rig=Robot(Path(tmp),ring=(60,39.5 if case=='blocked' else 36.5),
                      start=(157,97,108),limit=(163,97,99))
        result={'source':'simulation_only','status':'failed'}
        try:
            result=blocked(rig) if case=='blocked' else exercise(rig,Path(tmp),steps,case=='teach')
            if case=='grip':
                assert result['both_jaws']==result['hold_samples'], 'Потерян контакт с кольцом'
            return result
        except Exception as exc:
            result['status']='failed'
            result['reason']=str(exc)
            print('Последние показания',rig.log[-3:])
            raise
        finally:
            (output/'result.json').write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf8')
            with (output/'telemetry.csv').open('w',encoding='utf-8-sig',newline='') as f:
                writer=csv.DictWriter(f,fieldnames='t phase key mv4 mv8 mv6 q4 q8 q6 contacts'.split())
                writer.writeheader()
                writer.writerows(rig.log)


def practice(folder):
    panel=runpy.run_path(str(PANEL))
    folder.mkdir(parents=True, exist_ok=True)
    print('MuJoCo | Учебный режим без USB. Время модели при вводе приостановлено.')
    print('Подготовка опорных точек. Значения применимы только в модели.',flush=True)
    with patch.object(sim.protocol.Link,'open_real',side_effect=AssertionError('USB запрещён')), \
         patch.dict(panel['point_path'].__globals__,{'DIR':folder}):
        rig=Robot(folder)
        p, initial=rig.calibrate()
        ui=panel['Active'](Jog(rig.link,rig.fb,p,initial))
        print('Уже в режиме ARM. По одному шагу W и C, K проба, O и S, CHECK проба, GO проба, YES.')
        print('Каждая команда вводится отдельно. P показания, LIST список, X выход.')
        while not ui.done:
            if isinstance(ui.control, Replay):
                rig.wait(ui,lambda:ui.done or isinstance(ui.control,Jog),500)
                continue
            rig.settle(ui)
            rig.tick(ui,input('MuJoCo > '))


if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--steps',type=int,choices=range(1,7),default=4)
    ap.add_argument('--output',type=Path,default=ROOT/'out/mv_twin')
    ap.add_argument('--practice',action='store_true')
    ap.add_argument('--case',choices=['free','ring','grip','blocked','teach'],default='free')
    args=ap.parse_args()
    if args.practice:
        try:
            practice(args.output/'practice')
        except (KeyboardInterrupt,EOFError):
            print('Тренировка завершена')
    else:
        if not __debug__:
            ap.error('Для проверки требуется Python без -O')
        if args.case!='free' and args.steps!=4:
            ap.error('Для сцен с кольцом выберите 4 шага')
        print(json.dumps(run(args.output,args.steps,args.case),ensure_ascii=False,indent=2))
