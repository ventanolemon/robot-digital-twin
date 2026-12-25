"""Испытание пульта 1010 без USB и камеры."""
import io
import json
from pathlib import Path
import runpy
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

MAIN = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(MAIN/s) for s in ('common','manipulator')]
from point_mv_ver_13 import Profile, Jog, Replay, Teach, stable, acquire
from arm_feedback_ver_13 import CHANNELS
from robot_common_ver_13 import ST_BAD_CRC, ST_NO_CMD

def config():
    return dict(source='measured_1010',version=1,channels=[4,8,6],
                CH4=[[50,1000],[60,1200]],CH8=[[70,1400]],CH6=[[90,2100],[80,2300]])


class Bench(unittest.TestCase):
    def setUp(self):
        self.p = Profile.load(config())
        self.sent = []
        self.now = 0
        self.link = SimpleNamespace(uno_cfg={'fw':1010},ads_errors=0,ads_ok=True,status=0,
                                    pwm_l=0,pwm_r=0,last_tlm=0,flags=0,
                                    send=lambda l,r,a:self.sent.append((l,r,*a)))
        self.fb = SimpleNamespace(clock=lambda:self.now,samples={})
        self.start = [self.p.hold]*5
        self.set_pose(self.p.hold)

    def set_pose(self,mv):
        self.fb.samples = {ch:(self.now,v/1000) for ch,v in zip(CHANNELS,mv)}

    def step(self,c,mv=None,key=''):
        self.now += .05
        self.link.last_tlm = self.now
        if mv is None:
            a,b,d = c.cmd
            mv = (a*20,b*20,2100+20*(90-d))
        self.set_pose(mv)
        if isinstance(c,Jog): c.tick(key)
        else: c.tick()

    def test_replay(self):
        goal=(1100,1400,2180)
        c=Replay(self.link,self.fb,self.p,goal,self.start)
        for _ in range(50):self.step(c)
        self.assertEqual((c.phase,c.mv),('reached',goal))
        self.assertTrue(all(row[:3]==(0,0,115) and row[4]==70 for row in self.sent))
        self.assertTrue(all(row[3]==55 or row[5]==90 for row in self.sent))
        for a,b in zip(self.sent,self.sent[1:]):
            self.assertLessEqual(sum(abs(x-y) for x,y in zip(a,b)),1)

    def test_noop(self):
        c=Replay(self.link,self.fb,self.p,self.p.hold,self.start)
        self.step(c)
        self.assertEqual(c.phase,'reached')
        self.assertFalse(self.sent)

    def test_bad_data(self):
        for row in [(900,1400,2100),(1000,1480,2100),(None,1400,2100)]:
            with self.assertRaises(ValueError):Replay(self.link,self.fb,self.p,row,self.start)
        with self.assertRaises(ValueError):stable(self.start[:4]+[(1000,1413,2100)])
        for key,v in [('source','simulation_only'),('CH8',[[80,0]]),('CH6',[[90,2100],[90,2180]])]:
            with self.assertRaises(ValueError): Profile.load(dict(config(),**{key:v}))
        self.assertFalse(self.sent)

    def test_fault_latches(self):
        for ctl in (Replay,Jog):
            for fault in ('drift','gap','wheel','error','stale','stall','reverse','crc','watchdog','firmware'):
                self.setUp()
                c=(ctl(self.link,self.fb,self.p,self.start) if ctl==Jog else
                   ctl(self.link,self.fb,self.p,(1120,1400,2180),self.start))
                for key in ('','','w'):self.step(c,key=key)
                if fault=='gap':self.now+=.3
                if fault=='wheel':self.link.pwm_l=5
                if fault=='crc':self.link.status=ST_BAD_CRC
                if fault=='watchdog':
                    self.now+=.05
                    self.link.status=ST_NO_CMD
                if fault=='firmware':self.link.uno_cfg['fw']=-1010
                if fault=='error':self.link.ads_errors+=1
                if fault=='stale':self.fb.samples.clear()
                if fault=='drift':self.set_pose((1020,1500,2100))
                if fault=='reverse':self.set_pose((990,1400,2100))
                count=len(self.sent)
                with self.assertRaises(ValueError,msg=fault):
                    if fault=='stall':
                        for _ in range(70):self.step(c,self.p.hold)
                    else:c.tick()
                if fault!='stall':self.assertEqual(len(self.sent),count)
                count=len(self.sent)
                try:c.tick()
                except ValueError:pass
                self.assertEqual(len(self.sent),count)

    def test_manual(self):
        c=Jog(self.link,self.fb,self.p,self.start)
        for k in ('w','c','s','o'):
            for _ in range(4):self.step(c)
            self.step(c,key=k)
        self.assertEqual(c.cmd,[50,70,90])
        self.assertTrue(all(v[4]==70 for v in self.sent))
        self.assertEqual(self.sent[4][3],51)
        self.assertEqual(self.sent[9][5],89)

    def test_no_usb_while_attached(self):
        manual=runpy.run_path(str(MAIN.parents[1]/'manual'))
        with patch('sys.stdin',io.StringIO('W\nS\nO\nC\nARM\nGO x\nX\n')), \
             patch('builtins.print'),patch.object(manual['Link'],'open_real') as opened:
            self.assertFalse(manual['connected']())
            opened.assert_not_called()

    def test_raw_point_cannot_execute(self):
        manual=runpy.run_path(str(MAIN.parents[1]/'manual'))
        with tempfile.TemporaryDirectory() as tmp:
            with patch.dict(manual['point_path'].__globals__,{'DIR':Path(tmp)}):
                path=manual['point_path']('grasp')
                manual['store'](path,{'kind':'monitor_draft','mv':list(self.p.hold)})
                with self.assertRaises(ValueError):manual['load_point']('grasp',self.p)
                with self.assertRaises(FileExistsError):manual['store'](path,{})

    def test_closed_loop_responds_to_mv_not_stored_angle(self):
        # Профиль задаёт 20 мВ/шаг, фактически датчик проходит 15 мВ.
        goal=(1090,1400,2190)
        c=Replay(self.link,self.fb,self.p,goal,self.start)
        for _ in range(65):
            a,b,d=c.cmd
            self.step(c,(1000+(a-50)*15,1400,2100+(90-d)*15))
        self.assertEqual((c.phase,c.mv,c.cmd),('reached',goal,[56,70,84]))
        jog=Jog.resume(c)
        self.assertFalse(jog.ready)
        self.assertEqual(jog.cmd,c.cmd)
        self.link.status=ST_NO_CMD
        with self.assertRaises(ValueError):self.step(jog,goal)

    def test_motion_measured_from_latest_sample(self):
        c=Jog(self.link,self.fb,self.p,self.start)
        for key in ('','','w','',''):
            self.step(c,key=key)
        self.step(c,(1028,1400,2100),'s')
        self.step(c,(1028,1400,2100))
        self.assertFalse(c.stopped)
        with self.assertRaisesRegex(ValueError,'обратное направление'):
            self.step(c,(1032,1400,2100))

    def test_inverted_and_decreasing(self):
        p=Profile.load(dict(config(),CH4=[[50,1000],[40,1200]],CH6=[[90,2100],[80,1900]]))
        c=Replay(self.link,self.fb,p,(1100,1400,2040),self.start)
        for _ in range(50):
            a,b,d=c.cmd
            self.step(c,(1000+(50-a)*20,1400,2100-(90-d)*20))
        self.assertEqual((c.phase,c.cmd),('reached',[45,70,87]))

    def test_profile_and_point_integrity(self):
        m=runpy.run_path(str(MAIN.parents[1]/'manual'))
        with tempfile.TemporaryDirectory() as tmp, patch.dict(m['point_path'].__globals__,{'DIR':Path(tmp)}):
            m['save_point']('точка',self.p,self.start)
            other=Profile.load(dict(config(),CH8=[[71,1400]]))
            with self.assertRaises(ValueError):m['load_point']('точка',other)
            path=m['point_path']('точка')
            record=m['read'](path)
            record['mv'][0]+=5
            path.write_text(json.dumps(record),encoding='utf8')
            with self.assertRaises(ValueError):m['load_point']('точка',self.p)
            with self.assertRaises(ValueError):m['point_path']('../bad')

    def test_passive_capture_and_setup(self):
        m=runpy.run_path(str(MAIN.parents[1]/'manual'))
        inputs=['K поза','START 50 70 90','LIMIT 4 60','LIMIT 6 80','K тест','CHECK тест','X']
        scans=[self.start,self.start,[(1200,1400,2100)]*5,[(1000,1400,2300)]*5,self.start,self.start]
        with tempfile.TemporaryDirectory() as tmp, patch.dict(m['console'].__globals__,
                {'DIR':Path(tmp),'acquire':lambda *a,**k:scans.pop(0)}), \
                patch('builtins.input',side_effect=inputs), patch('builtins.print'):
            m['console'](self.link,self.fb)
            self.assertFalse(m['read'](Path(tmp)/'drafts/поза.json')['executable'])
            self.assertEqual(m['profile'](),self.p)
            self.assertEqual(m['load_point']('тест',self.p),self.p.hold)
            self.assertFalse(self.sent)

    def test_noisy_passive_elbow(self):
        m=runpy.run_path(str(MAIN.parents[1]/'manual'))
        rows=[(1689,x,2274) for x in (852,765,765,702,723)]
        def samples(*args,**kwargs):
            self.assertTrue(kwargs.get('diagnostic'))
            return rows
        with tempfile.TemporaryDirectory() as tmp, patch.dict(m['console'].__globals__,
                {'DIR':Path(tmp),'acquire':samples}), patch('sys.stdout',new_callable=io.StringIO) as output:
            for name in ('до','после'):
                with patch('builtins.input',side_effect=['P','K '+name,'X']):
                    m['console'](self.link,self.fb)
                record=m['read'](Path(tmp)/'drafts'/(name+'.json'))
                self.assertEqual(record['span_mv'],[0,150,0])
                self.assertEqual(record['mv'],[1689,765,2274])
                self.assertEqual(record['scans'],list(map(list,rows)))
                self.assertFalse(record['executable'])
                with self.assertRaises(FileNotFoundError):
                    m['load_point'](name,self.p)
                if name=='до':
                    m['store'](Path(tmp)/'profile.json',config())
            self.assertIn('Предупреждение CH8',output.getvalue())
            self.assertNotIn('Без движения.',output.getvalue())
            self.assertFalse(self.sent)

    def test_passive_elbow_preserves_other_checks(self):
        m=runpy.run_path(str(MAIN.parents[1]/'manual'))
        with tempfile.TemporaryDirectory() as tmp, patch.dict(m['console'].__globals__,
                {'DIR':Path(tmp)}), patch('builtins.print'):
            for bad in ((1013,1400,2100),(1000,1400,2113),(1000,None,2100),(1000,0,2100)):
                with self.assertRaises(ValueError):
                    m['passive_capture']('bad',self.p,self.start[:4]+[bad])
            self.assertFalse((Path(tmp)/'drafts/bad.json').exists())
            rows=self.start[:4]+[(1000,1550,2100)]
            m['save_point']('old',self.p,self.start)
            with self.assertRaises(ValueError):m['passive_capture']('old',self.p,rows)
            self.assertEqual(m['load_point']('old',self.p),self.p.hold)
            with self.assertRaises(ValueError):Jog(self.link,self.fb,self.p,rows)
            with self.assertRaises(ValueError):Replay(self.link,self.fb,self.p,self.p.hold,rows)
            with self.assertRaises(ValueError):Teach(self.link,self.fb,self.p.start,rows)
            self.assertFalse(self.sent)

    def test_no_resume_after_stop(self):
        c=Replay(self.link,self.fb,self.p,(1100,1400,2180),self.start)
        m=runpy.run_path(str(MAIN.parents[1]/'manual'))
        ui=m['Active'](c)
        ui.tick('x')
        ui.tick('yes')
        self.assertFalse(self.sent)
        self.assertTrue(ui.done)
        with self.assertRaises(ValueError):Jog.resume(c)

    def test_setup_without_usb(self):
        m=runpy.run_path(str(MAIN.parents[1]/'manual'))
        rows=['50 1000','70 1400','90 2100','60 1200','80 2300']
        with tempfile.TemporaryDirectory() as tmp, patch.dict(m['setup'].__globals__,{'DIR':Path(tmp)}), \
                patch('builtins.input',side_effect=rows+['cancel']+rows+['SAVE']), \
                patch.object(m['Link'],'open_real') as opened,patch('builtins.print'):
            with self.assertRaises(ValueError):m['setup']()
            self.assertFalse((Path(tmp)/'profile.json').exists())
            m['setup']()
            self.assertEqual(m['profile'](),self.p)
            with self.assertRaises(ValueError):m['setup']()
            opened.assert_not_called()

    def panel(self,control):
        m=runpy.run_path(str(MAIN.parents[1]/'manual'))
        return m['Active'](control)

    def pump(self,ui,key=None,missing=False,pose=None):
        self.now+=.05
        self.link.last_tlm=self.now
        self.link.ads_ok=not missing
        if missing:
            self.link.ads_errors+=1
            self.fb.samples.clear()
        else:
            a,b,d=ui.control.cmd
            self.set_pose(pose or (a*20,b*20,2100+20*(90-d)))
        with patch('builtins.print'):
            ui.tick(key)

    def test_spike_uses_fresh_timestamps_and_drops_input(self):
        for pose in [(1000,1475,2100),(1020,1400,2100),(1000,1400,2120)]:
            self.setUp()
            c=Jog(self.link,self.fb,self.p,self.start)
            ui=self.panel(c)
            for _ in range(15):self.pump(ui)
            self.pump(ui,'w',pose=pose)
            self.assertFalse(c.ready)
            for _ in range(3):
                self.now+=.05
                self.link.last_tlm=self.now
                with patch('builtins.print'):ui.tick('w')
            self.assertEqual(c.spikes.clean,0)
            for _ in range(2):self.pump(ui,'w')
            self.assertEqual(tuple(c.cmd),self.p.start)
            self.assertEqual(c.spikes.clean,2)
            self.pump(ui)
            self.assertTrue(c.ready)
            with self.assertRaises(ValueError):c.capture()
            self.pump(ui,'w')
            self.assertEqual(tuple(c.cmd),(51,70,90))

    def test_spike_confirmed_or_coupled_fault(self):
        for fault in ('twice','recurrence','loss','other','wheel','over','stale','stop'):
            self.setUp()
            c=Jog(self.link,self.fb,self.p,self.start)
            ui=self.panel(c)
            for _ in range(15): self.pump(ui)
            self.pump(ui,pose=(1000,1440,2100))
            if fault=='recurrence':
                for _ in range(3):self.pump(ui)
            count=len(self.sent)
            if fault=='stop':
                self.pump(ui,'x')
                self.assertTrue(ui.done)
            else:
                if fault=='wheel':self.link.pwm_l=10
                with self.assertRaises(ValueError,msg=fault):
                    if fault=='loss':self.pump(ui,missing=True)
                    elif fault=='stale':
                        self.now+=.6
                        self.link.last_tlm=self.now
                        ui.tick()
                    elif fault=='other':self.pump(ui,pose=(1020,1400,2100))
                    elif fault=='over':self.pump(ui,pose=(1000,0,2100))
                    else:self.pump(ui,pose=(1000,1440,2100))
                self.assertTrue(c.stopped)
            self.assertEqual(count,len(self.sent))

    def test_no_filter_for_unverified_or_moving_axis(self):
        for value in [(1000,1491,2100),(990,1400,2100),(1000,1440,2130),(1000,0,2100)]:
            self.setUp()
            c=Jog(self.link,self.fb,self.p,self.start)
            for _ in range(15):self.step(c)
            self.step(c,key='w')
            count=len(self.sent)
            with self.assertRaises(ValueError):self.step(c,value)
            self.assertEqual(count,len(self.sent))

    def test_no_queued_jog_after_gap(self):
        c=Jog(self.link,self.fb,self.p,self.start)
        ui=self.panel(c)
        for _ in range(8):self.pump(ui)
        self.assertTrue(c.ready)
        self.pump(ui,'w',missing=True)
        self.pump(ui,'c')
        self.pump(ui,'s')
        self.assertIsNone(ui.gap.since)
        self.assertEqual(tuple(c.cmd),self.p.start)
        with self.assertRaises(ValueError):c.capture()
        self.pump(ui,'w')
        self.assertEqual(c.cmd,[51,70,90])

    def test_real_fault_during_gap(self):
        for fault in ('drift','wheel','timeout','watchdog','stall','stop'):
            self.setUp()
            c=Jog(self.link,self.fb,self.p,self.start)
            ui=self.panel(c)
            for _ in range(4):self.pump(ui)
            self.pump(ui,missing=True)
            if fault=='wheel':self.link.pwm_l=5
            if fault=='watchdog':self.link.status=ST_NO_CMD
            if fault=='stall':self.now+=.25
            if fault=='stop':
                self.pump(ui,'x',missing=True)
            else:
                with self.assertRaises(ValueError,msg=fault):
                    if fault=='drift':self.pump(ui,pose=(1000,1430,2100))
                    else:
                        for _ in range(32):self.pump(ui,missing=True)
            self.assertTrue(ui.done)
            count=len(self.sent)
            self.pump(ui,'w')
            self.assertEqual(len(self.sent),count)

    def test_go_waits_for_explicit_resume(self):
        c=Replay(self.link,self.fb,self.p,(1100,1400,2180),self.start)
        ui=self.panel(c)
        self.pump(ui)
        self.pump(ui)
        self.pump(ui,missing=True)
        previous=list(c.cmd)
        for _ in range(65):self.pump(ui)
        self.assertEqual(previous,c.cmd)
        self.assertIsNotNone(ui.gap.resume_until)
        self.pump(ui,'r')
        for _ in range(6):self.pump(ui)
        self.assertGreater(c.cmd[0],previous[0])

    def test_calibration_steps(self):
        c=Teach(self.link,self.fb,self.p.start,self.start)
        ui=self.panel(c)
        def settle():
            for _ in range(20):self.pump(ui)
            self.assertTrue(c.ready)
        settle()
        self.assertFalse(c.allowed('o'))
        with self.assertRaises(ValueError):c.raw()
        for key in 'wwssccoo':
            self.assertTrue(c.allowed(key))
            self.pump(ui,key)
            self.assertFalse(c.ready)
            settle()
            if key=='w':self.assertFalse(c.allowed('c'))
        p=Profile.load(c.raw())
        self.assertEqual((p.start,p.end),(self.p.start,(52,70,88)))
        self.assertTrue(all(a[4]==70 and a[:3]==(0,0,115) for a in self.sent))

    def test_calibration_refuses_drift(self):
        c=Teach(self.link,self.fb,self.p.start,self.start)
        ui=self.panel(c)
        self.pump(ui)
        with self.assertRaises(ValueError):self.pump(ui,pose=(1000,1440,2100))
        self.assertTrue(c.stopped)
        with self.assertRaises(ValueError):Teach(self.link,self.fb,self.p.start,self.start,free=True)

    def test_free_requires_special_confirmation(self):
        m=runpy.run_path(str(MAIN.parents[1]/'manual'))
        with tempfile.TemporaryDirectory() as tmp,patch.dict(m['console'].__globals__,{'DIR':Path(tmp)}), \
                patch('builtins.input',side_effect=['CAL FREE','YES','X']),patch('builtins.print'):
            m['console'](self.link,self.fb)
            self.assertFalse(self.sent)

    def test_free_calibration_outputs_and_exit(self):
        c=Teach(self.link,self.fb,(90,90,90),self.start,free=True)
        ui=self.panel(c)
        with tempfile.TemporaryDirectory() as tmp,patch.dict(ui.teach.__globals__,{'DIR':Path(tmp)}):
            self.pump(ui,pose=self.p.hold)
            for key in ['','w','w','s','s','c','c','o','o']:
                if key:self.pump(ui,key)
                for _ in range(20):self.pump(ui)
                self.assertTrue(c.ready)
            self.pump(ui,'save')
            self.assertTrue(ui.done)
            self.assertTrue((Path(tmp)/'profile.json').exists())
            self.assertEqual(self.sent[0],(0,0,115,90,90,90))
            self.assertTrue(all(row[4]==90 for row in self.sent))

if __name__=='__main__':unittest.main()
