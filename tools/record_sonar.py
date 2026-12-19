"""Reproduce the two 13_3 approaches in MuJoCo, with camera and physical telemetry."""
from pathlib import Path
import argparse
import io
import json
import sys
import textwrap

import imageio_ffmpeg as ff
import mujoco as mj
import numpy as np
from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from twin.stack13 import Stack13, build_bridge
from twin.sonar13 import CALIB


def record(pre, end, mode):
    out = ROOT/'out'/'sonar'
    out.mkdir(parents=True,exist_ok=True)
    name = 'approach_' + str(pre)
    if mode != 'normal':
        name += '_' + mode
    spec = json.loads((CALIB/'scene.json').read_text(encoding='utf-8'))
    br = build_bridge('v6',[spec],test=True)
    stack = Stack13(br,pre_m=pre/1000,contact=mode in ('contact','loaded'),compensate=mode=='loaded')
    if mode == 'tight':
        stack.robot.auto.grasp.calib.grip_closed = 118
    manual = dict(vl=0,vr=0,th=list(stack.robot.arm))
    m,d = br.m,br.d
    camera = mj.MjvCamera()
    mj.mjv_defaultCamera(camera)
    camera.azimuth,camera.elevation = 118,-20
    writer = ff.write_frames(str(out/(name+'.mp4')), (1280,720), fps=10,codec='libx264',
                             quality=8,output_params=['-movflags','+faststart','-threads','2'])
    writer.send(None)
    fonts = [ImageFont.truetype('C:/Windows/Fonts/'+file+'.ttf',sz)
             for file,sz in [('segoeui',19),('segoeuib',23),('segoeuib',30)]]
    rows = []
    peak = 0.
    try:
        with mj.Renderer(m,height=600,width=800) as renderer:
            for i in range(round(end/.002)):
                if i == 200:
                    stack.command('start')
                stack.step(manual)
                br.step()
                xyz = np.asarray(br.body_pos('target_0'))*1000
                peak = max(peak,float(xyz[2]))
                if i%50:
                    continue
                q = stack.status()
                if q['error'] or stack.cam.error:
                    raise RuntimeError([q['error'],stack.cam.error])
                a = stack.robot.auto
                row = dict(t=round(br.t,3), state=q['state'],stage=a.state, message=q['message'],
                           feedback=q['measured'],command=list(stack.robot.arm_target),sonar_cm=q['distances'],
                           targets=q['observed'],object_mm=xyz.round(2).tolist(),base_mm=(d.qpos[:2]*1000).round(2).tolist(),
                           bilateral=q['bilateral'],sent=list(stack.robot.arm),correction=q['correction'],peak_mm=round(peak,3),count=stack.mission.collected())
                rows.append(row)
                # Observational camera only. Never feed object or chassis coordinates to the controller.
                camera.lookat[:]=[.5*(d.qpos[0]+xyz[0]/1000)-.025,.5*d.qpos[1],.12]
                camera.distance = .68 + max(0,np.linalg.norm(d.qpos[:2]-xyz[:2]/1000)-.3)
                renderer.update_scene(d,camera=camera)
                im = Image.new('RGB',(1280,720),'#102332')
                im.paste(Image.fromarray(renderer.render()),(0,60))
                if stack.cam.jpeg:
                    im.paste(Image.open(io.BytesIO(stack.cam.jpeg)),(800,60))
                draw=ImageDraw.Draw(im)
                def label(x,y,msg,style=0,color='#f4f8fc'):
                    draw.text((x,y),msg,font=fonts[style],fill=color)
                title = {'normal':'', 'tight':'   /   118°', 'contact':'   /   по контакту', 'loaded':'   /   контакт и −5°'}[mode]
                label(22,12,'4WD   /   13_3    •    Упреждение %d мм'%pre+title,1)
                label(682,14,'%.1f с'%br.t,0,'#83e6cf')
                label(822,12,'Ближняя камера   /   45°',1)
                label(820,428,q['state']+'   ·   '+str(a.state),1,'#83e6cf')
                label(820,469,'Цель в кадре    '+(', '.join('%s  %.1f см'%(o['color'],o['distance_cm']) for o in q['observed']) or 'нет'))
                label(820,505,'Сонары Ц / Л / П    '+'   /   '.join('—' if r==999 else str(r) for r in q['distances'])+'  см')
                label(820,541,'Углы руки    '+('   '.join('%.1f°'%v for v in q['measured']) if q['measured'] else 'опрос'))
                label(820,577,'Высота центра кольца    %.1f мм'%xyz[2],1)
                label(820,619,'Максимум    %.1f мм'%peak,0,'#83e6cf')
                if q['bilateral']:
                    label(1055,619,'Обе губки',0,'#83e6cf')
                for j,line in enumerate(textwrap.wrap(q['message'] or 'Запуск виртуальной электроники',105)[:2]):
                    label(22,665+j*23,line)
                writer.send(im.tobytes())
                if i%500==0:
                    print(pre,i//500,row['stage'],row['message'][:50],row['object_mm'],flush=True)
                if i in (5500,7500,8250,10000):
                    im.save(out/(name+'_'+str(i)+'.jpg'),quality=92)
    finally:
        writer.close()
        stack.close()
        (out/(name+'.json')).write_text(json.dumps(rows,ensure_ascii=False,indent=1),encoding='utf-8')


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('pre',type=int,choices=(50,250))
    parser.add_argument('--seconds',type=float,default=25)
    parser.add_argument('--mode',choices=('normal','contact','tight','loaded'),default='normal')
    args = parser.parse_args()
    record(args.pre,args.seconds,args.mode)

