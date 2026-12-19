"""Render the unified medium-flex recording using the actual joint states."""
import argparse
import sys
from pathlib import Path
import numpy as np
import mujoco as mj
from PIL import Image, ImageDraw, ImageFont

APP = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(APP))
from twin.collection import Replay, build_scene
from twin.oval import in_bin

OUT=APP.parent/'reports'
def font(size,bold=False):
    for name in (('segoeuib.ttf' if bold else 'segoeui.ttf'),('DejaVuSans-Bold.ttf' if bold else 'DejaVuSans.ttf')):
        try:
            return ImageFont.truetype(name,size)
        except OSError:
            pass
    return ImageFont.load_default(size=size)

def run(video):
    br=build_scene(flex=True)
    rep=Replay('flex-medium',br)
    m,d=br.m,br.d
    m.vis.headlight.ambient[:]=.51
    m.vis.headlight.diffuse[:]=.39
    m.vis.headlight.specular[:]=.12
    m.geom('floor').rgba[:]=[.63,.69,.74,1]
    m.site_rgba[:,3]=0
    m.light_castshadow[:]=0
    cam=mj.MjvCamera()
    mj.mjv_defaultCamera(cam)
    def frame(i,closeup=False):
        rep.seek(i*rep.dt)
        cam.lookat[:]=[.048,0,.146]
        cam.distance=.529
        cam.elevation=-22
        cam.azimuth=117
        if closeup:
            if i<200:
                cam.lookat[:]=[.201,.018,.055]
                cam.distance=.208
                cam.elevation=-18
                cam.azimuth=145
            elif i<300:
                cam.lookat[:]=[.159,0,.172]
                cam.distance=.408
                cam.azimuth=140
            elif i<450:
                cam.lookat[:]=[.096,0,.232]
                cam.distance=.398
                cam.elevation=-25
                cam.azimuth=68
            else:
                cam.lookat[:]=[.018,0,.195]
                cam.distance=.232
                cam.elevation=-65
                cam.azimuth=108
        renderer.update_scene(d,camera=cam)
        return Image.fromarray(renderer.render())
    with mj.Renderer(m,height=480,width=832) as renderer:
        sheet=Image.new('RGB',(1744,1226),'#f4f7fa')
        draw=ImageDraw.Draw(sheet)
        draw.text((30,18),'4WD   /   Укладка гибкого кольца',font=font(43,True),fill='#142f49')
        draw.text((32,81),'MuJoCo     •     Лаборатория GitHub     •     Трубка Ø21 мм     •     Средняя жёсткость     •     16 секций',font=font(25),fill='#36576d')
        for n,i in enumerate((177,272,406,len(rep.frames)-1)):
            x=28+856*(n%2)
            y=143+540*(n//2)
            sheet.paste(frame(i,True),(x,y))
            draw.text((x+3,y+486),f'{rep.position:05.2f} с    /    '.replace('.',',')+rep.phase,font=font(26,True),fill='#15344b')
        assert in_bin(br)
        sheet.save(OUT/'trial.png')
        sheet.resize((872,613),Image.Resampling.LANCZOS).save(OUT/'trial_preview.png')
        if video:
            import imageio_ffmpeg as ff
            writer=ff.write_frames(str(OUT/'trial.mp4'),(832,544),fps=25,quality=8,codec='libx264',output_params=['-movflags','+faststart'])
            writer.send(None)
            title,number=font(21,True),font(18)
            try:
                for i in range(len(rep.frames)):
                    img=Image.new('RGB',(832,544),'#112338')
                    img.paste(frame(i, i>460),(0,0))
                    panel=ImageDraw.Draw(img)
                    panel.text((18,495),rep.phase,font=title,fill='#ffffff')
                    panel.text((812,497),('Ø21 мм   /   %.2f с'%rep.position).replace('.',','),anchor='ra',font=number,fill='#83e5cf')
                    panel.rectangle((0,540,832*i/(len(rep.frames)-1),543),fill='#83e5cf')
                    writer.send(img.tobytes())
                for _ in range(25):
                    writer.send(img.tobytes())
            finally:
                writer.close()
    rep.close()

if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('--video',action='store_true')
    run(p.parse_args().video)
