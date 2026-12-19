"""Render isolated parts of the mounted robot, without changing simulation assets."""
from check_fittings import ROOT, MuJoCoBridge, np
import mujoco as mj
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import re

out=ROOT/'out/mjcf'
out.mkdir(parents=True,exist_ok=True)
br=MuJoCoBridge(contacts=True)
m,d=br.m,br.d
d.joint('lower_joint').qpos[0]=0
d.joint('middle_joint').qpos[0]=np.pi/2
mj.mj_forward(m,d)
original=m.geom_rgba.copy()
m.vis.headlight.ambient[:]=.58
m.vis.headlight.diffuse[:]=.34
m.vis.headlight.specular[:]=.13
m.site_rgba[:,3]=0
m.light_castshadow[:]=0
camera=mj.MjvCamera()
mj.mjv_defaultCamera(camera)
fig=plt.figure(figsize=(16,11),facecolor='white')
def label(x,y,t,size,bold=False,c='#163445'):
    fig.text(x,y,t,size=size,weight='bold' if bold else 'normal',color=c)
label(.036,.935,'4WD    /    Крепление подвески и посадка MG90S',25,True)
label(.038,.896,'Виды из MuJoCo     •     Для обзора часть деталей скрыта     •     Размеры в миллиметрах',13,c='#40647b')

def view(i,title,caption,keep,focus,dist,el,az,explode=False):
    m.geom_rgba[:,3]=original[:,3]
    for j in range(m.ngeom):
        if not re.match(keep,m.geom(j).name):
            m.geom_rgba[j,3]=0
    camera.lookat[:]=focus
    camera.distance=dist
    camera.elevation=el
    camera.azimuth=az
    renderer.update_scene(d,camera=camera)
    for g in renderer.scene.geoms:
        if g.objtype!=mj.mjtObj.mjOBJ_GEOM or not re.match(keep,m.geom(g.objid).name):
            g.rgba[3]=0
    if explode:
        for g in renderer.scene.geoms:
            if g.objtype==mj.mjtObj.mjOBJ_GEOM:
                g.pos[2]+=dict(shock_bracket_3=.016,pivot_bracket_3=-.022,camera_shoe=.036).get(
                    m.geom(g.objid).name,.053 if m.geom(g.objid).name.startswith('axle_bolt') else 0)
    pic=renderer.render()
    renderer.enable_segmentation_rendering()
    mask=renderer.render()[:,:,0]
    renderer.disable_segmentation_rendering()
    pic[(mask<0) | (np.max(pic,axis=2)<10)]=[236,242,246]
    x,y=.036+.475*(i%2),.492-.415*(i//2)
    ax=fig.add_axes([x,y,.451,.328])
    ax.imshow(pic)
    ax.axis('off')
    label(x,y+.344,title,16,True)
    label(x,y-.025,caption,11,c='#31536a')

with mj.Renderer(m,height=550,width=1100) as renderer:
    view(0,'01    Задняя подвеска','Плита на высоте 71–73 мм. Оси амортизаторов на высоте 85 мм.',
         'lower_plate|shock_bracket_1|pivot_bracket_1|axle_bolt_1|pivot_pin_1|shock_.*_1_|spring_visual_1|arm_1',
         [-.105,0,.057],.124,-10,5)
    view(1,'02    Передний узел в разнесённом виде','Консоль камеры и верхняя скоба над плитой. Вилка под плитой.',
         'lower_plate|shock_bracket_3|pivot_bracket_3|axle_bolt_3|camera_shoe',
         [.107,0,.085],.175,-13,151,True)
    view(2,'03    Плечо','Зазор 5 мм вдоль оси от дна кармана до задней стенки сервопривода.',
         'link1_geom|base_attach|servo_lower|servo_pivot_shoulder',
         d.body('link1').xpos-[-.003,0,.005],.059,-59,180)
    view(3,'04    Локоть','Зазор 5 мм. Часть зазора занимает крепёж ответной оси.',
         'link1_geom|link2_geom|servo_middle|servo_pivot_elbow',
         d.body('link2').xpos+[.006,0,0],.052,-87,180)
fig.savefig(out/'photo_review.png',dpi=145)
fig.savefig(ROOT/'out/photo_thumb.png',dpi=60)
plt.close(fig)
