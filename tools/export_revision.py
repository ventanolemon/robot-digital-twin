"""Generate review images and a static GLB of the measured robot."""

from check_fittings import ROOT, bodies, MuJoCoBridge, tr, np
import mujoco as mj
import matplotlib

matplotlib.use('Agg')
import matplotlib.pyplot as plt
import re

out = ROOT / 'out/mjcf'
out.mkdir(parents=True, exist_ok=True)
br = MuJoCoBridge(contacts=True, targets=[{'kind': 'pop_tube', 'pos': (0.37, 0)}])
m, d = br.m, br.d
scene = tr.Scene()
for name, t in bodies(m, d):
    t.apply_scale(0.001)
    t.apply_transform(tr.transformations.rotation_matrix(-np.pi / 2, [1, 0, 0]))
    rgba = m.geom(name).rgba
    if name.startswith('wheel_'):
        # glTF baseColorFactor is linear. The viewer interprets the MuJoCo
        # colours as sRGB, so convert them before packing the PBR material.
        rgb = rgba[:3]
        linear = np.where(rgb <= .04045, rgb / 12.92, ((rgb + .055) / 1.055)**2.4)
        metal = name.endswith(('_rim', '_hardware'))
        material = tr.visual.material.PBRMaterial(
            name='wheel_' + name.split('_')[-1], baseColorFactor=[*linear, rgba[3]],
            roughnessFactor=.29 if metal else .85, metallicFactor=.5 if metal else 0,
        )
        # Keep hard edges at the grooves and smooth shading on the rolled lips.
        t = tr.graph.smooth_shade(t, angle=np.pi / 4)
        t.metadata.pop('original_components', None)
        t.visual = tr.visual.TextureVisuals(material=material)
        _ = t.vertex_normals  # trimesh includes normals in glTF when cached
    else:
        t.visual.face_colors = np.round(255 * rgba).astype(np.uint8)
    scene.add_geometry(t, node_name=name, geom_name=name)
scene.export(str(out / '4WD.glb'))

original = m.geom_rgba.copy()
m.vis.headlight.ambient[:] = 0.53
m.vis.headlight.diffuse[:] = 0.36
m.vis.headlight.specular[:] = 0.12
m.geom('floor').rgba[:] = [0.49, 0.53, 0.58, 1]
m.site_rgba[:, 3] = 0
m.light_castshadow[:] = 0
camera = mj.MjvCamera()
mj.mjv_defaultCamera(camera)
fig = plt.figure(figsize=(16, 11), facecolor='#f6f8fa')
fig.text(0.032, 0.93, '4WD   /   Компоновка по обмерам', size=26, weight='bold', color='#173344')
fig.text(
    0.034,
    0.888,
    'Шасси 280 × 90 мм     •     Колёса Ø72 × 35 мм     •     Стойки 60 и 25 мм     •     МуJoCo   /   13_3',
    size=15,
    color='#35576c',
)


def render(title, caption, rect, hide, focus, dist, el, az, path):
    m.geom_rgba[:, 3] = original[:, 3]
    for i in range(1, m.ngeom):
        if re.match(hide, m.geom(i).name):
            m.geom_rgba[i, 3] = 0
    camera.lookat[:] = focus
    camera.distance = dist
    camera.elevation = el
    camera.azimuth = az
    with mj.Renderer(m, height=700, width=1240) as renderer:
        renderer.update_scene(d, camera=camera)
        buffer = renderer.render()
        plt.imsave(out / path, buffer)
        ax = fig.add_axes(rect)
        ax.imshow(buffer)
        ax.axis('off')
    fig.text(rect[0] + 0.004, rect[1] + rect[3] + 0.012, title, size=16, weight='bold', color='#15384a')
    fig.text(rect[0] + 0.004, rect[1] - 0.018, caption, size=11, color='#284b63')


render(
    '01    Общий вид',
    'Кронштейн под три сонара и гофрированное кольцо Ø27 мм',
    [0.03, 0.496, 0.46, 0.333],
    r'^$',
    [0.106, 0, 0.096],
    0.595,
    -32,
    116,
    'assembly.png',
)
above = 'yaw_plate|arm_base|link|jaw_|base_attach|servo_|bin_|reservoir_|target_'
top = 'upper_plate|tray_pi|tray_pca|pi_|pca_|clip_(screw_)?(pi|pca)|mpu6050|rx_8bitdo|lm2596'
render(
    '02    Верхний ярус',
    'PCA9685 поперёк слева и Raspberry Pi 3B+ справа. Контейнер скрыт.',
    [0.512, 0.496, 0.46, 0.333],
    r'^(?!' + top + r')',
    [0, 0, 0.134],
    0.297,
    -67,
    90,
    'upper.png',
)
render(
    '03    Нижний ярус',
    'Arduino Uno с Motor Shield сзади, лоток АКБ ближе к камерам.',
    [0.03, 0.077, 0.46, 0.333],
    above + '|' + top,
    [0.014, 0, 0.067],
    0.369,
    -64,
    90,
    'lower.png',
)
render(
    '04    Опоры и крепления',
    'Четыре скользящих прижима на каждой плате. Спереди виден паз под плиту.',
    [0.512, 0.077, 0.46, 0.333],
    r'^(?!tray_|clip_|battery_saddle|sonar_|axle_bolt_|camera_shoe|shock_bracket_|servo_pivot_|bin_post_|standoff_|cam_mount|pivot_bracket)',
    [0.027, 0, 0.060],
    0.427,
    -32,
    116,
    'fittings.png',
)
fig.savefig(out / 'overview.png', dpi=130)
plt.close(fig)
