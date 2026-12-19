"""Read-only camera inspector for measured 4WD and GitHub experiments."""
import base64
import json
from types import SimpleNamespace
import cv2
import mujoco as mj
from .camera_views import annotate
from .ring_navigation import red, green


class DualView:
    def __init__(self):
        self.model = self.renderer = None

    def close(self):
        if self.renderer is not None:
            self.renderer.close()
            self.renderer = self.model = None

    def capture(self, sim):
        with sim.lock:
            bridge = sim.br
            model = bridge.m
            pose = bridge.d.qpos.copy()
            blocks = bridge.d.mocap_pos.copy()
            rotations = bridge.d.mocap_quat.copy()
            stamp = bridge.t
            scene = sim.scene_id
            color = sim.params.get('color', 'green')
            if getattr(bridge, 'oval', False) or (not sim.collection and not sim.replay and sim.params['kind'] == 'reference'):
                color = 'red'
        if self.model is not model:
            self.close()
            self.data = mj.MjData(model)
            self.renderer = mj.Renderer(model, height=360, width=480)
            self.model = model
        self.data.qpos[:] = pose
        self.data.mocap_pos[:] = blocks
        self.data.mocap_quat[:] = rotations
        mj.mj_forward(model, self.data)
        detector = SimpleNamespace(mask=red if color == 'red' else green)
        frames = {}
        for label in ('near','far'):
            self.renderer.update_scene(self.data, camera='cam_'+label)
            raw = cv2.cvtColor(self.renderer.render(), cv2.COLOR_RGB2BGR)
            overlay, mask = annotate(detector, raw, label, None)
            for layer, pixels in [('raw',raw), ('overlay',overlay), ('mask',mask)]:
                ok, jpg = cv2.imencode('.jpg', pixels, [cv2.IMWRITE_JPEG_QUALITY, 88])
                if not ok:
                    raise ValueError('Не удалось закодировать кадр')
                frames[label+'-'+layer] = base64.b64encode(jpg).decode('ascii')
        return json.dumps(dict(scene=scene, t=round(stamp,3), frames=frames, color=color,
                               pitch=[c['pitch_deg'] for c in bridge.geo['cameras']])).encode()
