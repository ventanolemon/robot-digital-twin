"""Read a complete pair of frames already rendered by the simulation worker."""
import base64


def diagnostics(sim):
    from .ring_navigation import red

    with sim.lock:
        views = sim.views
        if not views or not views.frame or views.last_t is None:
            return None
        # CameraViews replaces this dictionary as a whole on every capture.
        # Keep the reference so a later capture cannot mix camera layers.
        images = views.images
        result = dict(scene=sim.scene_id, t=round(views.last_t, 3), frame=views.frame,
                      color='multi' if views.stand else ('red' if views.detector.mask is red else 'green'),
                      grip_px=views.grip_px,
                      pitch=[c['pitch_deg'] for c in sim.br.geo['cameras']])
    frames = {}
    for camera in ('near', 'far'):
        for layer in ('raw', 'overlay', 'mask'):
            key = f'{camera}-{layer}'
            jpeg = images.get(camera if layer == 'raw' else key)
            if not jpeg:
                return None
            frames[key] = base64.b64encode(jpeg).decode('ascii')
    result['frames'] = frames
    return result
