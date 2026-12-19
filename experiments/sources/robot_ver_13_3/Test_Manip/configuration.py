import json
import os
from pathlib import Path

from motion import HOME, limits_from_config, number, validate_pose, wave_steps

ROOT = Path(__file__).resolve().parent


def load_settings(path=None):
    path = Path(path or ROOT / 'settings.json').resolve()
    with path.open(encoding='utf-8-sig') as f:
        cfg = json.load(f)
    for name in ('arm', 'serial', 'test1', 'test2', 'test3', 'teaching'):
        if not isinstance(cfg.get(name), dict):
            raise ValueError(f'Отсутствует раздел {name}')
    arm, t, teaching = cfg['arm'], cfg['test3'], cfg['teaching']
    limits = limits_from_config(arm)
    validate_pose(HOME, limits)
    for name, lo, hi in (('speed_deg_s', 1, 30), ('slow_speed_deg_s', 1, 15),
                         ('settle_s', 0.1, 5), ('hold_s', 0.1, 10)):
        number(arm[name], name, lo, hi)
    for name in ('grip_open', 'grip_closed'):
        number(arm[name], name, *limits[2])
    for name, lo, hi in (('joint_step_deg', 0.1, 5), ('base_power', 1, 20), ('pulse_s', 0.05, 0.3)):
        number(teaching[name], name, lo, hi)
    if int(teaching['base_power']) != teaching['base_power']:
        raise ValueError('base_power должен быть целым')
    for name, lo, hi in (('center_x', 0, 1), ('deadband_x', 0.01, 0.3),
                         ('max_turn_s', 0.05, 1), ('hold_s', 0.1, 10),
                         ('stable_frames', 2, 50), ('stable_time_s', 0.1, 5),
                         ('max_shift', 0.005, 0.2), ('max_frame_age_s', 0.1, 2),
                         ('min_area_px', 1, 1e6)):
        number(t[name], name, lo, hi)
    if t['base_direction'] not in (-1, 1) or isinstance(t['base_direction'], bool):
        raise ValueError('base_direction должен быть -1 или 1')
    if int(t['stable_frames']) != t['stable_frames']:
        raise ValueError('stable_frames должен быть целым')
    if len(t['reach_pose']) != 2:
        raise ValueError('reach_pose: два угла')
    validate_pose((*t['reach_pose'], HOME[2]), limits)
    if not isinstance(cfg['test2']['calibrated'], bool):
        raise ValueError('test2.calibrated должен быть true/false')
    wave_steps(cfg)
    return cfg, path


def save_settings(path, cfg):
    path = Path(path)
    tmp = path.with_suffix('.json.tmp')
    with tmp.open('w', encoding='utf-8', newline='\n') as f:
        json.dump(cfg, f, ensure_ascii=False, indent=2, allow_nan=False)
        f.write('\n')
    os.replace(tmp, path)
