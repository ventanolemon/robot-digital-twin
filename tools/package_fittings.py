"""Collect revision originals and separate printable STLs."""

from pathlib import Path
from zipfile import ZipFile, ZIP_DEFLATED

ROOT = Path(__file__).resolve().parents[1]
CAD = ROOT / 'model/4wd'
SRC = CAD / 'meshes'
REV = CAD / 'revision'
DEST = ROOT / 'out' / '4WD-mounts-13_3.zip'
parts = [
    'tray_uno',
    'tray_pi',
    'tray_pca',
    'pcb_clamp',
    'battery_saddle',
    'shock_front',
    'shock_support',
    'standoff_25',
    'pivot_72',
    'bridge_camera',
    'micro_servo',
    'sonar_fit',
]
count = [1, 1, 1, 12, 1, 2, 2, 4, 2, 1, 4, 1]
if __name__ == '__main__':
    DEST.parent.mkdir(parents=True, exist_ok=True)
    originals = sorted(REV.glob('*.m3d'))
    assert len(originals) == 11
    with ZipFile(DEST, 'w', compression=ZIP_DEFLATED) as z:
        for path in originals:
            z.write(path, 'M3D/' + path.name)
        for i, (p, n) in enumerate(zip(parts, count), 1):
            folder = 'Reference' if p == 'micro_servo' else 'STL'
            z.write(SRC / (p + '.stl'), f'{folder}/{i:02}_{p}_{n}x.stl')
        for p in ['rear_bridge', 'standoff_60', 'Fixed_45', 'sonar_user', 'pop_tube', 'sonar_bolt']:
            z.write(SRC / (p + '.stl'), 'Reference/' + p + '.stl')
        for path in sorted((CAD / 'camera_mount').iterdir()):
            if path.is_file():
                z.write(path, 'camera_mount/' + path.name)
        z.write(REV / 'Сборка.md', 'Сборка.md')
        z.write(ROOT / 'out/mjcf/overview.png', 'Компоновка.png')
        z.write(CAD / 'fittings.json', 'Проверка_STL.json')
        z.write(ROOT / 'out/mjcf/4WD.glb', '4WD.glb')
    with ZipFile(DEST) as z:
        assert z.testzip() is None
        print(DEST, len(z.namelist()))
