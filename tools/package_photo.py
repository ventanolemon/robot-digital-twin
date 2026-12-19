"""CAD exchange bundle for the direct plate mounts."""
from pathlib import Path
from zipfile import ZipFile, ZIP_DEFLATED

ROOT=Path(__file__).resolve().parents[1]
CAD=ROOT/'model/4wd'
DEST=ROOT/'out'/'4WD-photo-mounts.zip'
PARTS=('axle_tower','axle_saddle','camera_shoe','axle_bolt','camera_bolt',
       'first_arm_gap5','servo_pivot_bolt','micro_servo','base_attach','second_arm','Fixed_45')

if __name__=='__main__':
    DEST.parent.mkdir(exist_ok=True)
    originals=sorted((CAD/'photo').glob('*.m3d'))
    assert len(originals)==3
    with ZipFile(DEST,'w',compression=ZIP_DEFLATED) as z:
        for path in originals:
            z.write(path,'M3D/'+path.name)
        for part in PARTS:
            z.write(CAD/'meshes'/(part+'.stl'),'STL/'+part+'.stl')
        z.write(CAD/'photo_dimensions.json','photo_dimensions.json')
        for path in ('out/mjcf/4WD.glb','out/mjcf/photo_review.png','out/photo_audit.json'):
            z.write(ROOT/path,Path(path).name)
        z.write(ROOT/'INTEGRATION.md','INTEGRATION.md')
        guide=(CAD/'photo/Сборка.md').read_text(encoding='utf-8').replace('../../../INTEGRATION.md','INTEGRATION.md')
        z.writestr('Сборка.md',guide.replace('../../../out/mjcf/','').replace(
            '../../../out/','').replace('../photo_dimensions','photo_dimensions'))
    with ZipFile(DEST) as z:
        assert z.testzip() is None
        print(DEST,len(z.namelist()))
