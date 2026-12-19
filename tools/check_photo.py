"""CAD interference sampling at the four shock units. Distances in mm."""
import json
import manifold3d as md
import mujoco as mj
from check_fittings import ROOT, bodies, MuJoCoBridge, np


def solid(t):
    shape=md.Manifold(md.Mesh(np.array(t.vertices,dtype='f'),np.array(t.faces,dtype='uint32')))
    if shape.is_empty() or shape.status()!=md.Error.NoError:
        raise ValueError(shape.status())
    return shape


def main():
    br=MuJoCoBridge(contacts=True)
    m,d=br.m,br.d
    tags={'lf':'3_left','rf':'3_right','lr':'1_left','rr':'1_right'}
    def span(k):
        return d.site('bottom_'+k).xpos-d.site('top_'+k).xpos
    ref={k:span(k).copy() for k in tags}
    rows=[]
    limit=m.joint('swing_lf').range
    for q in np.linspace(*limit,5):
        for k in tags:
            d.joint('swing_'+k).qpos[0]=q
        mj.mj_forward(m,d)
        for k,r in ref.items():
            v=span(k)
            d.joint('eye_'+k).qpos[0]=np.arctan2(v[2],v[1])-np.arctan2(r[2],r[1])
            d.joint('shock_'+k).qpos[0]=np.linalg.norm(v)-np.linalg.norm(r)
        mj.mj_forward(m,d)
        ts=dict(bodies(m,d))
        fixed={name:solid(t) for name,t in ts.items() if name.startswith((
            'pivot_bracket_','shock_bracket_','camera_shoe','axle_bolt_','lower_plate'))}
        for k,suffix in tags.items():
            rod=d.body('rod_'+k)
            end=rod.xpos+np.linalg.norm(ref[k])*rod.xmat.reshape(3,3)[:,2]
            np.testing.assert_allclose(end,d.site('bottom_'+k).xpos,atol=1e-7)
            row=dict(wheel=k,swing_rad=round(float(q),6),overlaps=[])
            for name in ('arm_', 'shock_body_', 'spring_visual_', 'shock_rod_'):
                part=solid(ts[name+suffix])
                for other,t in fixed.items():
                    common=part^t
                    if common.volume()>.001:
                        row['overlaps'].append(dict(part=name+suffix,other=other,
                            mm3=round(common.volume(),3),
                            bounds_mm=np.round(common.bounding_box(),3).tolist()))
            rows.append(row)
    (ROOT/'out/photo_audit.json').write_text(json.dumps(rows,indent=2))
    print(len(rows),'wheel positions checked')


if __name__=='__main__':
    main()
