"""Photo revision in mm. Keep the unmodified user plate, legacy fork and lever files."""
from build_fittings import DIR, save, block, cyl, M, md, tr, np, audit, json

def cheek(points, x0, x1):
    # Local drawing is the YZ profile.
    return md.CrossSection(np.array([points]),md.FillRule.EvenOdd).extrude(x1-x0).rotate((90,0,90)).translate((x0,0,0))

def through(y,z,d):
    return cyl(0,0,0,d,40,48).rotate((0,90,0)).translate((-20,y,z))

def base(z):
    p=block(0,0,z,26,47,2)
    for i in (-1,1):
        p-=block(0,i*20,z-1,14,12,4)
        for j in (-1,1):
            p-=cyl(9.5*i,20*j,z-1,3.3,4)
    return p

def tower():
    t=base(0)
    pts=[(-12,1.5),(-11,6),(-14.5,11),(-14.5,13.4),(-12.5,15.5),
         (12.5,15.5),(14.5,13.4),(14.5,11),(11,6),(12,1.5)]
    for x in (-6.1,4):
        t+=cheek(pts,x,x+2.1)
    for y in (-11,11):
        t-=through(y,12,3.3)
    save('axle_tower',t)

def saddle():
    p=base(-2)
    pts=[(-17,-1.5),(-19.8,-23),(-19,-25.5),(-17,-27),(17,-27),
         (19,-25.5),(19.8,-23),(17,-1.5)]
    for i in (-1,1):
        p+=block(i*14.25,0,-2,3.5,34,2)
        x=14.85*i
        p+=cheek(pts,x-1.15,x+1.15)
    p-=through(0,-12.5,10.4)
    for y in (-13,13):
        p-=through(y,-23,4.2)
    save('axle_saddle',p)

def camera():
    p=block(19.5,0,30,19,34,3)
    for i in (-1,1):
        p+=block(12.05,i*13,2,3.1,6,28.5)
        p+=block(10,i*17.7,2,6,11.4,2.5)
        p-=cyl(9.5,i*20,1,3.3,5)
        p-=cyl(18,i*12,29,3.2,5)
    save('camera_shoe',p)

def bolt(name,seat):
    # Z=0 is the plate top, nut seats 4 mm below it. Smooth thread envelope.
    p=cyl(0,0,-7.2,2.7,seat+7.3)
    p+=cyl(0,0,seat,5.3,2.25)
    p-=cyl(0,0,seat+1,2.8,2,6)
    p+=cyl(0,0,-6.4,6.1,2.4,6)
    save(name,p)

def arm():
    t=tr.load(DIR/'first_arm_fit.stl')
    # Displace only the spline-side cheeks. Keep both bearing centres and wall thickness.
    t.vertices[t.vertices[:,2]>10.3,2]+=5
    save('first_arm_gap5', M(md.Mesh(np.array(t.vertices,dtype='f'),np.array(t.faces,dtype='uint32'))))
    # The head sits on the outside of the fork. The nut occupies part of the 5 mm air gap.
    stud=cyl(0,0,-23.4,5.2,1.75)+cyl(0,0,-22,2.7,9)
    stud+=cyl(0,0,-15.75,6,2.3,6)
    stud-=cyl(0,0,-24,2.8,1.65,6)
    save('servo_pivot_bolt',stud)

if __name__=='__main__':
    tower()
    saddle()
    camera()
    bolt('axle_bolt',2)
    bolt('camera_bolt',4.5)
    arm()
    (DIR.parent/'photo_dimensions.json').write_text(json.dumps(audit,indent=2))
