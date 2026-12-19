"""JGA25-370B, i=21.3. Millimetres, flange at Z=0, output towards +Z.
https://www.aslongdcmotor.com/photo/aslongdcmotor/document/26544/catalog%20aslong%20motor_PDF00.pdf#page=22
Encoder details schematic. The original ServoMiniArm STL remains intact.
"""
from build_fittings import DIR, save, block, cyl, M, md, tr, np


def fork():
    t = tr.load(DIR/'first_arm.stl')
    # Preserve the pin centres and the 2 mm cheeks. Root is unchanged.
    # Move the elbow crosspiece clear of the folded servo housing.
    y = t.vertices[:,1] - 39.95
    y[(y>87)&(y<91)] -= 16
    y[(y>66)&(y<70)] -= 12
    t.vertices[:,1] = y + 39.95
    z = t.vertices[:,2]
    t.vertices[:,2] = np.interp(z, [-23.05,-21.05,-19.05,-10,10,20.66,24.55],
                                 [-21.65,-19.65,-19.05,-10,10,10.66,14.55])
    save('first_arm_fit', M(md.Mesh(np.array(t.vertices,dtype='f'),np.array(t.faces,dtype='uint32'))))


def motor():
    gear = cyl(0,0,-19,25,19,64) + cyl(0,0,-.1,7,2.6)
    for x in (-8.5,8.5):
        gear -= cyl(x,0,-4,3,5)
    for z in (-16,-3):
        gear -= cyl(0,0,z,26,.35)-cyl(0,0,z-.2,24,.75)
    save('jga25_370b',gear - cyl(0,0,-.1,4.1,3))
    save('jga25_shaft',cyl(0,0,0,4,12)-block(0,2.5,4,5,2,9))
    can = cyl(0,0,-49,24.4,30,64) + cyl(0,0,-50,22,1.1,48)
    for angle in range(0,360,60):
        can -= block(0,12,-47,3,2,5).rotate((0,0,angle))
    save('jga25_can',can)
    pcb = cyl(0,0,-52,22,2,48)
    for x in range(-5,6,2):
        pcb -= cyl(x,7,-53,.95,4,12)
    save('jga25_hall',pcb)
    rotor = cyl(0,0,-58,10,5)+cyl(0,0,-59,2,7)
    for angle in range(0,360,30):
        rotor -= block(0,5,-58.1,.55,1,5.2).rotate((0,0,angle))
    save('jga25_magnet',rotor)


if __name__ == '__main__':
    fork()
    motor()
