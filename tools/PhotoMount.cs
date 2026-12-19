using Kompas6API2D5COM;
partial class BuildCAD {
    // The local mating plane is Z=0 on both sheet-metal parts.
    static void Interface(int sign) {
        Ext("Опорная плоскость 19 x 40", 'Z',0,sign*2,false,s=>{
            Poly(s,-13,-23.5,-7,-23.5,-7,-14,7,-14,7,-23.5,13,-23.5,
                   13,23.5,7,23.5,7,14,-7,14,-7,23.5,-13,23.5);
            foreach(int i in sides) foreach(int j in sides) Circle(s,9.5*i,20*j,1.65);
        });
    }

    static void Tower() {
        Interface(1);
        foreach (int side in sides) {
            Ext("Щека амортизаторов "+side,'X',4*side,6.1*side,false,s=>{
                Poly(s,-12,1.5,-11,6,-14.5,11,-14.5,13.4,-12.5,15.5,
                     12.5,15.5,14.5,13.4,14.5,11,11,6,12,1.5);
                foreach(int i in sides) Circle(s,11*i,12,1.65);
            });
        }
    }

    static void Saddle() {
        Interface(-1);
        foreach (int side in sides) {
            Ext("Отгиб "+side,'X',12.5*side,16*side,false,s=>Rect(s,-17,-2,17,0));
            Ext("Боковина "+side,'X',13.7*side,16*side,false,s=>{
                Poly(s,-17,-1.5,-19.8,-23,-19,-25.5,-17,-27,17,-27,19,-25.5,19.8,-23,17,-1.5);
                Circle(s,0,-12.5,5.2);
                foreach(int i in sides) Circle(s,i*13,-23,2.1);
            });
        }
    }

    static void CameraShoe() {
        // Referenced to the upper face of the lower plate, forward axle origin.
        Add("Полка Fixed 45",30,33,s=>{
            Rect(s,10,-17,29,17);
            foreach(int i in sides) Circle(s,18,12*i,1.6);
        });
        foreach(int i in sides){
            Ext("Боковая консоль "+i,'Z',30.5,2,false,s=>Rect(s,10.5,10*i,13.6,16*i));
            Add("Лапка "+i,2,4.5,s=>{
                Rect(s,7,12*i,13,23.4*i);
                Circle(s,9.5,20*i,1.65);
            });
        }
    }

    static void PhotoSet() {
        Make("13 Верхняя скоба",Blue,Tower);
        Make("14 Нижняя вилка",Blue,Saddle);
        Make("15 Консоль камеры",Dark,CameraShoe);
    }
}
