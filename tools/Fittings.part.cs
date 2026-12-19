using System;
using System.IO;
using System.Linq;
using System.Globalization;
using System.Collections.Generic;
using System.Runtime.InteropServices;
using Kompas6API5;
using Kompas6API2D5COM;
using Kompas6API3D5COM;
using Kompas6Constants3D;
using KompasAPI7;

partial class BuildCAD {
    static KompasObject app;
    static ksDocument3D doc;
    static ksPart part;
    static string folder;
    static readonly double shockL = Math.Sqrt(58*58 + 40*40);
    static string current;
    static int features; static char sketchAxis;
    static readonly Dictionary<string, double[]> boxes = new Dictionary<string, double[]>();
    const int Blue = 0xc98b24, Silver = 0xaaa9a1, Brass = 0x738aab, Dark = 0x515156;

    [STAThread]
    static void Main(string[] args) {
        Console.OutputEncoding = System.Text.Encoding.UTF8;
        CultureInfo.CurrentCulture = CultureInfo.InvariantCulture;
        try {
            Console.WriteLine("Connecting to KOMPAS");
            app = (KompasObject) Activator.CreateInstance(Type.GetTypeFromProgID("KOMPAS.Application.5", true));
            Console.WriteLine("Connected");
            folder = args[0];
            Directory.CreateDirectory(folder);
            if(args.Length<3) Revision();
            else if(args[2]=="photo") PhotoSet();
            Meshes(args[1]);
        } catch(Exception e) { Console.WriteLine(e); Environment.ExitCode=1; }
    }

    static void Check(bool success, string action) {
        if(!success) throw new InvalidOperationException(current + " / " + action);
    }

    static double[] Box() {
        double a,b,c,d,e,f;
        Check(part.GetGabarit(false,false,out a,out b,out c,out d,out e,out f),"bounds");
        return new[]{a,b,c,d,e,f};
    }

    static void Start(string name) {
        current = name;
        features = 0;
        doc = (ksDocument3D) app.Document3D();
        Check(doc.Create(true,true), "new part document");
        part = (ksPart) doc.GetPart((short)Part_Type.pTop_Part);
        part.name = name;
    }

    static void Make(string name, int color, Action build) {
        Console.WriteLine("Build " + name);
        Start(name);
        build();
        var checkBox = Box();
        var bodyCollection = (ksBodyCollection)part.BodyCollection();
        Console.WriteLine("Box " + string.Join(" ", checkBox.Select(d => d.ToString("0.###"))) +
            "; bodies " + (bodyCollection == null ? -1 : bodyCollection.GetCount()));
        Check(checkBox.Zip(checkBox.Skip(3),(a,b)=>a<b).All(ok=>ok),"nonempty solid");
        var cp = (ksColorParam) part.ColorParam();
        cp.color = color;
        part.Update();
        string dest = Path.Combine(folder,name + ".m3d");
        Check(doc.SaveAs(dest), "save " + dest);
        Console.WriteLine("Saved " + dest);
        doc.close();
    }

    static ksEntity New(Obj3dType type, string name) {
        var e = (ksEntity)part.NewEntity((short)type);
        if(e==null) throw new InvalidOperationException(type.ToString());
        e.name = name;
        return e;
    }

    static Obj3dType Base(char axis) {
        if(axis == 'X') return Obj3dType.o3d_planeYOZ;
        if(axis == 'Y') return Obj3dType.o3d_planeXOZ;
        return Obj3dType.o3d_planeXOY;
    }

    static ksEntity Plane(char axis, double offset) {
        var basePlane = (ksEntity)part.GetDefaultEntity((short)Base(axis));
        if(Math.Abs(offset) < 1e-8) return basePlane;
        var entity = New(Obj3dType.o3d_planeOffset, "Плоскость " + axis + " " + offset);
        var def = (ksPlaneOffsetDefinition)entity.GetDefinition();
        Check(def.SetPlane(basePlane),"base plane");
        bool alongPositiveNormal = (axis=='X' ? offset<0 : offset>0);
        def.direction = alongPositiveNormal;
        def.offset = Math.Abs(offset);
        Check(entity.Create(),"plane " + axis + " " + offset);
        return entity;
    }

    static void Ext(string name, char axis, double start, double end, bool cut, Action<ksDocument2D> draw) {
        var plane = Plane(axis,start);
        var sk = New(Obj3dType.o3d_sketch, "Эскиз — " + name);
        var def = (ksSketchDefinition) sk.GetDefinition();
        Check(def.SetPlane(plane),"sketch plane");
        Check(sk.Create(),"sketch " + name);
        sketchAxis=axis; draw((ksDocument2D)def.BeginEdit());
        Check(def.EndEdit(),"close sketch " + name);
        bool forward = axis=='X' ? end<start : end>start;
        if(cut) forward=!forward;
        short direction = (short)(forward ? Direction_Type.dtNormal : Direction_Type.dtReverse);
        double depth = Math.Abs(end-start);
        var ex = New(cut ? Obj3dType.o3d_cutExtrusion : Obj3dType.o3d_bossExtrusion, name);
        if(cut) {
            var op=(ksCutExtrusionDefinition)ex.GetDefinition();
            Check(op.SetSketch(sk),"cut sketch");
            op.directionType=direction;
            Check(op.SetSideParam(forward,(short)End_Type.etBlind,depth,0,false),"cut depth");
        } else {
            var op=(ksBossExtrusionDefinition)ex.GetDefinition();
            Check(op.SetSketch(sk),"boss sketch");
            op.directionType=direction;
            Check(op.SetSideParam(forward,(short)End_Type.etBlind,depth,0,false),"extrusion depth");
        }
        Check(ex.Create(),"feature " + name);
        features++;
    }

    static void Poly(ksDocument2D s, params double[] xy) {
        for(int i=0;i<xy.Length;i+=2) {
            int j = (i+2)%xy.Length;
            Check(s.ksLineSeg(U(xy[i],xy[i+1]),V(xy[i],xy[i+1]),U(xy[j],xy[j+1]),V(xy[j],xy[j+1]),1)!=0,"polygon segment");
        }
    }

    static void Rect(ksDocument2D s, double x1, double y1, double x2, double y2) {
        Poly(s,x1,y1,x2,y1,x2,y2,x1,y2);
    }

    static double U(double u, double v) { return sketchAxis == 'X' ? -v : u; }
    static double V(double u, double v) { return sketchAxis == 'X' ? -u : sketchAxis == 'Y' ? -v : v; }
    static void Circle(ksDocument2D s, double x, double y, double r) {
        Check(s.ksCircle(U(x,y),V(x,y),r,1)!=0,"circle");
    }

    static void Slot(ksDocument2D s, double x, double y, double offset, double r) {
        double a=x-offset,b=x+offset;
        Check(s.ksLineSeg(a,y+r,b,y+r,1)!=0,"slot top");
        Check(s.ksLineSeg(b,y-r,a,y-r,1)!=0,"slot bottom");
        Check(s.ksArcBy3Points(b,y+r,b+r,y,b,y-r,1)!=0,"slot right");
        Check(s.ksArcBy3Points(a,y-r,a-r,y,a,y+r,1)!=0,"slot left");
    }

    static void Cyl(string name,double z0,double z1,double r, double hole=0) {
        Ext(name,'Z',z0,z1,false,s=>{Circle(s,0,0,r); if(hole>0) Circle(s,0,0,hole);});
    }

    static void TestPlanes() {
        foreach(char axis in "ZXY") {
            string key = axis.ToString();
            Make("Test" + key, Blue, ()=>Ext("Test",axis,4,10,false,s=>Rect(s,1,2,3,5)));
        }
    }

    static void Post() {
        Ext("Шестигранник 5,5 под ключ, высота 60",'Z',0,60,false,s=>{
            var p = new double[12];
            for(int i=0;i<6;i++) {
                var a = i * Math.PI/3;
                var r = 2.75/Math.Cos(Math.PI/6);
                p[2*i]=r*Math.Cos(a); p[2*i+1]=r*Math.Sin(a);
            }
            Poly(s,p);
            Circle(s,0,0,1.25);
        });
    }

    static void Bridge(bool front) {
        Ext("Опора кронштейна на нижнем основании", 'Z',0,3,false,s=>{
            if(front) Poly(s,-13,-24,13,-24,13,-17,33,-17,33,17,13,17,13,24,-13,24);
            else Rect(s,-13,-24,13,24);
            foreach (int side in new[]{-1,1}) {
                Circle(s,-9.5,side*20,1.55);
                Circle(s,9.5,side*20,1.55);
                Circle(s,0,side*19,1.55);
                if(front) Circle(s,18,side*12,1.55);
            }
        });
    }
    static void Arm() {
        Ext("Дно U-образного рычага",'Z',-16,-13.7,false,s=>
            Poly(s,-10,3,10,3,14.5,35,14.5,59.5,-14.5,59.5,-14.5,35));
        foreach(int sign in new[]{-1,1}) {
            double a=sign*9.5, b=sign*11.8;
            Ext("Щека рычага " + sign,'X',a,b,false,s=>
                Poly(s,-4,0,-2,-7,4,-15.8,58.8,-15.8,59.5,-8,57,4,44,4,23,1,10,2,0,4));
        }
        Ext("Фланец мотора",'Y',57,59.5,false,s=>
            Poly(s,-14.5,-16,14.5,-16,14.5,1.5,10,6,-10,6,-14.5,1.5));
        Ext("Пояс под ось мотора",'Y',56.5,59.5,false,s=>Circle(s,0,-12,7.5));
        Ext("Отверстие оси мотора",'Y',56,60,true,s=>Circle(s,0,-12,4));
        Ext("Отверстия на оси рычага",'X',-13,13,true,s=>Circle(s,0,0,2.1));
        foreach(int sign in new[]{-1,1})
            Ext("Проушина нижнего крепления " + sign,'X',sign*4,sign*6.2,false,s=>
                Poly(s,49,-14,58.8,-14,59,7,58.4,13,53,14,50,10));
        Ext("Отверстия проушин амортизатора",'X',-7,7,true,s=>Circle(s,56,10,1.6));
    }

    static void Lower() {
        Ext("Площадка крепления к нижнему основанию",'Z',-2,0,false,s=>{
            Rect(s,-17,-24,17,24);
            foreach(int x in new[]{-1,1})
                foreach(int y in new[]{-1,1}) Slot(s,x*9.75,y*19.5,0.65,1.8);
        });
        foreach(int sign in new[]{-1,1})
            Ext("Щека опоры шарниров " + sign,'X',sign*13.7,sign*16,false,s=>{
                Poly(s,-22,-0.5,-19,-10,-17,-24,-15,-27,15,-27,17,-24,19,-10,22,-0.5);
                Circle(s,-13,-23,2.1); Circle(s,13,-23,2.1); Circle(s,0,-14,5);
            });
    }

    static void Upper(bool center) {
        Ext("Площадка крепления к верхнему основанию",'Z',-2,0,false,s=>{
            Rect(s,center?-11:-8,center?-28:-23,center?11:8,center?28:23);
            foreach(int y in new[]{-1,1}) {
                if(center) {
                    Circle(s,-7,y*24,1.6);
                    Circle(s,7,y*24,1.6);
                } else Circle(s,0,y*19,1.6);
            }
        });
        foreach(int sign in new[]{-1,1})
            Ext("Щека верхнего крепления " + sign,'X',sign*4,sign*6.25,false,s=>{
                Poly(s,-16,-0.5,-16,-9,-13,-12,13,-12,16,-9,16,-0.5);
                Circle(s,-11,-8,1.6); Circle(s,11,-8,1.6);
            });
    }

    static void ShockBody() {
        Ext("Верхняя проушина",'X',-3,3,false,s=>{
            Poly(s,-2.5,-3.6,2.5,-3.6,4,-2,4,2.2,2.8,5.5,2.8,8.5,-2.8,8.5,-2.8,5.5,-4,2.2,-4,-2);
            Circle(s,0,0,1.6);
        });
        Cyl("Верхняя опора пружины",7.5,11,6.6);
        Cyl("Труба амортизатора",10.8,42,4.35);
        Cyl("Нижняя втулка корпуса",40.5,46,5.3);
        Ext("Канал штока",'Z',47,17,true,s=>Circle(s,0,0,2.15));
    }

    static void ShockRod() {
        Ext("Нижняя проушина",'X',-3,3,false,s=>{
            double z=shockL;
            Poly(s,-2.5,z+3.6,2.5,z+3.6,4,z+2,4,z-2.2,2.8,z-5.5,2.8,z-9,-2.8,z-9,-2.8,z-5.5,-4,z-2.2,-4,z+2);
            Circle(s,0,z,1.6);
        });
        Cyl("Нижняя опора пружины",shockL-11,shockL-8,6.6);
        Cyl("Шток",25,shockL-10.5,1.9);
    }

    static void Spring() {
        Cyl("Условная габаритная оболочка пружины",11,shockL-11,6.1,5.45);
        for(int i=0;i<10;i++) {
            double z=12.4+i*5.0;
            Cyl("Профиль витка " + (i+1),z,z+0.9,6.7,5.9);
        }
    }

    static void Pin() {
        Cyl("Стержень Ø4, длина 33",0,33,2);
        Cyl("Головка",32.7,34.8,3.2);
    }

    static void ShockPin() {
        Cyl("Стержень Ø3, длина 13",0,13,1.5);
        Cyl("Головка",12.7,14.4,2.4);
    }

    static void Meshes(string outdir) {
        Directory.CreateDirectory(outdir);
        foreach(string file in Directory.GetFiles(folder,"*.m3d").OrderBy(p=>p)) {
            current=Path.GetFileNameWithoutExtension(file);
            Console.WriteLine("Export " + current);
            doc=(ksDocument3D)app.Document3D();
            Check(doc.Open(file,true),"reopen");
            part=(ksPart)doc.GetPart((short)Part_Type.pTop_Part);
            Console.WriteLine("Reopened " + string.Join(" ", Box()));
            var dest=Path.Combine(outdir,current+".stl");
                        var param=(ksAdditionFormatParam)doc.AdditionFormatParam();
            param.format=(short)D3FormatConvType.format_STL;
            param.formatBinary=true;
            param.saveResultDocument=false;
            Check(doc.SaveAsToAdditionFormat(dest,param),"STL save");
            Check(File.Exists(dest),"STL created");
            doc.close();
        }
    }

    static readonly int[] sides = {-1,1};
    static void Round(ksDocument2D s,double x,double y,double l,double w,double r) {
        double a=x-l/2,b=x+l/2,c=y-w/2,d=y+w/2,q=r*(1-Math.Sqrt(.5));
        s.ksLineSeg(a+r,c,b-r,c,1);s.ksArcBy3Points(b-r,c,b-q,c+q,b,c+r,1);
        s.ksLineSeg(b,c+r,b,d-r,1);s.ksArcBy3Points(b,d-r,b-q,d-q,b-r,d,1);
        s.ksLineSeg(b-r,d,a+r,d,1);s.ksArcBy3Points(a+r,d,a+q,d-q,a,d-r,1);
        s.ksLineSeg(a,d-r,a,c+r,1);s.ksArcBy3Points(a,c+r,a+q,c+q,a+r,c,1);
    }
    static void Hex(ksDocument2D s,double x,double y,double radius) {
        double[] a=new double[12];
        for(int i=0;i<6;i++) {a[2*i]=x+radius*Math.Cos(i*Math.PI/3); a[2*i+1]=y+radius*Math.Sin(i*Math.PI/3);}
        Poly(s,a);
    }
    static void Add(string name,double z,double end,Action<ksDocument2D> draw) { Ext(name,'Z',z,end,false,draw); }
    static void Cut(string name,double z,double end,Action<ksDocument2D> draw) { Ext(name,'Z',z,end,true,draw); }
    static void Tray(double l,double w,double[] holes,double[] tabs) {
        Add("Основание",0,3.5,s=>Round(s,0,0,l+5,w+1,2));
        Add("Лапки под прижимы",0,3.5,s=>{foreach(double x in tabs)foreach(int i in sides)
              Round(s,x,i*(w/2+4.4),12,16,2.4);});
        Add("Полки кромок платы",3.5,4.9,s=>{foreach(int i in sides)
              Rect(s,-l/2,i*(w/2-2.6),l/2,i*(w/2-.2));});
        Add("Торцевые упоры",3.5,6.3,s=>{foreach(int i in sides)foreach(int j in sides)
              Rect(s,i*(l/2+.5),j*(w/2-8),i*(l/2+2.2),j*(w/2-2));});
        Cut("Окна вентиляции",-1,7,s=>{foreach(double f in new[]{-.28,0,.28})
              Round(s,l*f,0,l*.2,w-17,2.8);});
        Cut("Отверстия под М2,5",-1,7,s=>{foreach(double x in tabs)foreach(int i in sides)
              Circle(s,x,i*(w/2+6),1.45);});
        Cut("Цековки снизу",-1,1.8,s=>{foreach(double x in tabs)foreach(int i in sides)
              Circle(s,x,i*(w/2+6),2.85);});
        double row = w==25 ? 7 : 24;
        Cut("Крепление к шасси М3",-1,7,s=>{foreach(double x in holes)foreach(int i in sides)Circle(s,x,row*i,1.7);});
        Cut("Цековки сверху",7,1.45,s=>{foreach(double x in holes)foreach(int i in sides)Circle(s,x,row*i,3.3);});
    }
    static void Clamp(){
        Add("Башмак",0,2.6,s=>Round(s,0,6,9,11.8,1));
        Add("Стенка",2.6,4.8,s=>Rect(s,-4.5,.1,4.5,2.1));
        Add("Прижим платы",3.08,4.8,s=>Rect(s,-4.5,-1.2,4.5,2.1));
        Cut("Паз регулировки",-1,6,s=>{
            s.ksLineSeg(1.45,4.5,1.45,8.1,1);s.ksArcBy3Points(1.45,8.1,0,9.55,-1.45,8.1,1);
            s.ksLineSeg(-1.45,8.1,-1.45,4.5,1);s.ksArcBy3Points(-1.45,4.5,0,3.05,1.45,4.5,1);
        });
    }
    static void Battery(){
        Add("Лоток",0,5,s=>Round(s,0,0,78,65,3));
        Add("Ограничители",5,11,s=>{foreach(int i in sides)foreach(int j in sides){
            Round(s,i*37.75,j*21,2.4,16,1);Round(s,i*20,j*31.4,18,2.2,1);}});
        Cut("Окна жгутов",-1,6,s=>{foreach(int i in sides)Round(s,i*17,0,22,29,4);});
        Cut("М3 в корпус батареи",-1,6,s=>{foreach(int i in sides)Slot(s,0,i*20,2.5,1.75);});
        Cut("Выборки головок",-1,2.8,s=>{foreach(int i in sides)Slot(s,0,i*20,2.5,3.4);});
        Cut("Крепление к плите",-1,6,s=>{foreach(int i in sides)foreach(int x in new[]{-21,29})Circle(s,x,i*24,1.7);});
        Cut("Ловушки гаек",6,2.25,s=>{foreach(int i in sides)foreach(int x in new[]{-21,29})Hex(s,x,i*24,3.325);});
        Cut("Обход стоек",-1,6,s=>{foreach(int i in sides)Circle(s,.75,i*35,3.9);});
    }
    static void Support(bool front) {
        Add("Опора",0,20,s=>Round(s,0,0,30,10,1.1));
        Cut("Проём пружины",-1,15.9,s=>Rect(s,-7.2,-6,7.2,6));
        Cut("Проём вилки",21,17.9,s=>Rect(s,-8.15,-6,8.15,6));
        Cut("Боковая выборка",21,14,s=>{foreach(int i in sides)Rect(s,-7.2,i*3.2,7.2,i*6);});
        Cut("Крепёж",-1,21,s=>{foreach(int i in sides)Circle(s,i*9.5,0,1.675);Circle(s,0,0,1.75);});
        if(front)Cut("Зазор камеры",21,4.7,s=>Rect(s,13.7,-6,17,6));
    }
    static void Servo(){
        Add("Корпус без ушей",0,21.8,s=>Round(s,-5.3,0,22.8,12.2,1));
        Add("Редуктор",21.8,23.8,s=>Circle(s,0,0,5.95));
        Add("Промежуточный вал",21.8,23.8,s=>Circle(s,-6.3,0,2.9));
        Add("Шлиц",23.8,26.95,s=>Circle(s,0,0,2.425));
        Add("Хвостовик",26.95,28.5,s=>Circle(s,0,0,1.35));
        Cut("Ось винта",29,25.9,s=>Circle(s,0,0,.825));
    }
    static void Revision() {
        Make("01 Uno",Dark,()=>Tray(69,53,new[]{-30.0,20.0},new[]{-16.0,15.0}));
        Make("02 Raspberry Pi 3B+",Dark,()=>Tray(85,56,new[]{-22.0,20.0},new[]{-27.0,27.0}));
        Make("03 PCA9685",Dark,()=>Tray(62,25,new[]{-24.0,24.0},new[]{-14.0,14.0}));
        Make("04 Прижим",Dark,Clamp);
        Make("05 Лоток АКБ",Dark,Battery);
        Make("06 Опора передняя",Dark,()=>Support(true));
        Make("07 Опора задняя",Dark,()=>Support(false));
        Make("08 Стойка 25",Brass,()=>{
            Add("Стойка",0,25,s=>Hex(s,0,0,4.4));
            Cut("Снизу под М3",-1,9,s=>Circle(s,-.5,0,1.25));
            Cut("Сверху под М3",26,16,s=>Circle(s,.5,0,1.25));
        });
        Make("09 Вилка 72",Blue,Lower);
        Make("10 Полка 45",Silver,()=>{
            Bridge(false);
            Add("Перемычка",3,13,s=>Rect(s,11.2,-17,13,17));
            Add("Полка",10,13,s=>Rect(s,11,-17,29,17));
            Cut("Держатель камеры",14,9,s=>{foreach(int i in sides)Circle(s,18,12*i,1.6);});
        });
        Make("11 Микросерво",Dark,Servo);
    }
}


