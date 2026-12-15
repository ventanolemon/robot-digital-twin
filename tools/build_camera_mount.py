"""Fixed Pi Camera v2 brackets, in mm. Run separately from the MuJoCo build.

Python 3.12, cadquery-ocp-novtk==8.0.1.1.0. The local origin is the rear
centre of the foot at shelf level, as in model/4wd/meshes/Fixed_45.stl.
"""
import argparse
from math import cos, radians, sin
from pathlib import Path
from tempfile import TemporaryDirectory

from OCP.BRep import BRep_Tool
from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut, BRepAlgoAPI_Fuse
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakePolygon
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.BRepFilletAPI import BRepFilletAPI_MakeFillet
from OCP.BRepGProp import BRepGProp
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.BRepPrimAPI import BRepPrimAPI_MakeCylinder, BRepPrimAPI_MakePrism
from OCP.Font import Font_FA_Bold
from OCP.GProp import GProp_GProps
from OCP.Graphic3d import Graphic3d_HTA_CENTER, Graphic3d_VTA_CENTER
from OCP.IFSelect import IFSelect_RetDone
from OCP.NCollection import NCollection_String
from OCP.STEPControl import STEPControl_AsIs, STEPControl_Writer
from OCP.StdPrs import StdPrs_BRepFont, StdPrs_BRepTextBuilder
from OCP.StlAPI import StlAPI_Writer
from OCP.TopAbs import TopAbs_EDGE, TopAbs_SOLID
from OCP.TopExp import TopExp, TopExp_Explorer
from OCP.TopoDS import TopoDS
from OCP.gp import gp_Ax2, gp_Ax3, gp_Dir, gp_Pnt, gp_Vec

HERE = Path(__file__).resolve().parent
DEST = HERE.parent / "model/4wd/camera_mount" if HERE.name == "tools" else HERE
ORIGIN = (117, 0, 106)
LENS = (150.78, 0, 120.17)  # model/sim13/cameras.json
FOOT_HOLES = ((6, -12), (6, 12))
PCB_HOLES = [(u, y) for u in (0, 12.5) for y in (-10.45, 10.45)]
FACE, BACK = 0.75, 3.95     # measured from the optical centre toward the board


def parts(shape, kind):
    it = TopExp_Explorer(shape, kind)
    while it.More():
        yield it.Current()
        it.Next()


def edges(shape):
    for item in parts(shape, TopAbs_EDGE):
        edge = TopoDS.Edge(item)
        yield (edge, BRep_Tool.Pnt_s(TopExp.FirstVertex_s(edge)),
               BRep_Tool.Pnt_s(TopExp.LastVertex_s(edge)))


def combine(a, b, *, cut=False):
    op = (BRepAlgoAPI_Cut if cut else BRepAlgoAPI_Fuse)(a, b)
    op.SimplifyResult()
    return op.Shape()


def prism(points, delta, radii=None):
    """Extrude a polygon, rounding the selected corners along the extrusion."""
    wire = BRepBuilderAPI_MakePolygon()
    for p in points:
        wire.Add(gp_Pnt(*p))
    wire.Close()
    face = BRepBuilderAPI_MakeFace(wire.Wire()).Face()
    shape = BRepPrimAPI_MakePrism(face, gp_Vec(*delta)).Shape()
    if not radii:
        return shape
    fillet = BRepFilletAPI_MakeFillet(shape)
    for edge, a, b in edges(shape):
        for i, radius in radii.items():
            p = gp_Pnt(*points[i])
            if (a.Distance(p) < 1e-5 and b.Distance(p.Translated(gp_Vec(*delta))) < 1e-5
                    and not fillet.Contour(edge)):
                fillet.Add(radius, edge)
    return fillet.Shape()


def cylinder(point, axis, diameter, height):
    ax = gp_Ax2(gp_Pnt(*point), gp_Dir(*axis))
    return BRepPrimAPI_MakeCylinder(ax, diameter / 2, height).Shape()


def marking(angle):
    font = StdPrs_BRepFont(NCollection_String("Arial"), Font_FA_Bold, 8.0)
    pen = gp_Ax3(gp_Pnt(9, 0, 2.45), gp_Dir(0, 0, 1), gp_Dir(0, -1, 0))
    text = StdPrs_BRepTextBuilder().Perform(
        font, NCollection_String(f"{angle}°"), pen, Graphic3d_HTA_CENTER, Graphic3d_VTA_CENTER)
    return BRepPrimAPI_MakePrism(text, gp_Vec(0, 0, 1)).Shape()


def build(angle, lens_depth=5.5):
    # u points forward and up along the PCB. n is opposite the viewing ray.
    s, c = sin(radians(angle)), cos(radians(angle))
    normal = (-c, 0, s)

    def point(u, y, n):
        return (LENS[0] - ORIGIN[0] + s*u - c*n, y, LENS[2] - ORIGIN[2] + c*u + s*n)

    def plate(u0, u1, half_width, n0, n1, radii):
        corners = [(u0, -half_width), (u1, -half_width), (u1, half_width), (u0, half_width)]
        return prism([point(u, y, n0) for u, y in corners],
                     [v * (n1 - n0) for v in normal], radii)

    foot = prism([(0, -17, 0), (20, -17, 0), (20, 17, 0), (0, 17, 0)],
                 (0, 0, 3), {0: 3, 3: 3})
    for x, y in FOOT_HOLES:
        foot = combine(foot, cylinder((x, y, -1), (0, 0, 1), 3.4, 5), cut=True)
    foot = combine(foot, marking(angle), cut=True)

    frame = plate(-10, 17, 17, FACE, BACK, {1: 3.5, 2: 3.5})
    window = plate(-6.5, 12, 7.6, FACE-1, BACK+1, dict.fromkeys(range(4), 2.5))
    frame = combine(frame, window, cut=True)
    for u, y in PCB_HOLES:
        pad = cylinder(point(u, y, BACK-0.1), normal, 4.2, lens_depth-BACK+0.1)
        bore = cylinder(point(u, y, FACE-1), normal, 2.5, lens_depth-FACE+2)
        frame = combine(combine(frame, pad), bore, cut=True)

    # The ribs stay outside the camera and cable. Each overlaps both plates.
    for side in (-1, 1):
        y = side * 13.5
        delta = (0, side * 3.5, 0)
        profile = [(8, y, 0), (20, y, 0), point(4.5, y, FACE), point(4.5, y, BACK),
                   point(-11.8, y, BACK), (10.6, y, 3), (8, y, 3)]
        rib = prism(profile, delta, {4: 4, 5: 2.5})
        slot = [(15, 4), (20.7, 4), (26.35, 9.35), (20.75, 9.35)]
        relief = prism([(x, 12*side, z) for x, z in slot], (0, 6*side, 0),
                       dict.fromkeys(range(4), 1.3))
        foot = combine(foot, combine(rib, relief, cut=True))
    body = combine(foot, frame)
    # Follow the tangent contours around the outside and the two relief slots.
    # Exclude seams where the rear and nose corner radii meet the flat sides.
    blend = BRepFilletAPI_MakeFillet(body)
    for edge, a, b in edges(body):
        if abs(abs(a.Y()) - 17) < 1e-5 and abs(a.Y() - b.Y()) < 1e-5:
            dx, dz = b.X() - a.X(), b.Z() - a.Z()
            if abs(dx) > 1e-5 and abs(s*dx + c*dz) > 1e-5 and not blend.Contour(edge):
                blend.Add(0.5, edge)
    body = blend.Shape()
    solids = list(parts(body, TopAbs_SOLID))
    if len(solids) != 1 or not BRepCheck_Analyzer(body).IsValid():
        raise ValueError(f"Invalid solid at {angle}°")
    return solids[0]


def export(solid, path):
    # Keep the previous pair intact if either CAD exporter fails.
    with TemporaryDirectory(dir=path.parent) as tmp:
        step, stl = (Path(tmp) / (path.name + suffix) for suffix in (".step", ".stl"))
        writer = STEPControl_Writer()
        if (writer.Transfer(solid, STEPControl_AsIs) != IFSelect_RetDone or
                writer.Write(str(step)) != IFSelect_RetDone):
            raise RuntimeError("STEP export failed")
        BRepMesh_IncrementalMesh(solid, 0.015, False, 0.16, False)
        mesh = StlAPI_Writer()
        mesh.ASCIIMode = False
        if not mesh.Write(solid, str(stl)):
            raise RuntimeError("STL export failed")
        for file in (step, stl):
            file.replace(path.parent / file.name)
    mass = GProp_GProps()
    BRepGProp.VolumeProperties_s(solid, mass)
    print(f"{path.name}: {mass.Mass():.1f} mm^3")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=DEST)
    parser.add_argument("--angles", type=int, nargs="+", choices=range(66, 71), default=[66, 68, 70])
    parser.add_argument("--lens-depth", type=float, default=5.5,
                        help="Distance in mm from the front PCB surface to the optical centre")
    args = parser.parse_args()
    if not 4.5 <= args.lens_depth <= 7.5:
        parser.error("lens depth must be between 4.5 and 7.5 mm")
    args.out.mkdir(parents=True, exist_ok=True)
    for tilt in args.angles:
        export(build(tilt, args.lens_depth), args.out / f"Fixed_{tilt}")
