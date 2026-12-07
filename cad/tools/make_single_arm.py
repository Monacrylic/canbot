"""Make a single-arm horn from Feetech's ONEARM (double arm) in SC09_ARM.step.
Keeps the hub (splined bore intact) and one arm (+z side in the STEP frame); the other arm is cut flush,
leaving a round back of the hub radius. Outputs STEP (horn-local) + STL."""
import sys
from OCP.STEPControl import STEPControl_Reader, STEPControl_Writer, STEPControl_AsIs
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_SOLID
from OCP.GProp import GProp_GProps
from OCP.BRepGProp import BRepGProp
from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox, BRepPrimAPI_MakeCylinder
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common, BRepAlgoAPI_Fuse
from OCP.gp import gp_Pnt, gp_Ax2, gp_Dir, gp_Trsf, gp_Vec, gp_Ax1
from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.StlAPI import StlAPI_Writer
from OCP.ShapeUpgrade import ShapeUpgrade_UnifySameDomain
src, out_step, out_stl = sys.argv[1:4]
r = STEPControl_Reader(); r.ReadFile(src); r.TransferRoots(); shp = r.OneShape()
ex = TopExp_Explorer(shp, TopAbs_SOLID); arm = None
while ex.More():
    s = ex.Current(); ex.Next()
    g = GProp_GProps(); BRepGProp.VolumeProperties_s(s, g); c = g.CentreOfMass()
    if abs(c.X() + 29.0) < 0.5: arm = s
assert arm is not None
CX, HUB_R = -29.0, 2.95 + 0.01
keep_half = BRepPrimAPI_MakeBox(gp_Pnt(CX - 10, -5, 0.0), gp_Pnt(CX + 10, 10, 25)).Shape()
keep_hub = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(CX, -5, 0), gp_Dir(0, 1, 0)), HUB_R, 15).Shape()
keep = BRepAlgoAPI_Fuse(keep_half, keep_hub).Shape()
one = BRepAlgoAPI_Common(arm, keep).Shape()
u = ShapeUpgrade_UnifySameDomain(one); u.Build(); one = u.Shape()
# horn-local: shaft axis +Z, servo-side face at z = 0, arm along +X  ->  (x, y, z) = (z_s, x_s - CX, 3.3 - y_s)
t1 = gp_Trsf(); t1.SetTranslation(gp_Vec(-CX, -3.3, 0))
t2 = gp_Trsf(); t2.SetRotation(gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(1, 0, 0)), 3.141592653589793 / 2)   # y -> z
one = BRepBuilderAPI_Transform(one, t1, True).Shape()
one = BRepBuilderAPI_Transform(one, t2, True).Shape()
t3 = gp_Trsf(); t3.SetRotation(gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(1, 0, 0)), 3.141592653589793); one = BRepBuilderAPI_Transform(one, t3, True).Shape()
t4 = gp_Trsf(); t4.SetRotation(gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), -3.141592653589793 / 2); one = BRepBuilderAPI_Transform(one, t4, True).Shape()
w = STEPControl_Writer(); w.Transfer(one, STEPControl_AsIs); w.Write(out_step)
BRepMesh_IncrementalMesh(one, 0.01, False, 0.2, True); StlAPI_Writer().Write(one, out_stl)
g = GProp_GProps(); BRepGProp.VolumeProperties_s(one, g); print('volume', round(g.Mass(), 2))
