"""STEP -> one STL per solid (world placement applied) + bbox summary."""
import sys, os
from OCP.STEPControl import STEPControl_Reader
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_SOLID
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.StlAPI import StlAPI_Writer
from OCP.Bnd import Bnd_Box
from OCP.BRepBndLib import BRepBndLib
from OCP.GProp import GProp_GProps
from OCP.BRepGProp import BRepGProp
src, out = sys.argv[1], sys.argv[2]; os.makedirs(out, exist_ok=True)
r = STEPControl_Reader(); r.ReadFile(src); r.TransferRoots(); shp = r.OneShape()
ex = TopExp_Explorer(shp, TopAbs_SOLID); i = 0
while ex.More():
    s = ex.Current(); ex.Next(); i += 1
    BRepMesh_IncrementalMesh(s, 0.02, False, 0.3, True)
    g = GProp_GProps(); BRepGProp.VolumeProperties_s(s, g)
    fn = os.path.join(out, f"s{i:02d}.stl"); StlAPI_Writer().Write(s, fn)
    import trimesh; (x0, y0, z0), (x1, y1, z1) = trimesh.load(fn).bounds
    print(f"s{i:02d} vol {g.Mass():9.1f}  x {x0:7.2f}..{x1:7.2f}  y {y0:7.2f}..{y1:7.2f}  z {z0:7.2f}..{z1:7.2f}")
