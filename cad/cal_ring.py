"""CanBot rev 4.2: calibration ring (print 2).

Two of these slid over the folded robot hold it at exactly the can shape (every leg skin on the Ø84.1 circle), which is
the zero pose for all nine joints. The calibration step in firmware/canbot_bus_setup reads the servo positions while the
rings are on. Nothing on the folded robot sticks out past RO = 42.05 (checked on out/canbot_assembly_can_mode.stl: max
radius 42.05 at every height), so a ring slides over the whole can from the foot end.

  python cal_ring.py out/print      -> CAL_ring_x2.stl (flat, either face down, no supports)
"""
import os, sys, math
import numpy as np, trimesh
from manifold3d import Manifold

RO = 42.05          # can radius (canbot_model.py)
CLR = 0.5           # radial clearance: slides on by hand, holds the legs to ~0.2 deg (lift/knee) and ~1 deg (yaw)
WALL = 2.4
HT = 10.0
CH = 1.0            # 45-degree lead-in chamfer inside both edges (also eats the first layer's elephant foot)
GRIP = 6            # small outside bumps to pull the ring off with a fingernail
SEG = 256

def ring():
    ri, ro = RO + CLR, RO + CLR + WALL
    body = Manifold.cylinder(HT, ro, ro, SEG) - Manifold.cylinder(HT + 2, ri, ri, SEG).translate([0, 0, -1])
    cone_lo = Manifold.cylinder(CH + 0.01, ri + CH, ri, SEG).translate([0, 0, -0.005])
    cone_hi = Manifold.cylinder(CH + 0.01, ri, ri + CH, SEG).translate([0, 0, HT - CH - 0.005])
    body = body - cone_lo - cone_hi
    for i in range(GRIP):
        a = 2 * math.pi * i / GRIP
        bump = Manifold.cylinder(HT, 1.6, 1.6, 32).translate([ro * math.cos(a), ro * math.sin(a), 0])
        body = body + bump
    return body

def save(m, path):
    mesh = m.to_mesh()
    t = trimesh.Trimesh(np.asarray(mesh.vert_properties)[:, :3], np.asarray(mesh.tri_verts), process=True)
    assert t.is_watertight
    t.export(path)
    return t

if __name__ == "__main__":
    out = sys.argv[1] if len(sys.argv) > 1 else "out/print"
    os.makedirs(out, exist_ok=True)
    t = save(ring(), os.path.join(out, "CAL_ring_x2.stl"))
    print(f"CAL_ring_x2.stl  ID {2*(RO+CLR):.1f}  OD {2*(RO+CLR+WALL):.1f}  h {HT}  vol {t.volume/1000:.2f} cm3  watertight {t.is_watertight}")
