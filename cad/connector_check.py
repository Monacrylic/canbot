"""rev 4.0 connector / bus-board space check (8 Nov, Sid: "did you account for the wiring and the PCBs from servo to servo?").
Adds keep-out boxes for (A) the thigh bus joint (solder splice or a plug-in Y board) and (B) bus headers on the ring board,
then sweeps the same poses as check_clearance.py.  Connector sizes are envelopes for 2.5 mm pitch 3-pin servo plugs
(Molex 5264 / SCS0009-style); check yours."""
import sys, itertools
sys.argv = ["x", "_out/cb_conn"]
import canbot_model as M
from manifold3d import Manifold
B = M.box

def about_y(m, p, deg): return m.translate([-p[0], 0, -p[1]]).rotate([0, deg, 0]).translate([p[0], 0, p[1]])
def about_z(m, x, deg): return m.translate([-x, 0, 0]).rotate([0, 0, deg]).translate([x, 0, 0])
hip_case = M.servo_hip["case"]; knee_case = M.servo_knee["case"]
yaw_case = M.servo_yaw["case"] + M.servo_yaw["boss"]

def leg(theta, yaw, lift, knee, bump):
    hipP = (M.XM, M.HIPZ); kneeP = (M.XM, M.KNZ)
    shin = about_y(M.shin + knee_case, kneeP, knee)
    thigh = M.thigh + hip_case
    thigh, shin, bump = (about_y(x, hipP, -lift) for x in (thigh, shin, bump))
    coxa = M.coxa
    coxa, thigh, shin, bump = (about_z(x, M.YAWX, yaw) for x in (coxa, thigh, shin, bump))
    return {k: v.rotate([0, 0, theta]) for k, v in dict(coxa=coxa, thigh=thigh, shin=shin, bump=bump).items()}

hub = M.hub + M.U(*[yaw_case.rotate([0, 0, a]) for a in M.LEG_ANGLES]) + M.elec["pcb"]

POSES = [[(0, 100 * t, 100 * t)] * 3 for t in [i / 10 for i in range(11)]] + [
    [(25, 100, 100)] * 3, [(-25, 100, 100)] * 3, [(25, 100, 100), (-25, 100, 100), (0, 100, 100)],
    [(-25, 100, 100), (25, 100, 100), (25, 100, 100)], [(15, 118, 112), (0, 95, 98), (-10, 100, 100)],
    [(0, 110, 120)] * 3, [(0, 85, 80)] * 3, [(20, 112, 108), (-20, 95, 100), (5, 100, 96)],
    [(-20, 118, 115), (20, 90, 95), (-10, 104, 104)], [(0, 120, 112), (20, 120, 112), (-20, 120, 112)],
    [(0, 120, 120)] * 3, [(0, 30, 60), (0, 70, 40), (0, 100, 30)], [(0, 102, 102)] * 3]

def sweep(bump, tol=0.05):
    worst = 0.0; where = ""
    for poses in POSES:
        legs = [leg(a, *p, bump) for a, p in zip(M.LEG_ANGLES, poses)]
        for i, L in enumerate(legs):
            for o in ("coxa", "shin"):
                v = (L["bump"] ^ L[o]).volume()
                if v > worst: worst, where = v, f"own {o} at {poses[i]}"
            v = (L["bump"] ^ hub).volume()
            if v > worst: worst, where = v, f"hub at {poses[i]}"
            for j, L2 in enumerate(legs):
                if j == i: continue
                for o in L2:
                    v = (L["bump"] ^ L2[o]).volume()
                    if v > worst: worst, where = v, f"leg{j} {o} at {poses}"
    return worst, where

# ---- (A) thigh bus joint: a block on the thigh's flat inner face (x = X_IN), protruding h toward the can axis
y0, y1 = M.C_LO + 0.5, M.C_LO + 0.5 + 10.0          # beside the lead path out of the hip servo's channel
z1 = M.HIPZ - 2.0
print("A. thigh bus joint (block on the thigh inner face, 10 mm wide, length along the thigh):")
for name, h, L in [("solder splice in heat-shrink   4 x 18", 4.0, 18), ("2 inline plug pairs (5264)    5 x 14", 5.0, 14),
                   ("Y board + 2 R/A headers       7 x 16", 7.0, 16), ("Y board + 2 vertical headers 11 x 14", 11.0, 14)]:
    blk = B(M.X_IN - h, M.X_IN + 0.01, y0, y1, z1 - L, z1)
    w, where = sweep(blk)
    print(f"  {name:40s} {'FITS' if w < 0.05 else 'HITS'}  (worst overlap {w:.1f} mm3 {where if w >= 0.05 else ''})")
    # also inside the thigh material? (it must sit on the face, not in it)
# ---- (B) ring-board headers: 6 vertical 3-pin headers + mated plug + 6 mm bend room (8 x 5 x 18 keep-out)
z0 = M.BOARD_Z + 1.6
others = M.U(*[v for k, v in M.elec.items() if k != "pcb"]) + M.lid + M.hub
spots = [(24.0, y) for y in (-2.0, 8.0, 18.0)] + [(-26.0, y) for y in (-10.0, 0.0, 10.0)]
print("B. ring-board bus headers (8 x 5 footprint, 18 mm tall keep-out incl. plug and wire bend):")
ok = True
for x, y in spots:
    k = B(x - 2.5, x + 2.5, y - 4.0, y + 4.0, z0, z0 + 18.0)
    v = (k ^ others).volume(); on = (k.project() if False else None)
    import math
    r = max(math.hypot(x + sx * 2.5, y + sy * 4.0) for sx in (-1, 1) for sy in (-1, 1))
    good = v < 0.05 and r < 29.0 * M.S - 1.0
    ok &= good
    print(f"  header at ({x:5.1f},{y:5.1f})  overlap {v:5.2f} mm3  outer corner r {r:4.1f} (board r {29*M.S:.1f})  {'OK' if good else 'NO'}")
hdr = M.U(*[B(x - 2.5, x + 2.5, y - 4.0, y + 4.0, z0, z0 + 18.0) for x, y in spots])
print("  ring-board headers:", "all 6 fit" if ok else "see above")
M.export = None
import trimesh, numpy as np
mm = hdr.to_mesh(); trimesh.Trimesh(np.asarray(mm.vert_properties)[:, :3], np.asarray(mm.tri_verts)).export("_out/headers.stl")
