"""Wire routing check (rev 4.0, Feetech SCS0009: the lead leaves the case BOTTOM; serial bus): every lead from its exit to the ring board.

Leg leads run: servo -> cover slot -> anchor at the top of the cover (near the
hinge axis) -> free loop across the joint -> next anchor ... -> hub floor hole
-> up through the ring board's centre hole -> pad.  Free loops are checked over
the full joint range for (a) worst-case length and (b) collisions of a straight
taut lead with the printed parts.
"""
import sys, math, io, contextlib
import numpy as np
sys.argv = ["x", "_out/cb_wire"]
with contextlib.redirect_stdout(io.StringIO()):
    import canbot_model as M
from manifold3d import Manifold

D = math.pi / 180
LEAD = 150.0          # SCS0009 lead length (mm) to the plug (servodatabase / Waveshare: 150 mm; check yours)
STRIP = 5.0           # lost when the plug is cut off and the wire is stripped/soldered
SLACK = 1.10          # 10 % extra on every free loop
BEND = 4.0            # extra per anchor for bends

def rot_y(p, c, deg):   # same convention as Manifold.rotate([0, deg, 0]) about point c=(x,z)
    a = deg * D; x, y, z = p[0] - c[0], p[1], p[2] - c[1]
    return np.array([x * math.cos(a) + z * math.sin(a) + c[0], y, -x * math.sin(a) + z * math.cos(a) + c[1]])
def rot_z(p, cx, deg):
    a = deg * D; x, y, z = p[0] - cx, p[1], p[2]
    return np.array([x * math.cos(a) - y * math.sin(a) + cx, x * math.sin(a) + y * math.cos(a), z])

# ---- anchors (leg frame, can mode). rev 4.0 (SCS0009): the lead leaves the case BOTTOM in the middle, bends flat in the
# 2.5 mm lead bay under the servo and runs out through the channel in the inner wall to the leg's flat inner face (X_IN).
# It is glued up the inner face and crosses each hinge on the inside, next to the axis. Bus wiring: on each thigh's inner
# face, just below the hip axis, the knee lead and the hip lead are spliced into ONE 3-wire leg cable to the hub.
FACEX = M.X_IN - 0.4
# rev 4.1 (official STEP): the lead leaves the FAR END face 0.5-5.5 above the case bottom, turns in the end bay and runs out
# through the inner wall
LY = M.SV_FACE - M.SV_H + (M.SV_LEAD_Z0 + M.SV_LEAD_Z1) / 2  # lead height in Y: middle of the exit notch
def exit_worst(z0):  # the lead leaves the far end face
    return np.array([M.AX, LY, z0 - M.FAR])
def tunnel(z0):      # ...turns in the end bay and runs through the inner wall, out on the inner face
    return np.array([FACEX, LY, z0 + M.SV_LEAD_X])
A_hip  = np.array([FACEX, LY, M.HIPZ - 1.0])                # thigh inner face, right by the hip axis: the splice
A_kn1  = np.array([FACEX, LY, M.KNZ - 1.0])                 # shin inner face (top of the open lead slot), by the knee axis
W_roof = np.array([19.5 * M.S, LY, M.KNZ + 14.3 * M.S])     # knee lead lies on the thigh's 55-deg roof cut from here...
A_kn2  = np.array([FACEX, LY, M.KNZ + 23.3 * M.S])          # ...up to the thigh's inner face
H_hole = np.array([0.0, 0.0, M.ZH])                         # hub floor lead hole (body frame)
BOARD  = 12.0 + (M.BOARD_Z - M.ZH) + 2.0                     # floor hole -> board hole -> bus pads

def in_part(a, b): return float(np.sum(np.abs(np.asarray(b) - np.asarray(a))))   # routed along faces (Manhattan)

def seg_cyl(p, q, r=0.9, trim=2.0):
    p, q = np.asarray(p, float), np.asarray(q, float)
    d = q - p; L = np.linalg.norm(d); u = d / L
    p2 = p + u * trim; L2 = L - 2 * trim
    if L2 <= 0.5: return Manifold()
    c = Manifold.cylinder(L2, r, r, 12)
    # rotate +Z onto u
    z = np.array([0, 0, 1.0]); v = np.cross(z, u); s = np.linalg.norm(v); cth = float(np.dot(z, u))
    if s < 1e-9:
        R = np.eye(3) if cth > 0 else np.diag([1, -1, -1])
    else:
        vx = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
        R = np.eye(3) + vx + vx @ vx * ((1 - cth) / s ** 2)
    T = [[*R[0], p2[0]], [*R[1], p2[1]], [*R[2], p2[2]]]
    return c.transform(T)

def about_y(m, c, deg): return m.translate([-c[0], 0, -c[1]]).rotate([0, deg, 0]).translate([c[0], 0, c[1]])
def about_z(m, x, deg): return m.translate([-x, 0, 0]).rotate([0, 0, deg]).translate([x, 0, 0])

hip_c, knee_c = (M.XM, M.HIPZ), (M.XM, M.KNZ)

# wrapped length of a lead from P to Q that may wrap a knuckle (circle radius R about axis C, in the X-Z plane)
def wrapped(P, Q, C, R):
    P, Q, C = map(lambda v: np.asarray(v, float), (P, Q, C))
    p, q = P[[0, 2]] - C[[0, 2]], Q[[0, 2]] - C[[0, 2]]
    d = q - p; t = np.clip(-np.dot(p, d) / np.dot(d, d), 0, 1)
    straight = np.linalg.norm(Q - P)
    if np.linalg.norm(p + t * d) >= R or np.linalg.norm(p) < R:   # misses the knuckle (or starts on it)
        rp = max(np.linalg.norm(p), R)
        tp = math.sqrt(max(rp * rp - R * R, 0)); tq = math.sqrt(max(np.dot(q, q) - R * R, 0))
        if np.linalg.norm(p + t * d) >= R: return straight
        ang = math.acos(np.clip(np.dot(p, q) / (np.linalg.norm(p) * np.linalg.norm(q)), -1, 1))
        ang -= math.acos(min(R / rp, 1)) + math.acos(min(R / np.linalg.norm(q), 1))
        return tp + tq + R * max(ang, 0) + abs(P[1] - Q[1])
    return straight

# ---- free loop 1: hip anchor (thigh) -> hub floor hole, over lift 0..120 and yaw -25..25
worst1, hits1 = 0, []
for lift in range(0, 121, 10):
    for yaw in (-25, 0, 25):
        a = rot_z(rot_y(A_hip, hip_c, -lift), M.YAWX, yaw)
        hipC = rot_z(np.array([M.XM, 0, M.HIPZ]), M.YAWX, yaw)
        worst1 = max(worst1, wrapped(a, H_hole, hipC, M.KNUCKLE + 0.5))
        seg = seg_cyl(a, H_hole)
        thigh = about_z(about_y(M.thigh, hip_c, -lift), M.YAWX, yaw)
        coxa = about_z(M.coxa, M.YAWX, yaw)
        for nm, part in (("thigh", thigh), ("coxa", coxa), ("hub", M.hub)):
            v = (seg ^ part).volume()
            if v > 0.5:
                # contact inside the knuckle lead groove is an intended wrap, not a pinch
                bb = (seg ^ part).bounding_box(); c = np.array([(bb[0]+bb[3])/2, (bb[1]+bb[4])/2, (bb[2]+bb[5])/2])
                ct = rot_y(rot_z(c, M.YAWX, -yaw), hip_c, lift)
                rho = math.hypot(ct[0] - M.XM, ct[2] - M.HIPZ)
                kind = "wraps knuckle" if (nm == "thigh" and rho < M.KNUCKLE + 0.6 and M.C_LO < ct[1] < M.C_HI) else "BLOCKED"
                hits1.append((lift, yaw, nm, round(v, 1), kind))

# ---- free loop 2: knee anchor (shin) -> waypoint on the thigh's roof cut, over knee 0..120
worst2, hits2 = 0, []
for knee in range(0, 121, 10):
    a = rot_y(A_kn1, knee_c, knee)
    worst2 = max(worst2, wrapped(a, W_roof, np.array([M.AX, 0, M.KNZ]), M.KNUCKLE + 0.5))
    seg = seg_cyl(a, W_roof, trim=1.0)
    shin = about_y(M.shin, knee_c, knee)
    for nm, part in (("thigh", M.thigh), ("shin", shin)):
        x = seg ^ part; v = x.volume()
        if v > 0.5:
            bb = x.bounding_box(); c = np.array([(bb[0]+bb[3])/2, (bb[1]+bb[4])/2, (bb[2]+bb[5])/2])
            rho = math.hypot(c[0] - M.AX, c[2] - M.KNZ)
            cs = rot_y(c, knee_c, -knee)          # contact point back in the shin's own frame
            if nm == "shin" and rho < M.KNUCKLE + 1.5: kind = "wraps knuckle"
            elif nm == "shin" and cs[0] < M.X_IN + 0.8: kind = "lies on the shin's own inner face"
            elif nm == "thigh" and rho > M.KNUCKLE + M.KN_CLR + 1.5: kind = "drapes over the thigh's slot-roof edge (no moving part within reach: not a pinch)"
            else: kind = "BLOCKED"
            hits2.append((knee, nm, round(v, 1), kind))

F1 = worst1 * SLACK; F2 = worst2 * SLACK
hip_in = in_part(exit_worst(M.HIPZ), tunnel(M.HIPZ)) + in_part(tunnel(M.HIPZ), A_hip) + 2 * BEND
kn_in = in_part(exit_worst(M.KNZ), tunnel(M.KNZ)) + in_part(tunnel(M.KNZ), A_kn1) + 2 * BEND
groove = float(np.linalg.norm(A_kn2 - W_roof)) + in_part(A_kn2, A_hip) + 2 * BEND
need_hip = hip_in + BEND                      # to the splice
need_knee = kn_in + F2 + groove + BEND        # to the splice
need_leg = F1 + BOARD + 2 * BEND              # the spliced leg cable: splice -> hub floor hole -> board (new wire)
avail = LEAD - STRIP

# yaw leads: out of the far end, then up to the board
yaw_exit = np.array(M.M_YAW) @ np.array([-M.FAR - 1.0, 0, -M.SV_H + 3.0, 1.0])   # rev 4.1: far-end exit
need_yaw = float(np.hypot(*yaw_exit[:2])) + (M.BOARD_Z - yaw_exit[2]) + 15 + BEND

print(f"free loop leg cable (hip -> hub): taut max {worst1:.1f} mm, with slack {F1:.1f}")
print(f"free loop knee:                   taut max {worst2:.1f} mm, with slack {F2:.1f}")
print(f"hip lead  to the splice needs {need_hip:6.1f} mm of {avail:.0f} usable  -> spare {avail-need_hip:5.1f}")
print(f"knee lead to the splice needs {need_knee:6.1f} mm of {avail:.0f} usable  -> spare {avail-need_knee:5.1f}")
print(f"leg cable splice -> board      {need_leg:6.1f} mm of new 3-wire bus cable (one per leg)")
print(f"yaw lead  to the board  needs {need_yaw:6.1f} mm of {avail:.0f} usable  -> spare {avail-need_yaw:5.1f}")
print("loop-1 collisions:", hits1 or "none")
print("loop-2 collisions:", hits2 or "none")

# ---- bundle cross-sections (SCS0009 lead: 3 conductors, flat ~2.7 x 0.9 mm; bus leg cable the same)
LEAD_W, LEAD_T = 2.7, 0.9
ribbon = LEAD_W * LEAD_T
checks = [
    ("plug passage through the inner wall (hip %.1f x %.1f), 1 lead" % (M.PASS_H_HIP, (M.SV_FACE + M.SV_EAR_Z0 - M.CLR - 8.0 - (M.C_LO + M.FLOOR))), M.PASS_H_HIP * (M.SV_FACE + M.SV_EAR_Z0 - M.CLR - 8.0 - (M.C_LO + M.FLOOR)), 1),   # rev 4.4
    ("hub floor hole d%.0f, 3 leg cables" % (16 * M.S), math.pi * (8 * M.S) ** 2, 3),
    ("ring-board hole d12, 3 leg cables + 3 yaw leads", math.pi * 6 ** 2, 6),
]
print(f"{'far-wall groove (hip servo going in): one 2.7 x 0.9 ribbon in 3.2 x 1.4':52s} play 0.25 / 0.5  OK")
for nm, area, n in checks:
    fill = n * ribbon / area
    print(f"{nm:52s} fill {fill*100:5.1f}%  {'OK' if fill < 0.4 else 'TIGHT'}")
