import sys, itertools
sys.argv = ["x", "_out/cb_check"]
import canbot_model as M
from manifold3d import Manifold

def about_y(m, p, deg):   # p = (x, z)
    return m.translate([-p[0], 0, -p[1]]).rotate([0, deg, 0]).translate([p[0], 0, p[1]])
def about_z(m, x, deg):
    return m.translate([-x, 0, 0]).rotate([0, 0, deg]).translate([x, 0, 0])

hip_case = M.servo_hip["case"]; knee_case = M.servo_knee["case"]
yaw_case = M.servo_yaw["case"] + M.servo_yaw["boss"]

def leg(theta, yaw, lift, knee):
    hipP = (M.XM, M.HIPZ); kneeP = (M.XM, M.KNZ)
    shin = M.shin + knee_case
    shin = about_y(shin, kneeP, knee)            # +knee folds the shin inward
    thigh = M.thigh + hip_case
    thigh, shin = (about_y(x, hipP, -lift) for x in (thigh, shin))
    coxa = M.coxa
    coxa, thigh, shin = (about_z(x, M.YAWX, yaw) for x in (coxa, thigh, shin))
    return {k: v.rotate([0, 0, theta]) for k, v in dict(coxa=coxa, thigh=thigh, shin=shin).items()}

hub = M.hub + M.U(*[yaw_case.rotate([0, 0, a]) for a in M.LEG_ANGLES]) + M.elec["pcb"]

def check(label, poses, tol=0.3):
    legs = [leg(a, *p) for a, p in zip(M.LEG_ANGLES, poses)]
    bad = []
    for i, L in enumerate(legs):
        for a, b in [("coxa", "thigh"), ("thigh", "shin"), ("coxa", "shin")]:
            v = (L[a] ^ L[b]).volume()
            if v > tol: bad.append(f"L{i} {a}-{b} {v:.1f}")
        for k in L:
            v = (L[k] ^ hub).volume()
            if v > tol: bad.append(f"L{i} {k}-hub {v:.1f}")
    for i, j in itertools.combinations(range(3), 2):
        for a in legs[i]:
            for b in legs[j]:
                v = (legs[i][a] ^ legs[j][b]).volume()
                if v > tol: bad.append(f"L{i}{a}-L{j}{b} {v:.1f}")
    print(f"{label:28s}", "OK" if not bad else "; ".join(bad))
    return bad

for t in [0, .1, .2, .3, .4, .5, .6, .7, .8, .9, 1.0]:
    check(f"fold t={t:.1f} (lift {100*t:.0f})", [(0, 100 * t, 100 * t)] * 3)
for yaw in (25, -25):
    check(f"stand yaw {yaw}", [(yaw, 100, 100)] * 3)
check("stand yaw splay25", [(25, 100, 100), (-25, 100, 100), (0, 100, 100)])
check("stand yaw splay2", [(-25, 100, 100), (25, 100, 100), (25, 100, 100)])
check("swing leg high", [(15, 118, 112), (0, 95, 98), (-10, 100, 100)])
check("crouch", [(0, 110, 120)] * 3)
check("tall", [(0, 85, 80)] * 3)
check("walk mix A", [(20, 112, 108), (-20, 95, 100), (5, 100, 96)])
check("walk mix B", [(-20, 118, 115), (20, 90, 95), (-10, 104, 104)])
check("lift 120 knee 112", [(0, 120, 112), (20, 120, 112), (-20, 120, 112)])
check("lift 120 knee 120", [(0, 120, 120)] * 3)
check("fold staggered", [(0, 30, 60), (0, 70, 40), (0, 100, 30)])
# rev 3.6: corners of the 0..102 deg window a 120 deg servo is guaranteed to reach, and the new stand
check("rev3.6 stand 85/85", [(0, 85, 85)] * 3)
check("rev3.6 window top", [(0, 102, 102)] * 3)
check("rev3.6 lift max, knee 62", [(0, 102, 62)] * 3)
check("rev3.6 knee max, lift 60", [(0, 60, 102)] * 3)
check("rev3.6 stand yaw splay", [(20, 85, 85), (-20, 85, 85), (0, 85, 85)])
