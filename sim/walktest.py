import math, sys, numpy as np
from canbot_sim import *
import canbot_sim as C
def walk(stand=(85,85), stride=C.GAIT_STRIDE, lift_h=12.7, freq=0.8, secs=6):
    r = Robot(); r.reset_standing_can(); t0 = r.d.time
    while r.d.time - t0 < 1.8: r.step(unfold_pose((r.d.time - t0) / 1.8))
    while r.d.time - t0 < 2.5: r.step(np.tile([0,*stand],3))
    p0 = r.d.xpos[r.hub].copy(); t1 = r.d.time; mn = 1; tq=[]
    while r.d.time - t1 < secs:
        r.step(gait_pose(((r.d.time - t1) * freq) % 1, stride=stride, lift_h=lift_h, stand=stand)); mn = min(mn, r.upright()); tq.append(np.abs(r.actuator_torque()).max())
    dp = (r.d.xpos[r.hub] - p0) * 1000
    return dict(v=round(math.hypot(dp[0], dp[1]) / secs,1), minup=round(mn,3), p95=round(100*np.percentile(tq,95)/0.226), hub=round(r.hub_height()))
for st in [tuple(map(float,a.split(","))) for a in sys.argv[1:]]:
    print(C.L2, st, [round(x,1) for x in stand_geometry(*st)], walk(stand=st), flush=True)
