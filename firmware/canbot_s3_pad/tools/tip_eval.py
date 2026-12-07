import sys, os, math, numpy as np
SIM = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "..", "sim")   # the repo's sim/ folder
sys.path.insert(0, SIM); os.chdir(SIM)
from canbot_sim import Robot, CAN, STAND, unfold_pose, keyframe_pose, tip_pose, safe_pose

def stand_robot(**kw):
    r = Robot(**kw); r.reset_standing_can()
    t0 = r.d.time
    while r.d.time - t0 < 2.0: r.step(unfold_pose((r.d.time - t0) / 1.5))
    while r.d.time - t0 < 3.0: r.step(STAND)
    return r

def run(pose_fn, secs=3.0, **kw):
    r = stand_robot(**kw)
    up0 = r.upright(); t0 = r.d.time; ups = []
    while r.d.time - t0 < secs:
        r.step(pose_fn(r.d.time - t0)); ups.append(r.upright())
    vmin = r.supply.v_min if r.supply else 6
    return dict(up_start=up0, up_end=r.upright(), up_min=min(ups), vmin=vmin, ipeak=r.supply.i_peak if r.supply else 0)

if __name__ == "__main__":
    print("current tip:", run(lambda t: tip_pose(t)))
