"""Stress tests: each behaviour under worse-than-nominal conditions."""
import numpy as np, math, itertools
from canbot_sim import *
from getup_search import make_seq
import getup_eval, paddle_eval

def perturb(r, torque=1.0, friction=None, mass=1.0):
    r.m.actuator_forcerange[:] *= torque
    if friction is not None:
        r.m.geom_friction[0, 0] = friction                    # floor
    r.m.body_mass[:] *= mass; r.m.body_inertia[:] *= mass

CASES = [dict(), dict(torque=0.85), dict(torque=0.75), dict(latency=0.04), dict(friction=0.3), dict(friction=1.0),
         dict(mass=1.1), dict(torque=0.85, latency=0.04, mass=1.1)]

def make(case):
    r = Robot(latency_s=case.get("latency", 0.004)); perturb(r, case.get("torque", 1.0), case.get("friction"), case.get("mass", 1.0)); return r

seq, T = make_seq(np.load("getup_best.npy"))
def getup(case):
    ok = 0; n = 0
    for ad in (1, -1):
        for roll in range(0, 360, 30):
            r = make(case); r.reset_lying(roll, ad); t0 = r.d.time; d0 = r.down_angle()
            while r.d.time - t0 < T + 1.7:
                t = r.d.time - t0; r.step(safe_pose(roles_to_legs(d0, keyframe_pose(t, *(__import__('getup_search').decode(np.load('getup_best.npy'))))) if t < T + 0.2 else STAND))
            ok += r.upright() > 0.95 and r.hub_height() > 50; n += 1
    return f"{ok}/{n}"

def walk(case, secs=8):
    r = make(case); r.reset_standing_can(); t0 = r.d.time
    while r.d.time - t0 < 1.8: r.step(unfold_pose((r.d.time - t0) / 1.8))
    while r.d.time - t0 < 2.5: r.step(STAND)
    p0 = r.d.xpos[r.hub].copy(); t1 = r.d.time; mn = 1
    while r.d.time - t1 < secs: r.step(gait_pose(((r.d.time - t1) * 0.8) % 1)); mn = min(mn, r.upright())
    dp = (r.d.xpos[r.hub] - p0) * 1000
    return f"{math.hypot(dp[0], dp[1]) / secs:.0f} mm/s{'' if mn > 0.9 else ' FELL'}"

def roll(case, secs=6):
    r = make(case); r.reset_lying(30); t0 = r.d.time; prev = r.down_angle(); turned = 0; st = {}
    p = dict(ext=40, yaw=20, T=0.5)
    while r.d.time - t0 < secs:
        r.step(paddle_pose(r.d.time - t0, r.down_angle(), p, st)); da = r.down_angle(); turned += (da - prev + 180) % 360 - 180; prev = da
    return f"{abs(turned) / secs:.0f} deg/s"

if __name__ == "__main__":
    print(f"{'case':42s} {'walk':>12s} {'roll':>10s} {'getup':>8s}")
    for c in CASES:
        print(f"{str(c) or 'nominal':42s} {walk(c):>12s} {roll(c):>10s} {getup(c):>8s}", flush=True)
