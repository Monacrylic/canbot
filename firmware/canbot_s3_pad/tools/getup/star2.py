import sys, os, numpy as np
SIM = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "..", "..", "sim")   # the repo's sim/ folder
sys.path.insert(0, SIM); os.chdir(SIM)
from canbot_sim import Robot, CAN, safe_pose, keyframe_pose
from multiprocessing import Pool
E = float(sys.argv[1]); STG = float(sys.argv[2])
def pose(t):
    out = np.zeros(9)
    for i in range(3):
        u = min(max((t - i * STG) / 0.5, 0), 1); u = u * u * (3 - 2 * u)
        out[3*i+1] = out[3*i+2] = E * u
    return safe_pose(out)
def one(args):
    roll, ad = args
    r = Robot(); r.reset_lying(roll_deg=roll, axis_dir=ad); t0 = r.d.time
    while r.d.time - t0 < 2.5 + 2 * STG: r.step(pose(r.d.time - t0))
    fb = r.read_servos()
    return round(r.down_angle()), round(r.upright(), 2), fb["load_pct"].round().astype(int).tolist()
if __name__ == "__main__":
    with Pool(10) as p:
        R = p.map(one, [(rr, ad) for ad in (1, -1) for rr in range(0, 360, 15)])
    from collections import Counter
    print(Counter((a, b) for a, b, c in R))
    for x in R[:6]: print(x)
