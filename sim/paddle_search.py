import numpy as np, itertools, json
from multiprocessing import Pool
from robustness import make, CASES
from canbot_sim import *
CS = [dict(), dict(torque=0.85), dict(torque=0.75), dict(latency=0.04), dict(friction=0.3), dict(mass=1.1), dict(torque=0.85, latency=0.04, mass=1.1)]
def speed(p, case, secs=6, roll0=30):
    r = make(case); r.reset_lying(roll0); t0 = r.d.time; prev = r.down_angle(); turned = 0; st = {}
    while r.d.time - t0 < secs:
        r.step(paddle_pose(r.d.time - t0, r.down_angle(), p, st)); da = r.down_angle(); turned += (da - prev + 180) % 360 - 180; prev = da
    return turned / secs
def evalp(args):
    p = dict(ext=args[0], yaw=args[1], T=args[2])
    v = [speed(p, c, roll0=r0) for c in CS for r0 in (0, 60, 150)]
    return args, min(v), float(np.median(v))
if __name__ == "__main__":
    grid = list(itertools.product((30, 40, 55), (15, 22, 30), (0.35, 0.5, 0.7, 1.0)))
    with Pool(2) as pool: res = pool.map(evalp, grid)
    res.sort(key=lambda r: -r[1])
    for a, mn, md in res[:8]: print(a, "worst", round(mn), "median", round(md))
    json.dump({"ext": res[0][0][0], "yaw": res[0][0][1], "T": res[0][0][2], "worst_deg_s": res[0][1], "median_deg_s": res[0][2]}, open("paddle_best.json", "w"), indent=1)
