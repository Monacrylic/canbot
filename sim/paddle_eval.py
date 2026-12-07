import numpy as np, math
from canbot_sim import *
def paddle_trial(p, secs=8.0, roll0=0.0, axis_dir=1, log=None):
    r = Robot(); r.reset_lying(roll_deg=roll0, axis_dir=axis_dir)
    t0 = r.d.time; prev = r.down_angle(); turned = 0.0; p0 = r.d.xpos[r.hub].copy(); sat = 0; n = 0; st = {}
    while r.d.time - t0 < secs:
        r.step(paddle_pose(r.d.time - t0, r.down_angle(), p, st))
        da = r.down_angle(); d = (da - prev + 180) % 360 - 180; turned += d; prev = da
        tau = np.abs(r.actuator_torque()); sat += np.mean(tau > 0.066); n += 1
        if log is not None and n % 20 == 0: log.append(r.d.qpos.copy())
    dp = (r.d.xpos[r.hub] - p0) * 1000
    return dict(turns_deg=turned, deg_s=turned / secs, travel_mm=math.hypot(dp[0], dp[1]), upright=r.upright(), sat=100 * sat / n)
