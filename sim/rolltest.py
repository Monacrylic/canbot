import json, numpy as np
from canbot_sim import *
def roll(start, p, secs=4):
    r = Robot(); r.reset_lying(start); t0 = r.d.time; prev = r.down_angle(); turned = 0; st = {}
    while r.d.time - t0 < secs:
        r.step(paddle_pose(r.d.time - t0, r.down_angle(), p, st)); da = r.down_angle(); turned += (da - prev + 180) % 360 - 180; prev = da
    return abs(turned) / secs
for name, p in (("test", dict(ext=40, yaw=20, T=0.5)), ("paddle_best", dict(ext=55, yaw=30, T=0.35))):
    v = [roll(s, p) for s in (0, 30, 60, 90)]
    print(name, [round(x) for x in v], "median", round(float(np.median(v))), flush=True)
