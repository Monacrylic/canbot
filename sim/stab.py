import math, sys, numpy as np, mujoco
from canbot_sim import *
import canbot_sim as C
for st in [tuple(map(float,a.split(","))) for a in sys.argv[1:]]:
    r = Robot(supply=False, sensor_noise=False); r.reset_standing_can(); t0 = r.d.time
    while r.d.time - t0 < 1.8: r.step(unfold_pose((r.d.time - t0) / 1.8) * 0 + np.tile([0, *[e * min(1, (r.d.time - t0) / 1.8) for e in st]], 3))
    while r.d.time - t0 < 3.0: r.step(np.tile([0, *st], 3))
    com = r.d.subtree_com[r.hub] * 1000
    feet = np.array([r.d.site(f"foot_{t}").xpos * 1000 for t in "abc"])
    # distance from the CoM's ground projection to the nearest edge of the foot triangle
    P = com[:2]; m = 1e9
    for i in range(3):
        a, b = feet[i][:2], feet[(i + 1) % 3][:2]; e = b - a; n = np.array([-e[1], e[0]]) / np.linalg.norm(e)
        m = min(m, abs(np.dot(P - a, n)))
    tip = math.degrees(math.atan2(m, com[2]))
    p, k = st[0] * D2R, st[1] * D2R
    hipfoot = math.hypot(C.L1 * math.sin(p) - C.L2 * math.sin(k - p), C.L1 * math.cos(p) + C.L2 * math.cos(k - p))
    RF, HB = stand_geometry(*st)
    print(f"L2 {C.L2:.1f} stand {st}: CoM z {com[2]:.1f} mm, foot circle r {RF:.1f}, edge margin {m:.1f} mm, tilt to tip {tip:.1f} deg, hub {r.hub_height():.0f} mm | "
          f"foot motion per 1 deg play: knee {C.L2 * D2R:.2f}, hip {hipfoot * D2R:.2f}, yaw {(RF - C.YAWX) * D2R:.2f} mm", flush=True)
