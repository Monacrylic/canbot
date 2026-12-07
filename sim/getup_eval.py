import numpy as np, math
from canbot_sim import *
def getup_trial(seq_fn, roll0=0.0, axis_dir=1, secs=3.0, hold=1.5, log=None, torque_scale=1.0):
    r = Robot()
    if torque_scale != 1.0:
        r.m.actuator_forcerange[:] *= torque_scale
    r.reset_lying(roll_deg=roll0, axis_dir=axis_dir)
    t0 = r.d.time; down0 = r.down_angle(); sat = 0; n = 0; peak = 0; selfF = 0.0
    while r.d.time - t0 < secs + hold:
        t = r.d.time - t0
        pose = seq_fn(t, down0) if t < secs else STAND
        r.step(safe_pose(pose))
        tau = np.abs(r.actuator_torque()); sat += np.mean(tau > LOAD_LIMIT * TAU_STALL * torque_scale); n += 1; peak = max(peak, tau.max())
        if n % 10 == 0: selfF = max(selfF, self_contact_force(r))
        if log is not None and n % 20 == 0: log.append(r.d.qpos.copy())
    return dict(upright=r.upright(), hub_mm=r.hub_height(), sat=100 * sat / n, self_N=selfF,
                ok=bool(r.upright() > 0.95 and r.hub_height() > 50))
