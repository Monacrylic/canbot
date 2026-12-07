"""Quick behaviour summary for a CanBot model file: mass, stand, walk, roll, getup, self-contact.
  python compare_eval.py [canbot.xml]"""
import sys, math, json, numpy as np
from canbot_sim import *
import robustness as R
TAU = json.load(open(os.path.join(HERE, "model_params.json")))["servo"]["tau_Nm"]

def summary(xml):
    out = {}
    r = Robot(xml); out["mass_g"] = round(float(r.m.body_mass.sum()) * 1000, 1)
    # unfold + stand: peak and holding torque as % of stall
    r.reset_standing_can(); t0 = r.d.time; peak = 0; hold = []
    while r.d.time - t0 < 1.8: r.step(unfold_pose((r.d.time - t0) / 1.8)); peak = max(peak, np.abs(r.actuator_torque()).max())
    while r.d.time - t0 < 3.5:
        r.step(STAND)
        if r.d.time - t0 > 2.8: hold.append(np.abs(r.actuator_torque()).max())
    out["unfold_peak_%stall"] = round(100 * peak / TAU); out["stand_hold_%stall"] = round(100 * float(np.mean(hold)) / TAU)
    out["stand_hub_height_mm"] = round(r.hub_height())
    # walk, roll, getup through the robustness helpers (nominal case), on this xml
    R.Robot = lambda latency_s=0.004, _x=xml: Robot(_x, latency_s)
    out["walk"] = R.walk({}); out["roll"] = R.roll({})
    out["getup_ends_standing_24"] = R.getup({})
    import getup_eval, getup_search
    getup_eval.Robot = lambda *a, _x=xml, **k: Robot(_x)
    ok, n = getup_search.validate(np.load("getup_best.npy"))
    out["getup_clean_24 (official: also self-contact < 5 N)"] = f"{ok}/{n}"
    # worst self-contact force during a walk -> tip -> roll demo cycle
    import demo
    demo.Robot = lambda *a, _x=xml, **k: Robot(_x)
    r = Robot(xml); r.reset_standing_can(); b = demo.Brain(getup=False); t0 = r.d.time; worst = 0.0
    while b.state != "DONE" and r.d.time - t0 < 25:
        r.step(b(r.d.time - t0, r.upright(), r.down_angle())); worst = max(worst, self_contact_force(r))
    out["max_self_contact_N_demo"] = round(worst, 2)
    return out

if __name__ == "__main__":
    xml = sys.argv[1] if len(sys.argv) > 1 else XML
    print(json.dumps(summary(xml), indent=1))
