"""Sweep the leg-cable tendons over the joint window and report the worst taut length (compare with wire_check.py).
build_mjcf.py reads cable_lengths.json; its cable/knee entries are the cut lengths from wire_check.py."""
import os, json, numpy as np, mujoco
HERE = os.path.dirname(os.path.abspath(__file__))
m = mujoco.MjModel.from_xml_path(os.path.join(HERE, "canbot.xml")); d = mujoco.MjData(m)
j = lambda n: m.joint(n).qposadr[0]
cab, kn = m.tendon("cable_a").id, m.tendon("kneelead_a").id
w1 = w2 = 0; rows = []
for lift in range(0, 121, 10):
    for yaw in (-25, 0, 25):
        for knee in range(0, 121, 10):
            d.qpos[:] = 0; d.qpos[3] = 1
            d.qpos[j("yaw_a")], d.qpos[j("lift_a")], d.qpos[j("knee_a")] = np.radians([yaw, lift, knee])
            mujoco.mj_fwdPosition(m, d)
            w1 = max(w1, d.ten_length[cab] * 1000); w2 = max(w2, d.ten_length[kn] * 1000)
    d.qpos[:] = 0; d.qpos[3] = 1; d.qpos[j("lift_a")] = np.radians(lift); mujoco.mj_fwdPosition(m, d)
    rows.append((lift, round(d.ten_length[cab] * 1000, 1)))
print("leg cable length vs lift (yaw 0):", rows)
print(f"worst taut: leg cable {w1:.1f} mm, knee lead {w2:.1f} mm  (wire_check.py: 56.6 / 19.8)")
d = json.load(open(os.path.join(HERE, "cable_lengths.json")))
d.update(taut_cable=round(w1, 1), taut_knee=round(w2, 1)); json.dump(d, open(os.path.join(HERE, "cable_lengths.json"), "w"), indent=1)
