"""Drive CanBot by hand in the MuJoCo viewer.

    Windows / Linux:  python try_canbot.py
    macOS:            mjpython try_canbot.py        (the MuJoCo viewer needs mjpython on a Mac)

A 3D window opens and the robot starts in can mode. Type commands in THIS terminal and press Enter:

    stand            unfold from the can and stand up
    walk [deg]       ripple-gait walk; deg = heading (0 = towards leg A, 120 = leg B, ...), default 0
    stop             stop walking and stand
    fold             fold back into a can (from standing)
    tip              fold two legs so it falls onto its side
    roll [-1|1]      paddle-roll while lying on its side (1 or -1 = direction)
    getup            get up from lying on the side (uses IMU + servo feedback; retries up to 4 times)
    push [N]         shove the hub sideways (default 1.5 N for 0.1 s)
    weak / strong    servos at 70 % (tired battery) / back to 100 %
    buck [A]         set the 6 V buck's current limit (default 3; try "buck 10")
    status           print what the firmware would read: servo positions, loads, rail voltage, IMU
    reset            back to can mode, standing upright
    quit

In the window: drag with the left mouse to orbit, right to pan, scroll to zoom. Double-click a part, then
Ctrl + right-drag to pull on it. Space pauses. The panel top-left shows the live limits: rail voltage and
current, the most-loaded servo, cable tension and any goal the servo angle limits cut off.
"""
import os, sys, json, time, threading, queue, math
import numpy as np
import mujoco
import mujoco.viewer
from canbot_sim import *

HERE = os.path.dirname(os.path.abspath(__file__))
PADDLE = json.load(open(os.path.join(HERE, "paddle_best.json")))
PADDLE = dict(ext=PADDLE["ext"], yaw=PADDLE["yaw"], T=PADDLE["T"])
import getup_feedback
GETUP_X = np.load(os.path.join(HERE, "getup_fb_best.npy"))      # rev 4.1: feedback getup (IMU align, wait for arrival, retry)


class Pilot:
    """Turns typed commands into joint targets, like the firmware's behaviour layer would."""
    def __init__(self, robot):
        self.r = robot; self.mode, self.t0, self.arg = "can", 0.0, 0.0; self.mem = {}; self.pose = CAN.copy()
        self.from_pose = CAN.copy()
    def set(self, mode, arg=0.0):
        self.from_pose = self.pose.copy(); self.mode, self.t0, self.arg, self.mem = mode, self.r.d.time, arg, {}
    def __call__(self):
        t = self.r.d.time - self.t0; m = self.mode
        if m == "can":     p = CAN
        elif m == "stand": p = unfold_pose(t / 1.8) if np.allclose(self.from_pose, CAN, atol=1) else \
                               keyframe_pose(t, [self.from_pose, STAND], [0, 0.5])
        elif m == "walk":  p = gait_pose((t * 0.8) % 1, heading_deg=self.arg) if t > 0.3 else STAND
        elif m == "fold":  p = keyframe_pose(t, [self.from_pose, STAND], [0, 0.4]) if t < 0.4 else unfold_pose(1 - (t - 0.4) / 1.8)
        elif m == "tip":   p = tip_pose(t, self.from_pose)
        elif m == "roll":  p = paddle_pose(t, self.r.down_angle(), dict(PADDLE, yaw=PADDLE["yaw"] * self.arg), self.mem)
        elif m == "getup":
            if "g" not in self.mem: self.mem["g"] = getup_feedback.FeedbackGetup(GETUP_X)
            p = self.mem["g"](self.r)
        else:              p = STAND
        self.pose = np.asarray(p, float); return self.pose


def reader(q):
    while True:
        try: line = input("canbot> ")
        except EOFError: line = "quit"
        q.put(line.strip())
        if line.strip() in ("quit", "exit", "q"): return


def status_text(r, pilot):
    s = r.read_servos(); sup = r.supply
    load = np.abs(s["load_pct"]); worst = int(np.argmax(load))
    names = [f"{j} {l}" for l in "ABC" for j in ("yaw", "lift", "knee")]
    pull = r.cable_pull() if r.cable_ids else np.zeros(1)
    clip = [names[i] for i in np.where(r.servos.clipped)[0]]
    left = "\n".join(["mode", "rail", "worst servo", "leg cables", "angle limits", "IMU upright", "hub height"])
    gs = pilot.mem["g"].state.lower() if pilot.mode == "getup" and "g" in pilot.mem else ""
    right = "\n".join([pilot.mode + (f" {pilot.arg:g}" if pilot.mode in ("walk", "roll") else "") + (f" ({gs})" if gs else ""),
                       f"{sup.v:.2f} V  {sup.i:.2f} A (buck max {sup.i_max:.1f} A)",
                       f"{names[worst]}  {load[worst]:.0f} % of stall",
                       ("TAUT %.1f N" % pull.max()) if pull.max() > 0.05 else "slack (ok)",
                       ("clipped: " + ", ".join(clip)) if clip else "ok",
                       f"{r.upright():+.2f}", f"{r.hub_height():.0f} mm"])
    return left, right


def print_status(r):
    s = r.read_servos(); acc, gyr = r.read_imu()
    print("            yaw   lift   knee   | load %: yaw lift knee")
    for i, l in enumerate("ABC"):
        p, ld = s["pos_deg"][3 * i:3 * i + 3], s["load_pct"][3 * i:3 * i + 3]
        print(f"  leg {l}  {p[0]:6.1f} {p[1]:6.1f} {p[2]:6.1f}   |       {ld[0]:4.0f} {ld[1]:4.0f} {ld[2]:4.0f}")
    print(f"  rail {s['voltage']} V, {r.supply.i:.2f} A now, peak {r.supply.i_peak:.2f} A, lowest {r.supply.v_min:.2f} V")
    print(f"  IMU accel {np.round(acc, 2)} m/s2, gyro {np.round(gyr, 3)} rad/s")
    st = r.stats
    print(f"  servo time above 80 % stall (s): {np.round(st['overload_s'], 2)}")
    print(f"  cable taut for {st['cable_taut_s']:.2f} s (peak pull {st['cable_pull_peak_N']:.2f} N)")


def main():
    r = Robot(); r.reset_standing_can(); pilot = Pilot(r)
    fr_nominal = r.m.actuator_forcerange.copy()
    q = queue.Queue(); threading.Thread(target=reader, args=(q,), daemon=True).start()
    print(__doc__.split("A 3D window")[1].split("In the window")[0])
    with mujoco.viewer.launch_passive(r.m, r.d) as v:
        v.cam.distance, v.cam.elevation, v.cam.azimuth = 0.55, -20, 120
        v.cam.lookat[:] = [0, 0, 0.09]
        push_until = -1; push_f = 0.0; last_txt = 0.0
        while v.is_running():
            while not q.empty():
                cmd = q.get().split(); w = cmd[0].lower() if cmd else ""
                a = float(cmd[1]) if len(cmd) > 1 else None
                if w in ("quit", "exit", "q"): v.close(); return
                elif w == "stand": pilot.set("stand")
                elif w == "walk":  pilot.set("walk", a if a is not None else 0.0)
                elif w == "stop":  pilot.set("stand")
                elif w == "fold":  pilot.set("fold")
                elif w == "tip":   pilot.set("tip")
                elif w == "roll":  pilot.set("roll", 1.0 if a is None else float(np.sign(a) or 1))
                elif w == "getup": pilot.set("getup")
                elif w == "push":  push_f, push_until = (a or 1.5), r.d.time + 0.1
                elif w == "weak":
                    r._fr0 = fr_nominal * 0.7; print("servos at 70 % torque")
                elif w == "strong":
                    r._fr0 = fr_nominal.copy(); print("servos at 100 % torque")
                elif w == "buck":
                    r.supply.i_max = a or 3.0; print(f"6 V buck limit now {r.supply.i_max:g} A")
                elif w == "status": print_status(r)
                elif w == "reset":
                    with v.lock(): r.reset_standing_can()
                    pilot = Pilot(r)
                elif w: print("unknown command:", w)
            t_wall = time.time()
            with v.lock():
                for _ in range(16):                      # 16 ms of physics per frame
                    r.d.xfrc_applied[r.hub, :3] = [push_f, 0, 0] if r.d.time < push_until else 0
                    r.step(pilot())
            if hasattr(v, "set_texts") and time.time() - last_txt > 0.1:
                last_txt = time.time(); left, right = status_text(r, pilot)
                try: v.set_texts((mujoco.mjtFontScale.mjFONTSCALE_150, mujoco.mjtGridPos.mjGRID_TOPLEFT, left, right))
                except Exception: pass
            v.sync()
            dt = 0.016 - (time.time() - t_wall)
            if dt > 0: time.sleep(dt)


if __name__ == "__main__":
    main()
