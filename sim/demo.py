"""Full-cycle demo with an IMU-driven state machine, rendered to MP4.

  CAN -> UNFOLD -> WALK -> TIP (fold two legs) -> ROLL (paddle) -> GETUP (searched keyframes) -> WALK
The only sensor used for decisions is the IMU (gravity direction in the hub frame), as on the robot.
If a getup ends with the robot still on its side, it rolls ~120 deg and tries again.
"""
import os, sys, json, math
if sys.platform.startswith("linux") and not os.environ.get("DISPLAY"):
    os.environ.setdefault("MUJOCO_GL", "osmesa")      # headless Linux; Mac/Windows use their own GL
import numpy as np, mujoco, imageio
from PIL import Image, ImageDraw, ImageFont
from canbot_sim import *
from getup_search import decode

HERE = os.path.dirname(os.path.abspath(__file__))
GETUP_F, GETUP_T = decode(np.load(os.path.join(HERE, "getup_best.npy")))
PADDLE = json.load(open(os.path.join(HERE, "paddle_best.json")))
PADDLE = dict(ext=PADDLE["ext"], yaw=PADDLE["yaw"], T=PADDLE["T"])

class Brain:
    """What the ESP32 would run at 50 Hz: a state machine fed by the IMU."""
    def __init__(self, walk1=4.0, roll_s=4.0, walk2=3.0, roll_dir=1, getup=True):
        self.getup = getup
        self.state, self.t0, self.walk1, self.roll_s, self.walk2 = "CAN", 0.0, walk1, roll_s, walk2
        self.mem = {}; self.tries = 0; self.roll_dir = roll_dir; self.log = []
    def go(self, s, t):
        self.log.append((round(t, 2), s)); self.state, self.t0 = s, t; self.mem = {}
    def __call__(self, t, imu_up, down_deg):
        dt = t - self.t0; s = self.state
        if s == "CAN":
            if dt > 0.6: self.go("UNFOLD", t)
            return CAN
        if s == "UNFOLD":
            if dt > 1.8: self.go("WALK", t)
            return unfold_pose(dt / 1.8)
        if s == "WALK":
            if dt > self.walk1: self.go("TIP", t)
            return gait_pose((dt * 0.8) % 1) if dt > 0.4 else STAND
        if s == "TIP":
            if dt > 1.2 and imu_up < 0.3: self.go("ROLL", t)
            return tip_pose(dt)
        if s == "ROLL":
            if dt > self.roll_s: self.go("SETTLE" if self.getup else "STOP", t)
            p = dict(PADDLE, yaw=PADDLE["yaw"] * self.roll_dir)
            return paddle_pose(dt, down_deg, p, self.mem)
        if s == "STOP":
            if dt > 1.0: self.go("DONE", t)
            return CAN
        if s == "SETTLE":
            if dt > 0.8: self.mem0 = down_deg; self.go("GETUP", t); self.down0 = down_deg
            return CAN
        if s == "GETUP":
            if dt > GETUP_T[-1] + 0.2: self.go("CHECK", t)
            return safe_pose(roles_to_legs(self.down0, keyframe_pose(dt, GETUP_F, GETUP_T)))
        if s == "CHECK":
            if dt > 0.8:
                if imu_up > 0.95: self.go("WALK2", t)
                else: self.tries += 1; self.go("RETRY_ROLL", t)
            return STAND
        if s == "RETRY_ROLL":                     # roll on a bit and try again
            if dt > 0.6: self.go("SETTLE", t)
            return paddle_pose(dt, down_deg, PADDLE, self.mem) if dt < 0.5 else CAN
        if s == "WALK2":
            if dt > self.walk2: self.go("DONE", t)
            return gait_pose((dt * 0.8) % 1, heading_deg=60) if dt > 0.4 else STAND
        return STAND

LABEL = {"STOP": "stopped (can on its side)", "CAN": "can mode", "UNFOLD": "unfolding", "WALK": "walking (ripple gait)", "TIP": "tipping over",
         "ROLL": "rolling (leg paddle)", "SETTLE": "IMU: on its side", "GETUP": "getting up", "CHECK": "IMU check",
         "RETRY_ROLL": "retry: roll on", "WALK2": "walking again", "DONE": "done"}

def run(out="canbot_demo.mp4", fps=30, w=960, h=540, render=True, getup=True):
    r = Robot(); r.reset_standing_can()
    brain = Brain(getup=getup); frames = []; peak = np.zeros(9); sat_t = 0.0
    ren = mujoco.Renderer(r.m, h, w) if render else None
    cam = mujoco.MjvCamera(); cam.type = mujoco.mjtCamera.mjCAMERA_FREE; cam.distance = 0.48; cam.elevation = -18
    look = r.d.xpos[r.hub].copy(); next_frame = 0.0
    try: font = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", 22); small = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", 16)
    except Exception: font = small = ImageFont.load_default()
    t_start = r.d.time
    while brain.state != "DONE" and r.d.time - t_start < 40:
        t = r.d.time - t_start
        pose = brain(t, r.upright(), r.down_angle())
        r.step(pose)
        tau = np.abs(r.actuator_torque()); peak = np.maximum(peak, tau); sat_t += r.m.opt.timestep * np.mean(tau > LOAD_LIMIT * TAU_STALL)
        if render and t >= next_frame:
            next_frame += 1 / fps
            look = 0.9 * look + 0.1 * r.d.xpos[r.hub]; cam.lookat[:] = look + np.array([0, 0, 0.02]); cam.azimuth = 120 + 8 * t
            ren.update_scene(r.d, cam); img = Image.fromarray(ren.render()); d = ImageDraw.Draw(img)
            d.rectangle([0, 0, w, 44], fill=(15, 18, 28)); d.rectangle([0, h - 32, w, h], fill=(245, 246, 250)); d.text((16, 10), "CanBot rev 4.1 · MuJoCo", fill=(220, 225, 240), font=font)
            d.text((w - 16 - 330, 13), f"{LABEL.get(brain.state, brain.state)}   t={t:4.1f}s", fill=(129, 150, 255), font=small)
            d.text((16, h - 26), f"IMU {r.upright():+.2f}   rail {r.supply.v:.2f} V {r.supply.i:.1f} A   worst servo {100*tau.max()/TAU_STALL:3.0f}% stall   SCS0009 0.226 N·m, 50 Hz bus", fill=(70, 75, 90), font=small)
            frames.append(np.asarray(img))
    if render:
        imageio.mimsave(out, frames, fps=fps, codec="libx264", quality=7, macro_block_size=8)
    return dict(rail_min_V=round(r.supply.v_min, 2), rail_peak_A=round(r.supply.i_peak, 2), brownout_s=round(r.supply.brownout_s, 3), over_buck_limit_s=round(r.supply.over_s, 2),
                cable_taut_s=round(r.stats["cable_taut_s"], 3), angle_limit_clip_frames=r.stats["limit_clip_frames"],
                servo_s_above_80pct=np.round(r.stats["overload_s"], 2).tolist(), log=brain.log, retries=brain.tries, peak_Nm=peak.reshape(3, 3).max(0).round(3).tolist(),
                saturated_s=round(sat_t, 2), duration_s=round(r.d.time - t_start, 1), final_upright=round(r.upright(), 3))

if __name__ == "__main__":
    args = [x for x in sys.argv[1:] if not x.startswith("--")]
    res = run(args[0] if args else os.path.join(HERE, "canbot_demo.mp4"), getup="--no-getup" not in sys.argv)
    print(json.dumps(res, indent=1))
