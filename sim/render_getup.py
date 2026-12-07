"""Render the feedback getup to MP4:  python render_getup.py out.mp4 [lying_angle] [buck_A]"""
import os, sys
if sys.platform.startswith("linux") and not os.environ.get("DISPLAY"):
    os.environ.setdefault("MUJOCO_GL", "egl")
import numpy as np, mujoco, imageio
from PIL import Image, ImageDraw, ImageFont
from canbot_sim import *
import getup_feedback as G

LABEL = {"ALIGN": "IMU: rolling to the start angle", "SETTLE": "settling", "MOVE": "getup move (waits for servos to arrive)",
         "STAND": "standing up", "ABORT": "servo stalled: abort", "CHECK": "IMU check", "DONE": "standing", "FAILED": "gave up"}

def run(out, roll0=30, buck=10.0, fps=30, w=960, h=544):
    x = np.load(os.path.join(G.HERE, "getup_fb_best.npy"))
    r = Robot(); r.supply.i_max = buck; r.reset_lying(roll_deg=roll0, axis_dir=1)
    g = G.FeedbackGetup(x); ren = mujoco.Renderer(r.m, h, w); frames = []
    cam = mujoco.MjvCamera(); cam.distance = 0.5; cam.elevation = -16; look = r.d.xpos[r.hub].copy()
    try: font = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", 22); small = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", 16)
    except Exception: font = small = ImageFont.load_default()
    t0 = r.d.time; nxt = 0.0; done_t = None
    while r.d.time - t0 < 18:
        t = r.d.time - t0; r.step(g(r))
        if g.state == "DONE" and done_t is None: done_t = t
        if done_t is not None and t > done_t + 1.5 or g.state == "FAILED": break
        if t >= nxt:
            nxt += 1 / fps; look = 0.92 * look + 0.08 * r.d.xpos[r.hub]; cam.lookat[:] = look; cam.azimuth = 100 + 6 * t
            ren.update_scene(r.d, cam); img = Image.fromarray(ren.render()); d = ImageDraw.Draw(img)
            d.rectangle([0, 0, w, 44], fill=(15, 18, 28)); d.rectangle([0, h - 32, w, h], fill=(245, 246, 250))
            d.text((16, 10), f"CanBot 4.1 getup · {buck:g} A", fill=(220, 225, 240), font=font)
            d.text((w - 560, 13), f"{LABEL.get(g.state, g.state)}  try {g.tries + 1}  t={t:4.1f}s", fill=(129, 150, 255), font=small)
            fb = r.read_servos()
            d.text((16, h - 26), f"IMU {r.upright():+.2f}   rail {r.supply.v:.2f} V {r.supply.i:.1f} A   max servo load {np.abs(fb['load_pct']).max():3.0f}%",
                   fill=(70, 75, 90), font=small)
            frames.append(np.asarray(img))
    imageio.mimsave(out, frames, fps=fps, codec="libx264", quality=7, macro_block_size=8)
    print(out, g.log)

if __name__ == "__main__":
    a = sys.argv[1:]
    run(a[0] if a else "canbot_getup.mp4", float(a[1]) if len(a) > 1 else 30, float(a[2]) if len(a) > 2 else 10.0)
