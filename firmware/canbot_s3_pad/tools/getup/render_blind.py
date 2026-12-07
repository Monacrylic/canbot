"""Render the blind (no-IMU) get-up in the MuJoCo sim to MP4.

    python render_blind.py out.mp4 [lying_angle_deg] [side 1|-1]

The robot starts lying on its side, spreads its legs into a star, reads the servo loads to find which leg is on top,
plays the get-up keyframes for that leg and stands. Uses best.json from this folder.
"""
import os, sys
if sys.platform.startswith("linux") and not os.environ.get("DISPLAY"):
    os.environ.setdefault("MUJOCO_GL", "egl")
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import json
import numpy as np, mujoco, imageio
from PIL import Image, ImageDraw, ImageFont
import blind as B
from canbot_sim import Robot

LEGS = "ABC"
state = {"label": "lying on its side", "load": None}


def fonts():
    try:
        return (ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", 24),
                ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", 18))
    except Exception:
        return ImageFont.load_default(), ImageFont.load_default()


def make_robot_class(frames, fps, w, h):
    big, small = fonts()

    class RecRobot(Robot):
        def __init__(self, *a, **k):
            super().__init__(*a, **k)
            self._ren = mujoco.Renderer(self.m, h, w)
            self._cam = mujoco.MjvCamera(); self._cam.distance = 0.55; self._cam.elevation = -14
            self._look = None; self._next = 0.0; self._t0 = None

        def step(self, pose):
            out = super().step(pose)
            if self._t0 is None:
                self._t0 = self.d.time
            t = self.d.time - self._t0
            if t >= self._next:
                self._next += 1 / fps
                hub = self.d.xpos[self.hub].copy()
                self._look = hub if self._look is None else 0.9 * self._look + 0.1 * hub
                self._cam.lookat[:] = self._look; self._cam.azimuth = 110 + 4 * t
                self._ren.update_scene(self.d, self._cam)
                img = Image.fromarray(self._ren.render()); d = ImageDraw.Draw(img)
                d.rectangle([0, 0, w, 48], fill=(15, 18, 28))
                d.text((16, 11), "CanBot get-up, no accelerometer", fill=(235, 238, 245), font=big)
                d.rectangle([0, h - 64, w, h], fill=(245, 246, 250))
                d.text((16, h - 58), state["label"], fill=(200, 70, 20), font=small)
                L = np.abs(self.read_servos()["load_pct"]).reshape(3, 3)
                d.text((16, h - 32), "hip loads  " + "   ".join(f"{LEGS[i]} {L[i, 1]:3.0f}%" for i in range(3))
                       + f"      t = {t:4.1f} s", fill=(70, 75, 90), font=small)
                frames.append(np.asarray(img))
            return out
    return RecRobot


def run(out, roll=30.0, side=1, fps=30, w=960, h=544):
    x = np.array(json.load(open(os.path.join(HERE, "best.json")))["x"])
    frames = []
    R = make_robot_class(frames, fps, w, h)
    # label the phases by wrapping the helpers trial() uses
    orig_settle = B.settle_and_classify
    def settle(r, log):
        state["label"] = "1. spread the legs into a star"
        up = orig_settle(r, log)
        state["label"] = (f"2. servo loads: leg {LEGS[up]} is on top   3. get-up move for leg {LEGS[up]} on top"
                          if up is not None else "could not tell which leg is on top")
        return up
    B.settle_and_classify = settle
    orig_run = B.run_until
    calls = {"n": 0}
    def run_until(r, fn, secs):
        if "get-up move" in state["label"] or "stand up" in state["label"]:
            calls["n"] += 1
            if calls["n"] == 2:
                state["label"] = "4. stand up"
        return orig_run(r, fn, secs)
    B.run_until = run_until
    res = B.trial(x, roll, side, robot_fn=R)
    state["label"] = "standing" if res["ok"] else "did not make it"
    imageio.mimsave(out, frames + [frames[-1]] * fps, fps=fps, codec="libx264", quality=7, macro_block_size=8)
    print(out, res)
    return res


if __name__ == "__main__":
    a = sys.argv[1:]
    run(a[0] if a else "canbot_blind_getup.mp4", float(a[1]) if len(a) > 1 else 30.0, int(a[2]) if len(a) > 2 else 1)
