#!/usr/bin/env python3
"""CanBot: drive the robot with an Xbox controller (or any gamepad) from the laptop. Uses canbot_bus.py (same folder)
and the calibration it saved (leg_cal.json). Run 'zero all' in canbot_bus.py first.

  py canbot_pad.py            (or  py canbot_pad.py COM7)
  On Windows it reads the Xbox controller through XInput (built into Windows): nothing to install.
  Elsewhere it uses pygame if installed.

  A                 stand
  B                 sit (folds into the can)
  left stick / D-pad up    walk forward while held (push further = faster)
  left stick / D-pad down  walk backward while held
  release           eases out of the step and settles in stand
  X                 sit/stand speed: 90 (default, max) -> 30 -> 60 -> 90 deg/s
  Y                 servos hold / go limp after moves (same as 'hold on|off')
  LB + RB together  EMERGENCY: all servos limp at once (the robot will drop)
  Start or Ctrl+C   quit

Sit, stand and walking all move every servo together (smooth mode), so use the ~3 A supply.
"""
import math
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import canbot_bus as cb  # noqa: E402

import ctypes

BTN_A, BTN_B, BTN_X, BTN_Y, BTN_LB, BTN_RB, BTN_START = 0, 1, 2, 3, 4, 5, 7
DEAD = 0.35
FPS = 50
PERIOD_SLOW, PERIOD_FAST = 2.5, 1.25     # s per step cycle at a light push / full push


class XInputPad:
    """Xbox controller via Windows XInput (ctypes, no packages)."""
    class _GP(ctypes.Structure):
        _fields_ = [("wButtons", ctypes.c_ushort), ("bLT", ctypes.c_ubyte), ("bRT", ctypes.c_ubyte),
                    ("lx", ctypes.c_short), ("ly", ctypes.c_short), ("rx", ctypes.c_short), ("ry", ctypes.c_short)]

    class _ST(ctypes.Structure):
        pass
    _ST._fields_ = [("packet", ctypes.c_uint32), ("gp", _GP)]

    UP, DOWN, START, LB, RB, A, B, X, Y = 0x0001, 0x0002, 0x0010, 0x0100, 0x0200, 0x1000, 0x2000, 0x4000, 0x8000

    def __init__(self):
        self.dll = None
        for name in ("xinput1_4", "xinput1_3", "xinput9_1_0"):
            try:
                self.dll = getattr(ctypes, "windll").LoadLibrary(name)
                break
            except (OSError, AttributeError):
                continue
        if self.dll is None:
            raise OSError("XInput not available")
        self.idx = None
        st = self._ST()
        for i in range(4):
            if self.dll.XInputGetState(i, ctypes.byref(st)) == 0:
                self.idx = i
                break
        if self.idx is None:
            raise OSError("no Xbox controller connected")
        self.name = f"Xbox controller (XInput slot {self.idx + 1})"

    def poll(self):
        st = self._ST()
        if self.dll.XInputGetState(self.idx, ctypes.byref(st)) != 0:
            return {"y": 0.0, "A": False, "B": False, "X": False, "Y": False, "estop": False, "start": False}
        g, b = st.gp, st.gp.wButtons
        y = g.ly / 32767.0
        if b & self.UP:
            y = 1.0
        elif b & self.DOWN:
            y = -1.0
        return {"y": y, "A": bool(b & self.A), "B": bool(b & self.B), "X": bool(b & self.X), "Y": bool(b & self.Y),
                "estop": bool(b & self.LB and b & self.RB), "start": bool(b & self.START)}


def open_pad():
    try:
        return XInputPad()
    except OSError as e:
        err = str(e)
    try:
        os.environ.setdefault("PYGAME_HIDE_SUPPORT_PROMPT", "1")
        global pygame
        import pygame
    except ImportError:
        sys.exit(f"Controller: {err}. (Plug it in / pair it, then run again.)")
    pygame.init()
    pygame.joystick.init()
    if pygame.joystick.get_count() == 0:
        sys.exit("No controller found. Plug it in (or pair it) and run again.")
    js = pygame.joystick.Joystick(0)
    js.init()
    pad = Pad(js)
    pad.name = js.get_name()
    return pad


class Pad:
    """Any gamepad via pygame (non-Windows fallback)."""
    def __init__(self, js):
        self.js = js

    def poll(self):
        pygame.event.pump()
        y = -self.js.get_axis(1) if self.js.get_numaxes() > 1 else 0.0
        if self.js.get_numhats() > 0:
            hy = self.js.get_hat(0)[1]
            if hy:
                y = float(hy)
        b = lambda i: i < self.js.get_numbuttons() and self.js.get_button(i)
        return {"y": y, "A": b(BTN_A), "B": b(BTN_B), "X": b(BTN_X), "Y": b(BTN_Y), "estop": b(BTN_LB) and b(BTN_RB), "start": b(BTN_START)}


def all_ids(cal):
    return [cal[L]["ids"][j] for L in "ABC" for j in range(3)]


def estop(bus, cal):
    for sid in all_ids(cal):
        bus.torque(sid, False)
    cb.leg_state["last"] = None
    print("EMERGENCY STOP: all servos limp")


def walk_live(bus, pad, cal, first_dir):
    """Walk while the stick is held. Ramps the gait in, follows the stick's push for speed, ramps out on release,
    and changes direction only after it has settled. Returns in stand (or after an e-stop)."""
    for sid in all_ids(cal):
        bus.torque(sid, True)
    dirn, w, phase = first_dir, 0.0, 0.0
    ramp_rate = 1.0 / (0.5 * PERIOD_SLOW)       # w goes 0 -> 1 in half a slow cycle
    print("walking " + ("forward" if dirn > 0 else "backward"))
    t_next = time.monotonic()
    while True:
        s = pad.poll()
        if s["estop"]:
            estop(bus, cal)
            return False
        y = s["y"]
        want = 1.0 if (abs(y) > DEAD and (y > 0) == (dirn > 0)) else 0.0
        w = min(1.0, w + ramp_rate / FPS) if want else max(0.0, w - ramp_rate / FPS)
        mag = min(1.0, (abs(y) - DEAD) / (1 - DEAD)) if want else 0.0
        period = PERIOD_SLOW + (PERIOD_FAST - PERIOD_SLOW) * mag
        phase = (phase + 1.0 / (period * FPS)) % 1
        if w <= 0.0 and not want:
            break
        ang = cb.gait_angles(phase, w, dirn)
        tg = {}
        for L in "ABC":
            c = cal[L]
            yw, l, k = ang[L]
            if abs(yw) > 30 or not 0 <= l <= 120 or not 0 <= k <= 120 or l > k + 40:
                print(f"gait frame out of the safe range on leg {L}, stopped")
                return False
            for j, d in enumerate((yw, l, k)):
                tg[c["ids"][j]] = c["zero"][j] + c["sign"][j] * d * cb.CPD
        bus.sync_goal(tg)
        t_next += 1.0 / FPS
        dt = t_next - time.monotonic()
        if dt > 0:
            time.sleep(dt)
        else:
            t_next = time.monotonic()
    cb.move_smooth(bus, list("ABC"), "stand")   # settle exactly into stand
    print("standing")
    return True


def main():
    port = sys.argv[1] if len(sys.argv) > 1 else cb.pick_port()
    import serial
    bus = cb.Bus(serial.Serial(port, cb.BAUD, timeout=0.01))
    cal = cb.load_cal()
    if any(L not in cal for L in "ABC") or any(not cal[L].get("yaw_dir") for L in "ABC"):
        sys.exit("Calibrate first: run canbot_bus.py and type  zero all")
    pad = open_pad()
    print(f"controller: {pad.name}")
    print(__doc__.split("\n\n")[2])
    cb.leg_state["hold"] = True
    cb.leg_state["dps"] = 90.0
    prev = {}
    try:
        while True:
            s = pad.poll()
            edge = lambda k: s[k] and not prev.get(k)
            if s["start"]:
                break
            if s["estop"]:
                if not prev.get("estop"):
                    estop(bus, cal)
            elif edge("A"):
                print("stand")
                cb.move_smooth(bus, list("ABC"), "stand")
            elif edge("B"):
                print("sit")
                cb.move_smooth(bus, list("ABC"), "sit")
            elif edge("X"):
                cb.leg_state["dps"] = {90.0: 30.0, 30.0: 60.0}.get(cb.leg_state["dps"], 90.0)
                print(f"sit/stand speed {cb.leg_state['dps']:.0f} deg/s")
            elif edge("Y"):
                cb.leg_state["hold"] = not cb.leg_state["hold"]
                print("servos hold after moves" if cb.leg_state["hold"] else "servos go limp after moves")
            elif abs(s["y"]) > DEAD:
                if cb.leg_state["last"] != "stand":
                    print("stand first (A)")
                    while abs(pad.poll()["y"]) > DEAD:
                        time.sleep(0.05)
                else:
                    walk_live(bus, pad, cal, 1 if s["y"] > 0 else -1)
                    cal = cb.load_cal()
            prev = s
            time.sleep(0.02)
    except KeyboardInterrupt:
        pass
    print("bye (servos left as they are; run canbot_bus.py and 'free all' to make them limp)")


if __name__ == "__main__":
    main()
