#!/usr/bin/env python3
"""CanBot rev 4.3: SCS0009 / SC09 bench + assembly console for a USB bus servo adapter on a laptop
(Waveshare Bus Servo Adapter (A) v1.1, Feetech FE-URT-1, ...). Laptop port of the bench/assembly half of
firmware/canbot_bus_setup (same commands, same SCS protocol). The 'cal' wizard stays on the ESP32 because its
table lives in the ESP32's flash.

  pip install pyserial
  python canbot_bus.py            (picks the adapter's port if there is only one)
  python canbot_bus.py COM7       (Windows)   /   python canbot_bus.py /dev/tty.usbserial-xxx  (macOS)

Commands (one per line, Enter):
  scan [all]          list servos (IDs 0-20, or 0-253): ID, position, volts, temperature, angle limits
  setid <new>         give the ONE servo on the bus a new ID (1-20)
  fit <id>            torque on, ramp slowly to centre 511 and hold; then + / - (1 deg) or ++ / -- (3 deg)
  center <id|all>     same as fit without selecting it for nudging
  j <id> <counts>     nudge a servo by counts (3.41 counts = 1 deg)
  free <id|all>       torque off (limp)
  pos                 raw positions of every servo found
  sweep <id>          horn OFF: slow +-30 deg wiggle around centre, then hold 511 (checks a servo works)
  zero all            frees all 9 (A=1,2,3 B=4,5,6 C=7,8,9). You fold it into the can (sit) by hand, Enter -> every
                      zero captured at once. Legs without saved directions then get hand moves (hip, knee, yaw).
                      'zero all fresh' redoes the moves; 'zero A' / 'zero BC' for single legs. Saved in leg_cal.json.
  stand / sit [legs]  all zeroed legs (or e.g. 'stand A') to stand (lift 80, knee 90; rev 4.7 legs: 85/85) or sit (can, 0/0):
                      ONE servo moves at a time, in 10 deg steps leg by leg, keeping lift ~ knee
  toggle [n]          stand, sit, stand, ... n moves (default 1), pausing 2 s between
  hold on|off         off: each servo goes limp after its move, so only ONE servo is ever powered (legs sag).
                      on (default): servos keep holding after their move (still only one MOVING at a time)
  walk f <n> / walk b <n>   walk n step cycles forward / backward (the viewer's ripple gait), from and back to
                      stand. All 9 servos move together: needs the ~3 A supply. Ctrl+C stops (holding)
  period <s>          seconds per step cycle (default 2.5; the viewer uses 1.25)
  mode smooth|step    smooth: all servos move together, eased, one packet per frame (needs ~3 A).
                      step (default): one servo at a time in slices, for a weak supply
  step <deg>          stand/sit step size (default 10). Smaller = smoother, more stop-start. Max 20 with several legs
  speed <deg/s>       joint speed for stand/sit, 5-90 (default 90, the max)
  help / quit
Ctrl+C during a move stops it (servos hold where they are).
"""
import json
import math
import os
import sys
import time

try:
    import serial
    import serial.tools.list_ports
except ImportError:  # pragma: no cover
    sys.exit("pyserial missing: run  pip install pyserial")

BAUD = 1_000_000          # SCS0009 factory default
CPD = 1024 / 300          # counts per degree
MID = 511
RAMP_DPS = 30.0

I_PING, I_READ, I_WRITE = 1, 2, 3
A_ID, A_MIN_LIM, A_MAX_LIM, A_TORQUE, A_GOAL, A_LOCK, A_POS, A_VOLT, A_TEMP = 5, 9, 11, 40, 42, 48, 56, 62, 63


class Bus:
    def __init__(self, port):
        self.s = port if not isinstance(port, str) else serial.Serial(port, BAUD, timeout=0.01)
        self.last_tx = b""

    def send(self, sid, ins, params=b""):
        n = len(params)
        body = bytes([sid, n + 2, ins]) + bytes(params)
        pkt = b"\xff\xff" + body + bytes([(~sum(body)) & 0xFF])
        self.s.reset_input_buffer()
        self.s.write(pkt)
        self.s.flush()
        self.last_tx = pkt

    def _rd(self, until):
        while time.monotonic() < until:
            b = self.s.read(1)
            if b:
                return b[0]
        return -1

    def reply(self, sid, ms=60):   # generous: Windows USB serial can add 16+ ms
        """Parameters of sid's status packet, or None. Skips our own echo if the adapter echoes."""
        until = time.monotonic() + ms / 1000
        while True:
            b = self._rd(until)
            if b < 0:
                return None
            if b != 0xFF:
                continue
            if self._rd(until) != 0xFF:
                continue
            pid = self._rd(until)
            if pid == 0xFF:
                pid = self._rd(until)
            ln = self._rd(until)
            if pid < 0 or ln < 2 or ln > 40:
                return None
            rest = []
            for _ in range(ln):
                c = self._rd(until)
                if c < 0:
                    return None
                rest.append(c)
            pk = bytes([0xFF, 0xFF, pid, ln] + rest)
            if (~(pid + ln + sum(rest[:-1]))) & 0xFF != rest[-1]:
                continue
            if pk == self.last_tx:
                continue  # echo
            if pid != sid:
                continue
            return bytes(rest[1:-1])  # skip error byte and checksum

    def ping(self, sid):
        self.send(sid, I_PING)
        return self.reply(sid) is not None

    def read(self, sid, addr, n):
        for _ in range(3):
            self.send(sid, I_READ, bytes([addr, n]))
            r = self.reply(sid)
            if r is not None and len(r) == n:
                return r
        return None

    def word(self, sid, addr):
        r = self.read(sid, addr, 2)
        return None if r is None else (r[0] << 8 | r[1])

    def byte(self, sid, addr):
        r = self.read(sid, addr, 1)
        return None if r is None else r[0]

    def write(self, sid, addr, data):
        for _ in range(3):
            self.send(sid, I_WRITE, bytes([addr]) + bytes(data))
            if self.reply(sid) is not None:
                return True
        return False

    def sync_goal(self, targets):
        """One SYNC WRITE packet (no replies) setting goal position for many servos: {id: counts}."""
        data = bytearray([A_GOAL, 6])
        for sid, pos in targets.items():
            pos = max(0, min(1023, int(round(pos))))
            data += bytes([sid, pos >> 8, pos & 0xFF, 0, 0, 1000 >> 8, 1000 & 0xFF])
        self.send(0xFE, 0x83, data)

    def torque(self, sid, on):
        return self.write(sid, A_TORQUE, [1 if on else 0])

    def goal(self, sid, pos):
        pos = max(0, min(1023, int(pos)))
        return self.write(sid, A_GOAL, [pos >> 8, pos & 0xFF, 0, 0, 1000 >> 8, 1000 & 0xFF])

    def pos(self, sid):
        return self.word(sid, A_POS)


def scan(bus, hi=20, verbose=True):
    found = []
    for sid in range(hi + 1):
        if not bus.ping(sid):
            continue
        found.append(sid)
        if verbose:
            p, v, t = bus.pos(sid), bus.byte(sid, A_VOLT), bus.byte(sid, A_TEMP)
            lo, hl = bus.word(sid, A_MIN_LIM), bus.word(sid, A_MAX_LIM)
            print(f"  ID {sid:3d}  pos {p}  {(v or 0) / 10:.1f} V  {t} C  limits {lo}..{hl}")
    if verbose and not found:
        diag(bus)
    if verbose:
        print(f"{len(found)} servo(s) found")
        if found and any((bus.byte(s, A_VOLT) or 0) > 62 for s in found):
            print("  WARNING: bus above 6.2 V. The SC09 is a 4-6 V servo: use a 5-6 V supply on the adapter.")
    return found


def diag(bus):
    """Nothing answered: check whether our bytes come back (echo) and try the other SCS baud rates on ID 1 / broadcast."""
    bus.send(1, I_PING)
    time.sleep(0.05)
    raw = bus.s.read(64)
    print(f"  diag: sent ping to ID 1, got back {len(raw)} byte(s): {raw.hex(' ') if raw else '-'}")
    if not raw:
        print("  diag: nothing at all came back. Usual causes: jumpers not on A, no 5-6 V on the DC jack, servo in the wrong header,\n"
              "        or the wrong COM port (Device Manager > Ports: unplug the adapter and see which COM disappears).")
    elif raw == bus.last_tx:
        print("  diag: only our own echo came back, so the adapter is transmitting but the servo isn't answering (power? plug?).")
    s0 = bus.s.baudrate
    for b in (500000, 250000, 128000, 115200, 76800, 57600, 38400):
        bus.s.baudrate = b
        time.sleep(0.02)
        hits = [sid for sid in (1, 254) if bus.ping(sid)]
        if hits:
            print(f"  diag: a servo answers at {b} baud (not the 1 Mbps default). Restart with  py canbot_bus.py <COM> {b}")
            break
    bus.s.baudrate = s0


CAL_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "leg_cal.json")
LEG_IDS = {"A": (1, 2, 3), "B": (4, 5, 6), "C": (7, 8, 9)}
# rev 5.0 (30 Nov 2026): 40 mm shin (knee axis to floor; rev 4.7 legs: 65.7) and stand 80/90 (rev 4.7: 85/85).
# For rev 4.7 legs set SHIN_MM = 65.7 and STAND_LK = (85, 85).
SHIN_MM = 40.0
STAND_LK = (80, 90)
POSES = {"stand": (0, *STAND_LK), "sit": (0, 0, 0)}   # yaw, lift, knee (deg). Can shape = all 0.
leg_state = {"hold": True, "dps": 90.0, "last": None, "step": 10.0, "mode": "step"}


def load_cal():
    try:
        return json.load(open(CAL_FILE))
    except (OSError, ValueError):
        return {}


def avg_pos(bus, sid):
    v = [p for p in (bus.pos(sid) for _ in range(5)) if p is not None]
    return round(sum(v) / len(v)) if v else None


JN = ("yaw", "lift", "knee")


def detect_dir(bus, sid, base, msg, inp, name):
    while True:
        inp("\n" + msg)
        now = avg_pos(bus, sid)
        d = (now if now is not None else base) - base
        if abs(d) >= 25:
            print(f"  ID {sid} moved {d:+d} counts -> {name} direction {1 if d > 0 else -1:+d}")
            return 1 if d > 0 else -1
        print(f"  ID {sid} only moved {d:+d} counts. Move that joint further and try again.")


def zero_legs(bus, legs, inp, fresh=False):
    """Free every servo of these legs, capture all zeros at once in the can shape, then find directions by hand moves
    (only for legs whose directions aren't saved yet, unless fresh)."""
    cal = load_cal()
    for leg in legs:
        for sid in LEG_IDS[leg]:
            if not bus.torque(sid, False):
                print(f"  leg {leg} ID {sid} NOT ANSWERING")
    inp(f"\nAll limp. Fold leg(s) {', '.join(legs)} into the can shape (sit): each coxa lined up with the hub rim,\n"
        "thighs hanging straight down, knees straight (CAL rings on if you have them). Hold, then press Enter ")
    zeros = {}
    for leg in legs:
        z = [avg_pos(bus, sid) for sid in LEG_IDS[leg]]
        if None in z:
            print(f"leg {leg}: a servo didn't answer, nothing saved")
            return
        zeros[leg] = z
        print(f"  leg {leg}: yaw {z[0]}, lift {z[1]}, knee {z[2]}")
    for leg in legs:
        ids, z = LEG_IDS[leg], zeros[leg]
        old = cal.get(leg, {})
        sg = list(old.get("sign") or [1, 0, 0])
        need_lk = fresh or not old.get("sign")
        need_yaw = fresh or not old.get("yaw_dir")
        if need_lk or need_yaw:
            msg = f"Leg {leg}: keep it straight and swing it OUT at the hip about 45 deg. Hold, Enter "
            if need_lk:
                sg[1] = detect_dir(bus, ids[1], z[1], msg, inp, "lift")
            else:
                inp("\n" + msg)
            if need_lk:
                sg[2] = detect_dir(bus, ids[2], avg_pos(bus, ids[2]),
                                   f"Leg {leg}: hold the thigh there and bend the knee about 30 deg, foot swinging IN. Hold, Enter ",
                                   inp, "knee")
            sg[0] = detect_dir(bus, ids[0], avg_pos(bus, ids[0]),
                               f"Leg {leg}: hold it out like that and turn the whole leg about 20 deg ANTICLOCKWISE seen from above. Hold, Enter ",
                               inp, "yaw")
            inp(f"Fold leg {leg} back into the can shape and press Enter ")
        cal[leg] = {"ids": list(ids), "zero": z, "sign": sg, "yaw_dir": True}
        for j in (1, 2):
            hi = z[j] + sg[j] * 120 * CPD
            if not 0 <= hi <= 1023:
                print(f"  WARNING leg {leg} {JN[j]}: 120 deg would be count {hi:.0f}, past the servo's end. Refit that horn a tooth over.")
    json.dump(cal, open(CAL_FILE, "w"), indent=1)
    print(f"saved {', '.join(legs)} to {CAL_FILE}")


def move_one(bus, sid, target, hold):
    """Ramp one servo to target with only it powered while moving. Returns False on stop/error."""
    start = bus.pos(sid)
    if start is None:
        print(f"ID {sid} not answering, stopped")
        return False
    if abs(target - start) >= 3:
        bus.goal(sid, start)
        bus.torque(sid, True)
        steps = max(1, int(abs(target - start) / (leg_state["dps"] * CPD) * 50))
        for i in range(1, steps + 1):
            bus.goal(sid, start + (target - start) * i / steps)
            time.sleep(0.02)
        time.sleep(0.1)
    elif hold:
        bus.goal(sid, start)
        bus.torque(sid, True)
    if not hold:
        bus.torque(sid, False)
    return True


def move_smooth(bus, legs, pose):
    """All servos of these legs move together, in a straight line in joint space (lift and knee stay equal on the
    sit <-> stand path). Needs a supply good for ~3 A (several servos accelerate at once)."""
    cal = load_cal()
    missing = [L for L in legs if L not in cal]
    if missing:
        print(f"leg(s) {', '.join(missing)} not zeroed yet: run  zero all")
        return False
    tgt = POSES[pose]
    start, end, ids = {}, {}, []
    for L in legs:
        c = cal[L]
        for j in range(3):
            sid = c["ids"][j]
            p = bus.pos(sid)
            if p is None:
                print(f"leg {L} {JN[j]} (ID {sid}) not answering")
                return False
            e = c["zero"][j] + c["sign"][j] * tgt[j] * CPD
            if not 0 <= e <= 1023:
                print(f"leg {L} {JN[j]}: target count {e:.0f} outside the servo's range")
                return False
            start[sid], end[sid] = p, e
            ids.append(sid)
        l0 = (start[c["ids"][1]] - c["zero"][1]) / (c["sign"][1] * CPD)
        k0 = (start[c["ids"][2]] - c["zero"][2]) / (c["sign"][2] * CPD)
        if abs(l0 - k0) > 25:
            print(f"leg {L} starts at lift {l0:.0f} / knee {k0:.0f}, far off the lift = knee path: 'sit' it with 'mode step' first")
            return False
    dmax = max(abs(end[i] - start[i]) for i in ids) / CPD
    n = max(1, int(dmax / leg_state["dps"] * 50))
    bus.sync_goal(start)
    for sid in ids:
        bus.torque(sid, True)
    try:
        t0 = time.monotonic()
        for i in range(1, n + 1):
            f = i / n
            f = f * f * (3 - 2 * f)          # ease in / ease out
            bus.sync_goal({sid: start[sid] + (end[sid] - start[sid]) * f for sid in ids})
            dt = t0 + i * 0.02 - time.monotonic()
            if dt > 0:
                time.sleep(dt)
        time.sleep(0.3)
    except KeyboardInterrupt:
        print("stopped (holding)")
        return False
    if not leg_state["hold"]:
        for sid in ids:
            bus.torque(sid, False)
    leg_state["last"] = pose
    print(f"{pose}: done (smooth)")
    return True


# ---- walking: the viewer's ripple gait (viewer/index.html, cad/gait_check.py), same numbers -----------------------
SC = 84.1 / 66.2
G_XM, G_ZH, G_HIPZ, G_KNZ, G_YAWX = 24.5 * SC, 107.2 * SC, 93.7 * SC, 51.7 * SC, 22.0 * SC
G_L1, G_L2 = G_HIPZ - G_KNZ, SHIN_MM          # rev 5.0: shin length from SHIN_MM (rev 4.7: G_KNZ = 65.7)
G_HIP_DX, G_HIP_DZ = G_XM - G_YAWX, G_HIPZ - G_ZH
G_TH = {"A": math.radians(30), "B": math.radians(150), "C": math.radians(270)}
_SL, _SK = math.radians(STAND_LK[0]), math.radians(STAND_LK[1])
G_RF = G_XM + G_L1 * math.sin(_SL) - G_L2 * math.sin(_SK - _SL)
G_HB = -G_HIP_DZ - (-G_L1 * math.cos(_SL) - G_L2 * math.cos(_SK - _SL))
G_STRIDE, G_LIFT, G_SWAY = 24 * SC, 10 * SC, 6 * SC
leg_state.update(period=2.5)


def _ik(r, v):
    d = min(max(math.hypot(r, v), abs(G_L1 - G_L2) + 0.5), G_L1 + G_L2 - 0.5)
    a = math.atan2(r, -v)
    g = math.acos((G_L1 ** 2 + d * d - G_L2 ** 2) / (2 * G_L1 * d))
    b = math.acos((G_L1 ** 2 + G_L2 ** 2 - d * d) / (2 * G_L1 * G_L2))
    return a + g, math.pi - b


def gait_angles(phase, w, dirn):
    """{leg: (yaw, lift, knee) deg} at gait phase 0..1, amplitude w 0..1, dirn +1 forward / -1 backward.
    Forward = +X in the CAD = 30 deg clockwise of leg A seen from above (the viewer's walking direction)."""
    S, Hh = G_STRIDE * w, G_LIFT * w
    smooth = lambda x: x * x * (3 - 2 * x)
    feet = {}
    for i, L in enumerate("ABC"):
        q = (phase + i / 3) % 1
        if q < 2 / 3:
            off, lift = S / 2 - S * q * 1.5, 0.0
        else:
            u = (q - 2 / 3) * 3
            off, lift = -S / 2 + S * smooth(u), Hh * math.sin(math.pi * u)
        feet[L] = (dirn * off, lift)
    sx = sy = 0.0
    if Hh > 0:
        for L, (off, lift) in feet.items():
            k = G_SWAY * w * lift / Hh
            sx -= k * math.cos(G_TH[L]); sy -= k * math.sin(G_TH[L])
    bz = G_HB - (1.2 * sum(f[1] for f in feet.values()) / Hh if Hh > 0 else 0)
    out = {}
    for L, (off, lift) in feet.items():
        t = G_TH[L]
        rx, ry, rz = G_RF * math.cos(t) + off - sx, G_RF * math.sin(t) - sy, lift - bz
        lx, ly = rx * math.cos(t) + ry * math.sin(t), -rx * math.sin(t) + ry * math.cos(t)
        dx = lx - G_YAWX
        p, k = _ik(math.hypot(dx, ly) - G_HIP_DX, rz - G_HIP_DZ)
        out[L] = (math.degrees(math.atan2(ly, dx)), math.degrees(p), math.degrees(k))
    return out


def walk(bus, dirn, cycles):
    """Walk 'cycles' gait cycles (each leg steps once per cycle, ~30 mm), starting and ending in stand.
    All 9 servos move together: needs the ~3 A supply."""
    cal = load_cal()
    if any(L not in cal for L in "ABC"):
        print("all three legs must be zeroed first: zero all")
        return False
    if any(not cal[L].get("yaw_dir") for L in "ABC"):
        print("yaw directions aren't known yet (walking turns the coxas): run  zero all  once more, it only asks for the yaw moves")
        return False
    if leg_state["last"] != "stand" and not move_smooth(bus, list("ABC"), "stand"):
        return False
    ids = [cal[L]["ids"][j] for L in "ABC" for j in range(3)]
    for sid in ids:
        bus.torque(sid, True)
    period, fps = leg_state["period"], 50
    n = int((cycles + 1) * period * fps)          # +1: half a cycle to ramp in, half to ramp out
    ramp = 0.5 * period * fps
    t0 = time.monotonic()
    try:
        for i in range(n + 1):
            w = min(1.0, i / ramp, (n - i) / ramp)
            ang = gait_angles((i / (period * fps)) % 1, max(0.0, w), dirn)
            tg = {}
            for L in "ABC":
                c = cal[L]
                y, l, k = ang[L]
                if abs(y) > 30 or not 0 <= l <= 120 or not 0 <= k <= 120 or l > k + 40:
                    print(f"gait frame out of the safe range on leg {L}: {y:.0f}/{l:.0f}/{k:.0f}, stopped")
                    return False
                for j, d in enumerate((y, l, k)):
                    tg[c["ids"][j]] = c["zero"][j] + c["sign"][j] * d * CPD
            bus.sync_goal(tg)
            dt = t0 + (i + 1) / fps - time.monotonic()
            if dt > 0:
                time.sleep(dt)
    except KeyboardInterrupt:
        print("stopped mid-step (holding). Type 'stand' to settle.")
        leg_state["last"] = None
        return False
    leg_state["last"] = "stand"
    print(f"walked {cycles} step cycle(s) {'forward' if dirn > 0 else 'backward'}, back in stand")
    return True


def move_legs(bus, legs, pose, step=None):
    if leg_state["mode"] == "smooth":
        return move_smooth(bus, legs, pose)
    """Move legs to a pose ONE servo at a time, in small steps that keep lift ~ knee (the path the clearance check
    passed; knee far ahead of lift would swing the feet into each other under the hub)."""
    cal = load_cal()
    missing = [L for L in legs if L not in cal]
    if missing:
        print(f"leg(s) {', '.join(missing)} not zeroed yet: run  zero all")
        return False
    hold = leg_state["hold"]
    step = step or leg_state["step"]
    if len(legs) > 1 and step > 20:
        step = 20.0   # with more than one leg on, the knee must not run far ahead of the lift (feet meet under the hub)
    def cnt(L, j, deg):
        c = cal[L]
        return round(c["zero"][j] + c["sign"][j] * deg * CPD)
    def deg_now(L, j):
        c = cal[L]; p = bus.pos(c["ids"][j])
        return None if p is None else (p - c["zero"][j]) / (c["sign"][j] * CPD)
    tgt = POSES[pose]
    try:
        for L in legs:   # yaw to 0 first
            if not move_one(bus, cal[L]["ids"][0], cnt(L, 0, tgt[0]), hold):
                return False
        cur = {}
        for L in legs:
            l, k = deg_now(L, 1), deg_now(L, 2)
            if l is None or k is None:
                print(f"leg {L} not answering")
                return False
            cur[L] = [max(0.0, l), max(0.0, k)]
        while any(abs(cur[L][0] - tgt[1]) > 0.5 or abs(cur[L][1] - tgt[2]) > 0.5 for L in legs):
            for L in legs:
                nl = cur[L][0] + max(-step, min(step, tgt[1] - cur[L][0]))
                nk = cur[L][1] + max(-step, min(step, tgt[2] - cur[L][1]))
                nl = min(nl, nk + 40)               # safe_pose: lift <= knee + 40
                seq = [(2, nk), (1, nl)] if pose == "stand" else [(1, nl), (2, nk)]
                for j, d in seq:
                    for c in (cnt(L, j, d),):
                        if not 0 <= c <= 1023:
                            print(f"leg {L} {JN[j]}: count {c} outside the servo's range, stopped")
                            return False
                        if not move_one(bus, cal[L]["ids"][j], c, hold):
                            return False
                cur[L] = [nl, nk]
            print("   " + "  ".join(f"{L}: lift {cur[L][0]:3.0f} knee {cur[L][1]:3.0f}" for L in legs))
    except KeyboardInterrupt:
        print("stopped" + (" (holding)" if hold else ""))
        return False
    leg_state["last"] = pose
    print(f"{pose}: done" + ("" if hold else " (all limp now)"))
    return True


def ramp(bus, sid, target):
    start = bus.pos(sid)
    if start is None:
        print(f"ID {sid} not answering")
        return False
    bus.goal(sid, start)
    bus.torque(sid, True)
    steps = max(1, int(abs(target - start) / (RAMP_DPS * CPD) * 50))
    try:
        for i in range(1, steps + 1):
            bus.goal(sid, start + (target - start) * i / steps)
            time.sleep(0.02)
    except KeyboardInterrupt:
        print("stopped (holding)")
        return False
    return True


def nudge(bus, sid, d):
    p = bus.pos(sid)
    if p is None:
        print(f"ID {sid} not answering")
        return
    bus.goal(sid, p + d)
    bus.torque(sid, True)
    time.sleep(0.15)
    now = bus.pos(sid)
    print(f"ID {sid} -> {now} ({(now - MID) / CPD:+.1f} deg from centre)" if now is not None else f"ID {sid} ?")


def targets(bus, arg):
    if arg == "all":
        return scan(bus, 20, False)
    if arg.isdigit():
        return [int(arg)]
    print("which ID? (or 'all')")
    return []


def run(bus, inp=input):
    sel = None
    print(__doc__.split("Commands")[1].split("Ctrl+C")[0].strip("(): \n"))
    while True:
        try:
            line = inp("\n> ").strip()
        except (EOFError, KeyboardInterrupt):
            break
        cmd, _, arg = line.partition(" ")
        arg = arg.strip()
        if cmd in ("quit", "exit", "q"):
            break
        elif cmd in ("help", "?"):
            print(__doc__)
        elif cmd == "scan":
            scan(bus, 253 if arg == "all" else 20)
        elif cmd == "setid":
            if not arg.isdigit() or not 1 <= int(arg) <= 20:
                print("setid <1-20>")
                continue
            new = int(arg)
            print("searching IDs 0-253 ...")
            found = scan(bus, 253, False)
            if len(found) != 1:
                print(f"need exactly ONE servo on the bus, found {len(found)}: {found}")
                continue
            old = found[0]
            ok = bus.write(old, A_LOCK, [0])
            # the reply to the ID write may come from the new ID, so don't wait on it: ping the new ID instead
            bus.send(old, I_WRITE, bytes([A_ID, new]))
            time.sleep(0.05)
            ok = ok and bus.ping(new) and bus.write(new, A_LOCK, [1]) and bus.byte(new, A_ID) == new
            print(f"ID {old} -> {new}: " + ("done. Write it on the servo." if ok else "FAILED"))
        elif cmd == "fit":
            if not arg.isdigit():
                print("fit <id>")
                continue
            sel = int(arg)
            if ramp(bus, sel, MID):
                print(f"ID {sel} centred at {MID} and holding.\n"
                      "Push the horn on with the joint at zero (can shape). If it won't slide on: + or - (1 deg), ++ or -- (3 deg).\n"
                      f"Then fit the horn screw and type 'free {sel}'.")
        elif cmd in ("+", "-", "++", "--"):
            if sel is None:
                print("fit <id> first")
                continue
            nudge(bus, sel, (1 if cmd[0] == "+" else -1) * (10 if len(cmd) == 2 else 3))
        elif cmd == "center":
            for sid in targets(bus, arg):
                if ramp(bus, sid, MID):
                    print(f"ID {sid} centred and holding")
        elif cmd == "free":
            for sid in targets(bus, arg):
                print(f"ID {sid} " + ("limp" if bus.torque(sid, False) else "not answering"))
        elif cmd == "j":
            a = arg.split()
            if len(a) != 2:
                print("j <id> <counts>")
                continue
            nudge(bus, int(a[0]), int(a[1]))
        elif cmd == "pos":
            for sid in scan(bus, 20, False):
                p = bus.pos(sid)
                print(f"  ID {sid:2d}  {p}  ({(p - MID) / CPD:+.1f} deg from centre)" if p is not None else f"  ID {sid:2d}  ?")
        elif cmd == "sweep":
            if not arg.isdigit():
                print("sweep <id>   (horn OFF)")
                continue
            sid = int(arg)
            for t in (MID, MID - 102, MID + 102, MID):
                if not ramp(bus, sid, t):
                    break
            else:
                print(f"ID {sid}: swept ±30 deg, back at {bus.pos(sid)} and holding")
        elif cmd == "zero":
            a = arg.upper().split()
            legs = ["A", "B", "C"] if (not a or a[0] == "ALL") else [x for x in a[0] if x in LEG_IDS]
            if not legs:
                print("zero all | zero A | zero AB   (add 'fresh' to redo the direction moves)")
                continue
            zero_legs(bus, legs, inp, fresh="FRESH" in a)
        elif cmd in ("stand", "sit"):
            legs = [x for x in arg.upper() if x in LEG_IDS] or [L for L in "ABC" if L in load_cal()]
            move_legs(bus, legs, cmd)
        elif cmd == "toggle":
            n = int(arg) if arg.isdigit() else 1
            legs = [L for L in "ABC" if L in load_cal()]
            for i in range(n):
                nxt = "sit" if leg_state["last"] == "stand" else "stand"
                if not move_legs(bus, legs, nxt):
                    break
                if i < n - 1:
                    time.sleep(2)
        elif cmd == "hold":
            leg_state["hold"] = arg == "on"
            print("servos hold after moving" if leg_state["hold"] else "each servo goes limp after its move (one powered at a time)")
        elif cmd == "walk":
            a = arg.split()
            if len(a) != 2 or a[0][:1] not in ("f", "b") or not a[1].isdigit():
                print("walk f <n>  |  walk b <n>     (n = step cycles, each leg steps once per cycle)")
                continue
            walk(bus, 1 if a[0][0] == "f" else -1, int(a[1]))
        elif cmd == "period":
            try:
                leg_state["period"] = max(1.0, min(8.0, float(arg)))
            except ValueError:
                pass
            print(f"one step cycle takes {leg_state['period']:.1f} s (viewer: 1.25 s)")
        elif cmd == "mode":
            if arg in ("smooth", "step"):
                leg_state["mode"] = arg
            print("mode smooth: all servos move together (needs a ~3 A supply, e.g. the 6 V buck)" if leg_state["mode"] == "smooth"
                  else "mode step: one servo moves at a time (weak supplies)")
        elif cmd == "step":
            try:
                leg_state["step"] = max(2.0, min(85.0, float(arg)))
            except ValueError:
                pass
            print(f"step {leg_state['step']:.0f} deg (2-20 with all legs; up to 85 only for a single leg, e.g. stand A)")
        elif cmd == "speed":
            try:
                leg_state["dps"] = max(5.0, min(90.0, float(arg)))
            except ValueError:
                pass
            print(f"speed {leg_state['dps']:.0f} deg/s")
        elif line:
            print("unknown command (help)")


def pick_port():
    ports = list(serial.tools.list_ports.comports())
    for p in ports:
        print(f"  {p.device}  {p.description}")
    likely = [p for p in ports if any(k in (p.description + str(p.hwid)).upper() for k in ("CH34", "CH9102", "USB SERIAL", "USB-SERIAL", "1A86"))]
    if len(likely) == 1:
        return likely[0].device
    if len(ports) == 1:
        return ports[0].device
    sys.exit("Couldn't pick the adapter's port. Run again with it, e.g.  python canbot_bus.py COM7")


if __name__ == "__main__":
    port = sys.argv[1] if len(sys.argv) > 1 else pick_port()
    if len(sys.argv) > 2:
        BAUD = int(sys.argv[2])
    print(f"opening {port} at {BAUD} baud")
    run(Bus(serial.Serial(port, BAUD, timeout=0.01)))
