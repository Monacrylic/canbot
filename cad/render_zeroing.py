"""Pictures for ASSEMBLY_ZEROING.md (rev 4.2). Uses the viewer meshes in out/viewer and the CAL ring.
   python render_zeroing.py out/viewer ../assembly_images"""
import sys, json, os, numpy as np, trimesh, matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.collections import PolyCollection
VD, OUTD = sys.argv[1], sys.argv[2]
D = json.load(open(os.path.join(VD, "..", "dims.json")))
AX, HIPZ, KNZ, ZH, YAWX = D["XM"], D["HIPZ"], D["KNZ"], D["ZH"], D["YAWX"]
def L(n):
    m = trimesh.load(os.path.join(VD, n + ".stl")); return np.asarray(m.vertices, float), np.asarray(m.faces)
M = {n: L(n) for n in ["hub", "lid", "coxa", "thigh", "shin", "pad", "servo_case_hip", "servo_case_knee", "servo_case_yaw",
                       "servo_horn_hip", "servo_horn_knee", "servo_horn_yaw"]}
O = {"hub": (0, 0, ZH), "lid": (0, 0, ZH), "servo_case_yaw": (0, 0, ZH), "coxa": (YAWX, 0, ZH), "servo_horn_yaw": (YAWX, 0, ZH),
     "servo_horn_hip": (YAWX, 0, ZH), "thigh": (AX, 0, HIPZ), "servo_case_hip": (AX, 0, HIPZ), "servo_horn_knee": (AX, 0, HIPZ),
     "shin": (AX, 0, KNZ), "pad": (AX, 0, KNZ), "servo_case_knee": (AX, 0, KNZ)}
COL = dict(hub=(.80, .81, .84), coxa=(.23, .36, .65), thigh=(.85, .57, .18), shin=(.23, .60, .42), case=(.17, .18, .21),
           horn=(.88, .10, .10), ring=(.95, .45, .75), pad=(.3, .3, .3))
def Rz(a):
    a = np.radians(a); c, s = np.cos(a), np.sin(a); return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
def Ry(a):
    a = np.radians(a); c, s = np.cos(a), np.sin(a); return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
def about_y(V, px, pz, deg): o = np.array([px, 0, pz]); return (V - o) @ Ry(deg).T + o
def world(n):
    V, F = M[n]
    if n == "servo_horn_hip": V = V + np.array([AX, 0, HIPZ]); return V, F   # (hip horn mesh is in the hip frame)
    return V + np.array(O[n]), F
M["servo_horn_hip"] = (M["servo_horn_hip"][0] + np.array([0, 0, 0]), M["servo_horn_hip"][1])
def leg(lift=0, knee=0, yaw=0, theta=0, shin_alpha=1.0):
    out = []
    def fin(V):
        V = V.copy(); V[:, 0] -= YAWX; V = V @ Rz(yaw).T; V[:, 0] += YAWX; return V @ Rz(theta).T
    def th(V): return fin(about_y(V, AX, HIPZ, -lift))
    def sh(V): return fin(about_y(about_y(V, AX, KNZ, knee), AX, HIPZ, -lift))
    for n, c, T in [("coxa", COL["coxa"], fin), ("servo_horn_yaw", COL["horn"], fin), ("servo_horn_hip", COL["horn"], fin),
                    ("thigh", COL["thigh"], th), ("servo_case_hip", COL["case"], th), ("servo_horn_knee", COL["horn"], th),
                    ("shin", COL["shin"], sh), ("servo_case_knee", COL["case"], sh), ("pad", COL["pad"], sh)]:
        V, F = world(n) if n != "servo_horn_hip" else (M[n][0] + np.array([AX, 0, HIPZ]), M[n][1])
        out.append((T(V), F, c, shin_alpha if T is sh else 1.0))
    return out
def hub(alpha=1.0, lid=True):
    out = [(world("hub")[0], world("hub")[1], COL["hub"], alpha), (world("servo_case_yaw")[0], world("servo_case_yaw")[1], COL["case"], alpha)]
    if lid: out.append((world("lid")[0], world("lid")[1], COL["hub"], alpha))
    return out
def ring(z0):
    m = trimesh.load(os.path.join(VD, "..", "print", "CAL_ring_x2.stl")); return (np.asarray(m.vertices) + [0, 0, z0], np.asarray(m.faces), COL["ring"], 1.0)
def render(items, view, fn, ann=(), lim=None, size=(6, 7), light=(0.3, 0.5, 0.8), title=None):
    Rv = np.array(view, float); Lt = np.array(light, float); Lt /= np.linalg.norm(Lt)
    P, C, Dp = [], [], []
    for V, F, col, al in items:
        W = V @ Rv.T; t = W[F]
        n = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0]); n /= (np.linalg.norm(n, axis=1)[:, None] + 1e-12)
        sh = 0.45 + 0.55 * np.clip(n @ Lt, 0, 1); vis = n[:, 2] > 0
        for tt, s in zip(t[vis], sh[vis]):
            P.append(tt[:, :2]); Dp.append(tt[:, 2].mean()); C.append((*[min(1, c * s) for c in col], al))
    o = np.argsort(Dp)
    fig, ax = plt.subplots(figsize=size, dpi=140)
    ax.add_collection(PolyCollection([P[i] for i in o], facecolors=[C[i] for i in o], edgecolors=[C[i] for i in o], linewidths=0.25))
    allp = np.vstack(P); lo, hi = allp.min(0), allp.max(0)
    if lim: lo, hi = np.array(lim[0]), np.array(lim[1])
    pad = 0.08 * (hi - lo).max()
    ax.set_xlim(lo[0] - pad, hi[0] + pad); ax.set_ylim(lo[1] - pad, hi[1] + pad); ax.set_aspect("equal"); ax.axis("off")
    for a in ann: a(ax, Rv)
    if title: ax.set_title(title, fontsize=11)
    fig.tight_layout(); fig.savefig(fn, facecolor="white"); plt.close(fig); print("wrote", fn)
def label(p, txt, off, color="black"):
    def f(ax, Rv):
        q = np.array(p) @ Rv.T
        ax.annotate(txt, xy=q[:2], xytext=(q[0] + off[0], q[1] + off[1]), fontsize=9, color=color,
                    arrowprops=dict(arrowstyle="->", color=color, lw=1), ha="center")
    return f
def arc(center, r, a0, a1, txt, plane="xz", color="#c00"):
    def f(ax, Rv):
        t = np.radians(np.linspace(a0, a1, 40))
        if plane == "xz": pts = np.c_[center[0] + r * np.cos(t), np.full_like(t, center[1]), center[2] + r * np.sin(t)]
        else: pts = np.c_[center[0] + r * np.cos(t), center[1] + r * np.sin(t), np.full_like(t, center[2])]
        q = pts @ Rv.T
        ax.plot(q[:-3, 0], q[:-3, 1], color=color, lw=2)
        ax.annotate("", xy=q[-1, :2], xytext=q[-4, :2], arrowprops=dict(arrowstyle="-|>", color=color, lw=2))
        ax.text(q[len(q) // 2, 0], q[len(q) // 2, 1], txt, color=color, fontsize=10, fontweight="bold", ha="center", va="bottom")
    return f
SIDE = [[-1, 0, 0], [0, 0, 1], [0, 1, 0]]     # camera on +Y (the horn side), can wall on the left
# Fig 2: zero pose, one leg, horns marked
render(hub(alpha=1.0, lid=False) + leg(shin_alpha=0.25), SIDE, f"{OUTD}/fig2_zero_pose_horns.png",
       ann=[label((YAWX + 2, 25, ZH - 4), "yaw horn\n(under the coxa)", (34, 14)),
            label((AX, 25, HIPZ), "hip horn", (34, 4)), label((AX, 25, KNZ), "knee horn\n(through the shin window)", (36, 0)),
            label((42, 0, 100), "leg straight,\nskin in line\nwith the hub", (-28, -30))],
       lim=((-70, 0), (25, 185)), title="Zero pose = can shape (every horn goes on here)\nshin drawn see-through")
# Fig 3: the + directions the calibration asks for
render(hub(lid=False) + leg(lift=45, knee=30), SIDE, f"{OUTD}/fig3_wizard_moves.png",
       ann=[arc((AX, 30, HIPZ), 30, -90, -45, "") , label((AX - 22, 30, HIPZ - 26), "1  LIFT +\nswing out at the hip", (-10, -40), "#c00"),
            label((AX + 30, 30, KNZ + 10), "2  KNEE +\nfoot swings in", (25, -45), "#c00")],
       lim=((-95, 0), (25, 185)), title="Calibration: the hand moves, per leg")
# Fig 4: can mode with the two CAL rings
items = hub() + [x for a in (30, 150, 270) for x in leg(theta=a)] + [ring(3.0), ring(104.0)]
v = np.array([[0.70, 0.71, 0], [-0.25, 0.25, 0.94], [0, 0, 0]]); v[2] = np.cross(v[0], v[1]); v[1] = np.cross(v[2], v[0])
v /= np.linalg.norm(v, axis=1)[:, None]
render(items, v, f"{OUTD}/fig4_cal_rings.png", size=(5.5, 8),
       ann=[label((0, -44.5, 108), "CAL ring 2\njust below the hip", (55, 10)), label((0, -44.5, 8), "CAL ring 1\nat the feet", (55, 10))],
       title="Zeroing: folded, both rings on")
# Fig 1: top view schematic of legs A, B, C
fig, ax = plt.subplots(figsize=(4.6, 4.6), dpi=140)
for nm, a in zip("ABC", (30, 150, 270)):
    t = np.radians(np.linspace(a - 58, a + 58, 60))
    ax.fill(np.r_[42 * np.cos(t), 24 * np.cos(t[::-1])], np.r_[42 * np.sin(t), 24 * np.sin(t[::-1])], color=COL["shin"], alpha=0.85)
    ax.text(33 * np.cos(np.radians(a)), 33 * np.sin(np.radians(a)), nm, fontsize=18, ha="center", va="center", color="white", fontweight="bold")
t = np.radians(np.linspace(60, 120, 30)); ax.plot(50 * np.cos(t), 50 * np.sin(t), color="#c00", lw=2)
ax.annotate("", xy=(50 * np.cos(t[-1]), 50 * np.sin(t[-1])), xytext=(50 * np.cos(t[-3]), 50 * np.sin(t[-3])), arrowprops=dict(arrowstyle="-|>", color="#c00", lw=2))
ax.text(0, 54, "anticlockwise = yaw +", color="#c00", ha="center", fontsize=9)
ax.text(0, 0, "seen from\nabove", ha="center", va="center", fontsize=9)
ax.set_xlim(-60, 60); ax.set_ylim(-60, 62); ax.set_aspect("equal"); ax.axis("off")
ax.set_title("Pick any leg as A; B and C follow anticlockwise", fontsize=10)
fig.tight_layout(); fig.savefig(f"{OUTD}/fig1_leg_names.png", facecolor="white"); plt.close(fig); print("wrote fig1")
