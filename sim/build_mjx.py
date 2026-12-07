"""Make canbot_mjx.xml (rev 3.1 shin: core + screwed-on wing panels, treated as one rigid body): the same robot (masses, joints, servos, sensors, visuals) with a light
primitive collision model for GPU training in MuJoCo Playground (MJX / MuJoCo Warp).

Collision boxes follow the CAD: the can skin as short tangential boxes along the arc (chord sag
< 0.1 mm), the centre bands and ears as boxes, the hub and lid as cylinders.
Self-contact is limited to the pairs that matter: shin <-> shin (neighbouring legs) and
shin <-> hub / lid / other legs' coxa and thigh.
"""
import os, math, json
import numpy as np, mujoco

HERE = os.path.dirname(os.path.abspath(__file__))
mm = 1e-3
RO, RI_FLAT, SKIN = 33.1, 16.0, 2.4
ZH, HIPZ, KNZ, AX, YAWX, ZC, LIDZ, H = 107.2, 93.7, 51.7, 24.5, 22.0, 88.7, 141.0, 157.2
C_LO, C_HI, EP_LO, EN_HI, EAR = -13.15, 12.45, 12.85, -13.55, 16.95   # rev 3.2 hinge stack
WING_Y = 17.35
WING_A, HALF = math.degrees(math.asin(WING_Y / (RO - SKIN))), 58.0
FLOOR, SHIN, BODY = 1, 2, 4            # contact bits

full = mujoco.MjModel.from_xml_path(os.path.join(HERE, "canbot.xml"))
spec = mujoco.MjSpec.from_file(os.path.join(HERE, "canbot.xml"))
spec.option.timestep = 0.002
# exact inertia of every body from the full mesh model, then drop all mesh geoms (MJX pre-processes
# every mesh, and the detailed visual meshes blow up compile time and memory)
for b in spec.bodies:
    if b.name in ("world", ""): continue
    i = full.body(b.name).id
    b.explicitinertial = True
    b.mass = float(full.body_mass[i]); b.ipos = full.body_ipos[i].tolist(); b.iquat = full.body_iquat[i].tolist()
    b.inertia = full.body_inertia[i].tolist()
for g in list(spec.geoms):
    if g.type == mujoco.mjtGeom.mjGEOM_MESH:
        spec.delete(g)
for m in list(spec.meshes):
    spec.delete(m)
spec.compiler.inertiafromgeom = mujoco.mjtInertiaFromGeom.mjINERTIAFROMGEOM_FALSE
# drop the mesh collision pieces (class "col") and the pad mesh contact
for g in list(spec.geoms):
    if g.classname.name == "col":
        spec.delete(g)
    elif g.name.startswith("pad_"):
        g.contype = 0; g.conaffinity = 0
for m in list(spec.meshes):
    if "_" in m.name and m.name.split("_")[0] in ("shin", "thigh", "coxa") and m.name.split("_")[-1].isdigit():
        spec.delete(m)

def box(body, center, half, yaw_deg=0.0, kind=BODY, friction=0.45):
    q = np.zeros(4); mujoco.mju_axisAngle2Quat(q, np.array([0, 0, 1.0]), math.radians(yaw_deg))
    g = body.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, size=[h * mm for h in half], pos=[c * mm for c in center], quat=q)
    g.density = 0; g.group = 3; g.rgba = [0.9, 0.3, 0.2, 0.3]; g.friction = [friction, 0.005, 0.0002]
    if kind == SHIN: g.contype, g.conaffinity = SHIN, FLOOR | SHIN | BODY
    else:            g.contype, g.conaffinity = BODY, FLOOR | SHIN
    return g

def arc_boxes(body, origin, r0, r1, a0, a1, z0, z1, n, kind=SHIN, friction=0.45):
    """Tangential boxes approximating the annular sector r0..r1, angles a0..a1 (deg), z0..z1 (model mm)."""
    edges = np.linspace(a0, a1, n + 1)
    for lo, hi in zip(edges[:-1], edges[1:]):
        am = math.radians((lo + hi) / 2); half_ang = math.radians(hi - lo) / 2
        rm = (r0 + r1) / 2; chord = 2 * r1 * math.sin(half_ang)
        c = (rm * math.cos(am) - origin[0], rm * math.sin(am) - origin[1], (z0 + z1) / 2 - origin[2])
        box(body, c, ((r1 - r0) / 2, chord / 2 + 0.2, (z1 - z0) / 2), math.degrees(am), kind, friction)

for tag in "abc":
    coxa, thigh, shin = spec.body(f"coxa_{tag}"), spec.body(f"thigh_{tag}"), spec.body(f"shin_{tag}")
    O_Y, O_H, O_K = (YAWX, 0, ZH), (AX, 0, HIPZ), (AX, 0, KNZ)
    # coxa: block + two ear plates hanging below it
    box(coxa, ((RI_FLAT + RO) / 2 - O_Y[0], 0, (ZC + ZH - 0.1) / 2 - O_Y[2]), ((RO - RI_FLAT) / 2 - 0.6, EAR, (ZH - 0.1 - ZC) / 2))
    for y0, y1 in ((EP_LO, EAR), (-EAR, EN_HI)):
        box(coxa, ((RI_FLAT + 30.0) / 2 - O_Y[0], (y0 + y1) / 2, (HIPZ - 12.4 + ZC) / 2 - O_Y[2]), ((30.0 - RI_FLAT) / 2, (y1 - y0) / 2, (ZC - HIPZ + 12.4) / 2))
    # thigh: centre band above the knee slot, ear plates around the knee
    box(thigh, ((RI_FLAT + RO) / 2 - O_H[0], (C_LO + C_HI) / 2, (KNZ + 9 + HIPZ + 5.5) / 2 - O_H[2]), ((RO - RI_FLAT) / 2 - 0.6, (C_HI - C_LO) / 2, (HIPZ + 5.5 - KNZ - 9) / 2))
    for y0, y1 in ((EP_LO, EAR), (-EAR, EN_HI)):
        box(thigh, ((RI_FLAT + 30.0) / 2 - O_H[0], (y0 + y1) / 2, (KNZ - 9 + HIPZ - 18.6) / 2 - O_H[2]), ((30.0 - RI_FLAT) / 2, (y1 - y0) / 2, (HIPZ - 18.6 - KNZ + 9) / 2))
    # shin: centre band, the full-width foot block (as an arc), and the skin wings (as arcs)
    box(shin, ((RI_FLAT + RO) / 2 - O_K[0], (C_LO + C_HI) / 2, (KNZ + 5.5) / 2 - O_K[2]), ((RO - RI_FLAT) / 2 - 0.6, (C_HI - C_LO) / 2, (KNZ + 5.5) / 2), kind=SHIN)
    arc_boxes(shin, O_K, 19.0, RO, -WING_A, WING_A, 0, KNZ - 18.6, 4, friction=1.0)          # foot (TPU pad region)
    for s in (+1, -1):
        a0, a1 = sorted((s * WING_A, s * HALF))
        arc_boxes(shin, O_K, RO - SKIN, RO, a0, a1, 0, ZH - 0.8, 3)
        # rev 3.1: solid root of each screwed-on wing panel, inside the wall beside the foot block
        box(shin, ((19.0 + 24.0) / 2 - O_K[0], s * (WING_Y + 2.25), (0.3 + 26.0) / 2 - O_K[2]), (2.5, 2.25, (26.0 - 0.3) / 2), kind=SHIN)

hub = spec.body("hub")
# hub and lid as 16-sided convex prisms (MJX has no cylinder-box collision)
for name, z0, z1, r in (("hub_prism", ZH, LIDZ, RO), ("lid_prism", LIDZ, H, 31.0)):
    ang = np.linspace(0, 2 * np.pi, 16, endpoint=False)
    ring = np.stack([r * np.cos(ang), r * np.sin(ang)], 1) * mm
    verts = np.concatenate([np.c_[ring, np.full(16, (z0 - ZH) * mm)], np.c_[ring, np.full(16, (z1 - ZH) * mm)]])
    me = spec.add_mesh(); me.name = name; me.uservert = verts.reshape(-1).tolist()
    g = hub.add_geom(type=mujoco.mjtGeom.mjGEOM_MESH, meshname=name)
    g.density = 0; g.group = 3; g.contype, g.conaffinity = BODY, FLOOR | SHIN; g.rgba = [0.9, 0.3, 0.2, 0.3]
spec.geom("floor").contype = FLOOR; spec.geom("floor").conaffinity = FLOOR | SHIN | BODY
xml = spec.to_xml()
open(os.path.join(HERE, "canbot_mjx.xml"), "w").write(xml)
m = spec.compile()
print("canbot_mjx.xml: geoms", m.ngeom, "collision geoms", int(np.sum((m.geom_contype > 0) | (m.geom_conaffinity > 0))),
      "mass g", round(float(m.body_mass.sum()) * 1000, 1), "dt", m.opt.timestep)
