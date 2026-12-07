"""rev 4.1: viewer meshes (joint-local frames) -> ../viewer/models.json (base64 binary STL per part).
Servos use the official SC09 STEP (plus the modelled lead exit); horns are the stock cross horn with three arms cut off."""
import sys, io, os, json, base64, contextlib
import numpy as np, trimesh
sys.argv = ["x", "_out/cb_viewer"]
with contextlib.redirect_stdout(io.StringIO()):
    import canbot_model as M
from manifold3d import Manifold, Mesh
HERE = os.path.dirname(os.path.abspath(__file__))
# rev 4.1: the OFFICIAL SC09 model (Sid's STEP), coarse tessellation for display, + the modelled lead exit
REAL = M.to_trimesh(M.servo_local(horn=False)["lead"])
REAL = trimesh.util.concatenate([trimesh.load(os.path.join(HERE, "servo_step", "sc09_official_viewer.stl")), REAL])
H1 = trimesh.load(os.path.join(HERE, "servo_step", "sc09_horn_1arm_local.stl"))      # stock horn, three arms cut off
def tplace(tm, rows):
    T = np.vstack([np.array(rows, float), [0, 0, 0, 1]]); x = tm.copy(); x.apply_transform(T); return x
def horn(deg, rows):
    hs = M.to_trimesh(M.cylz(M.HORN_SCREW_R, M.HORN_H - M.HORN_COLLAR_H, M.HORN_H + M.HORN_SCREW_OUT, seg=32))
    x = trimesh.util.concatenate([H1, hs]); x.apply_transform(trimesh.transformations.rotation_matrix(np.radians(deg), [0, 0, 1]))
    x.apply_translation([0, 0, M.HORN_Z]); return tplace(x, rows)
O_BODY = (0, 0, M.ZH); O_YAW = (M.YAWX, 0, M.ZH); O_HIP = (M.AX, 0, M.HIPZ); O_KNEE = (M.AX, 0, M.KNZ)
parts = {
    "hub": (M.hub, O_BODY), "lid": (M.lid, O_BODY), "coxa": (M.coxa, O_YAW), "thigh": (M.thigh, O_HIP),
    "shin": (M.shin, O_KNEE), "pad": (M.pad, O_KNEE),
    "servo_case_hip": (tplace(REAL, M.M_HIP), O_HIP), "servo_horn_hip": (horn(M.HIP_HORN_DEG, M.M_HIP), O_HIP),
    "servo_case_knee": (tplace(REAL, M.M_KNEE), O_KNEE), "servo_horn_knee": (horn(M.KNEE_HORN_DEG, M.M_KNEE), O_KNEE),
    "servo_case_yaw": (trimesh.util.concatenate([tplace(REAL, M.M_YAW).apply_transform(trimesh.transformations.rotation_matrix(np.radians(a), [0, 0, 1])) for a in M.LEG_ANGLES]), O_BODY),
    "servo_horn_yaw": (horn(M.YAW_HORN_DEG, M.M_YAW), O_YAW),
    "pin_hip": (M.make_pivot_pin(M.HIPZ), O_HIP), "pin_knee": (M.make_pivot_pin(M.KNZ), O_KNEE),
}
for k, m in M.elec.items():
    parts["el_" + k] = (m, O_BODY)
if hasattr(M, "partition"): parts["partition"] = (M.partition, O_BODY)     # rev 5.0
out = {}
for name, (m, o) in parts.items():
    if isinstance(m, trimesh.Trimesh):
        tm = m.copy(); tm.apply_translation([-o[0], -o[1], -o[2]])
    else:
        tm = M.to_trimesh(m.translate([-o[0], -o[1], -o[2]]))
    out[name] = base64.b64encode(trimesh.exchange.stl.export_stl(tm)).decode()
Z0 = getattr(M, "Z0", 0.0)
out["dims"] = dict(H=M.H - Z0, ZH=M.ZH - Z0, HIPZ=M.HIPZ - Z0, KNZ=M.KNZ - Z0, LIDZ=M.LIDZ - Z0, AX=M.AX, YAWX=M.YAWX, RO=M.RO, X_IN=M.X_IN,
                   USBZ=getattr(M, "BOARD_Z", M.DECK_Z) + 1.6 + 2.8 - Z0, BOARDZ=getattr(M, "BOARD_Z", M.DECK_Z) - Z0)
dst = os.environ.get("VIEWER_OUT") or os.path.join(HERE, "..", "viewer", "models.json")
json.dump(out, open(dst, "w"))
print("wrote", dst, round(os.path.getsize(dst) / 1e6, 2), "MB")
