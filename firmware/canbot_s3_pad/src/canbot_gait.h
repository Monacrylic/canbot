// CanBot gait maths: a straight port of canbot_bus.py (gait_angles, gait_angles_level, _ik) from Sid's laptop tool
// (4 Dec 2026 copy, level gait included) with the rev 5.0 leg numbers from the rev 5.0 pack (40 mm shin, stand
// 80/90). Pure maths, no Arduino calls, so test/gait_check.cpp can compare it with the Python on a PC.
#pragma once
#include <math.h>

namespace gait {

// Leg geometry (mm). Same constants as canbot_bus.py: CAD numbers scaled by SC.
const double SC = 84.1 / 66.2;
const double XM = 24.5 * SC, ZH = 107.2 * SC, HIPZ = 93.7 * SC, KNZ = 51.7 * SC, YAWX = 22.0 * SC;
const double L1 = HIPZ - KNZ;
const double HIP_DX = XM - YAWX, HIP_DZ = HIPZ - ZH;
const double TH[3] = {30.0 * M_PI / 180, 150.0 * M_PI / 180, 270.0 * M_PI / 180};   // legs A, B, C
const double STRIDE = 24 * SC, LIFT = 10 * SC, SWAY = 6 * SC;                       // ripple gait
// level-lid gait (sim-tuned 3 Dec 2026, CanBot/level_gait_rev5_0/RESULTS.md)
const double LV_FREQ = 1.6, LV_STRIDE = 14.59, LV_H = 3.69, LV_SWAY = 4.48, LV_BOB = -2.39, LV_DUTY = 0.64,
             LV_R = 89.81, LV_BZ = 60.0;

struct Geo {
  double L2;            // shin, knee axis to floor (rev 5.0: 40, rev 4.7: KNZ = 65.7)
  double standL, standK; // stand pose lift/knee, deg (rev 5.0: 80/90, rev 4.7: 85/85)
  double RF, HB;        // feet circle radius and hub height in stand (derived)
};

inline void setup(Geo& g, double shin, double standL, double standK) {
  g.L2 = shin; g.standL = standL; g.standK = standK;
  double sl = standL * M_PI / 180, sk = standK * M_PI / 180;
  g.RF = XM + L1 * sin(sl) - shin * sin(sk - sl);
  g.HB = -HIP_DZ - (-L1 * cos(sl) - shin * cos(sk - sl));
}

inline double smooth(double x) { return x * x * (3 - 2 * x); }

inline void ik(const Geo& g, double r, double v, double& p, double& k) {
  double d = hypot(r, v);
  double lo = fabs(L1 - g.L2) + 0.5, hi = L1 + g.L2 - 0.5;
  d = d < lo ? lo : (d > hi ? hi : d);
  double a = atan2(r, -v);
  double gg = acos((L1 * L1 + d * d - g.L2 * g.L2) / (2 * L1 * d));
  double b = acos((L1 * L1 + g.L2 * g.L2 - d * d) / (2 * L1 * g.L2));
  p = a + gg; k = M_PI - b;
}

// feet[i] = (off, lift) -> out[i] = (yaw, lift, knee) deg
inline void solve(const Geo& g, double R, double bz, double sx, double sy, const double feet[3][2], double out[3][3]) {
  for (int i = 0; i < 3; i++) {
    double t = TH[i], off = feet[i][0], lift = feet[i][1];
    double rx = R * cos(t) + off - sx, ry = R * sin(t) - sy, rz = lift - bz;
    double lx = rx * cos(t) + ry * sin(t), ly = -rx * sin(t) + ry * cos(t);
    double dx = lx - YAWX;
    double p, k;
    ik(g, hypot(dx, ly) - HIP_DX, rz - HIP_DZ, p, k);
    out[i][0] = atan2(ly, dx) * 180 / M_PI; out[i][1] = p * 180 / M_PI; out[i][2] = k * 180 / M_PI;
  }
}

// Ripple gait (the viewer's): phase 0..1, amplitude w 0..1, dirn +1 forward / -1 backward.
// Forward = +X in the CAD = 30 deg clockwise of leg A seen from above.
inline void ripple(const Geo& g, double phase, double w, int dirn, double out[3][3]) {
  double S = STRIDE * w, Hh = LIFT * w, feet[3][2];
  for (int i = 0; i < 3; i++) {
    double q = fmod(phase + i / 3.0, 1.0), off, lift;
    if (q < 2.0 / 3) { off = S / 2 - S * q * 1.5; lift = 0; }
    else { double u = (q - 2.0 / 3) * 3; off = -S / 2 + S * smooth(u); lift = Hh * sin(M_PI * u); }
    feet[i][0] = dirn * off; feet[i][1] = lift;
  }
  double sx = 0, sy = 0, sum = 0;
  if (Hh > 0) for (int i = 0; i < 3; i++) {
    double k = SWAY * w * feet[i][1] / Hh;
    sx -= k * cos(TH[i]); sy -= k * sin(TH[i]); sum += feet[i][1];
  }
  double bz = g.HB - (Hh > 0 ? 1.2 * sum / Hh : 0);
  solve(g, g.RF, bz, sx, sy, feet, out);
}

// Level-lid gait: low quick steps, feet on a wider circle. w = 0 is exactly the stand.
inline void level(const Geo& g, double phase, double w, int dirn, double out[3][3]) {
  double S = LV_STRIDE * w, h = LV_H * w;
  double R = g.RF + w * (LV_R - g.RF), bz0 = g.HB + w * (LV_BZ - g.HB), feet[3][2];
  for (int i = 0; i < 3; i++) {
    double q = fmod(phase + i / 3.0, 1.0), off, lift;
    if (q < LV_DUTY) { off = S / 2 - S * q / LV_DUTY; lift = 0; }
    else { double u = (q - LV_DUTY) / (1 - LV_DUTY); off = -S / 2 + S * smooth(u); lift = h * sin(M_PI * u); }
    feet[i][0] = dirn * off; feet[i][1] = lift;
  }
  double sx = 0, sy = 0, sum = 0;
  if (h > 0) for (int i = 0; i < 3; i++) {
    double k = LV_SWAY * w * feet[i][1] / h;
    sx -= k * cos(TH[i]); sy -= k * sin(TH[i]); sum += feet[i][1];
  }
  double bz = bz0 - (h > 0 ? LV_BOB * w * sum / h : 0);
  solve(g, R, bz, sx, sy, feet, out);
}

// The walk() safety check from canbot_bus.py.
inline bool safe(const double a[3]) {
  return fabs(a[0]) <= 30 && a[1] >= 0 && a[1] <= 120 && a[2] >= 0 && a[2] <= 120 && a[1] <= a[2] + 40;
}

}  // namespace gait
