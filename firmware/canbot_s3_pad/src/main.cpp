// CanBot rev 5.0 - ESP32-S3 Super Mini as the robot's own controller, driven by an Xbox controller over Bluetooth LE.
// Replaces the laptop: canbot_bus.py (sit / stand / walk, ripple + level-lid gaits) and canbot_pad.py (the pad
// mapping) ported to firmware. The servos stay on the Waveshare bus servo adapter, now in UART mode.
//
// Xbox controller (same buttons as canbot_pad.py):
//   A                      stand (after a tip: get up from lying on its side, see getUp)
//   B                      sit (folds into the can)
//   left stick / D-pad up  walk forward while held (push further = faster)
//   left stick / D-pad dn  walk backward while held
//   release                eases out of the step and settles in stand
//   X                      full tip-over onto its side (from stand; sim-tuned, see tipFull)
//   D-pad right            sit/stand speed: 90 (default, max) -> 30 -> 60 -> 90 deg/s
//   Y                      tip over onto its side (from stand; then folds into the can)
//   Menu (small right button, "Start")    servos hold / go limp after sit and stand
//   View (the small left button, "Back")   gait: ripple <-> level (only while standing still)
//   LB + RB together       EMERGENCY: all servos limp at once (the robot drops)
//
// USB serial console (115200, one command per line), handy on the bench:
//   help, scan, pos, free all|<id>, stand, sit, tip, walk f|b <n>, gait [ripple|level], period <s>, speed <deg/s>,
//   hold on|off, legs [5.0|4.7], zero, show, defaults, pad, pad forget, wifi, wifi set, wifi off
//   Any key during a console move stops it (servos hold where they are).
//
// Wireless firmware upload (see canbot_ota.h): 'wifi set' once over USB, then  pio run -e ota -t upload
//
// Status LED (the RGB LED on GPIO 48): blue blink = looking for the controller, green = connected,
// red = emergency stop / error, purple = wireless firmware upload in progress.
//
// Wiring: see WIRING.md next to this folder. Bus servo adapter jumper on the UART position (not the USB one).
//   S3 GPIO 5 (BUS_TX) -> adapter TX pin,  S3 GPIO 6 (BUS_RX) -> adapter RX pin,  S3 GND -> adapter GND.

#include <Arduino.h>
#include <Preferences.h>
#include <XboxSeriesXControllerESP32_asukiaaa.hpp>
#include "canbot_gait.h"
#include "canbot_ota.h"

// ------------------------------------------------------------------ settings
const int BUS_TX = 5;               // S3 GPIO 5 -> bus adapter "TX" header pin
const int BUS_RX = 6;               // S3 GPIO 6 -> bus adapter "RX" header pin
const int BUS_DIR = -1;             // direction pin of a home-made half-duplex buffer, or -1 (Waveshare adapter: -1)
const uint32_t BUS_BAUD = 1000000;  // SCS0009 factory default
const int LED_PIN = 48;             // Super Mini RGB LED (WS2812)
const bool PAD_INVERT_Y = true;     // Xbox BLE reports stick up as 0; flip if 'pad' shows up as negative
const float DEAD = 0.35f;           // stick dead zone (same as canbot_pad.py)
const int FPS = 50;                 // frames per second for walking and sit/stand (same as the laptop)

const float CPD = 1024.0f / 300.0f; // counts per degree
const int MID = 511;

// ------------------------------------------------------------------ SCS bus (big-endian words), from canbot_bus_setup
HardwareSerial& BUS = Serial1;
enum { I_PING = 1, I_READ = 2, I_WRITE = 3, I_SYNC = 0x83 };
enum { A_ID = 5, A_MIN_LIM = 9, A_MAX_LIM = 11, A_TORQUE = 40, A_GOAL = 42, A_LOCK = 48, A_POS = 56, A_LOAD = 60, A_VOLT = 62, A_TEMP = 63 };
uint8_t txb[96]; int txn = 0;

void busSend(uint8_t id, uint8_t ins, const uint8_t* p, uint8_t n) {
  txn = 0;
  txb[txn++] = 0xFF; txb[txn++] = 0xFF; txb[txn++] = id; txb[txn++] = n + 2; txb[txn++] = ins;
  uint8_t sum = id + n + 2 + ins;
  for (int i = 0; i < n; i++) { txb[txn++] = p[i]; sum += p[i]; }
  txb[txn++] = ~sum;
  while (BUS.available()) BUS.read();
  if (BUS_DIR >= 0) digitalWrite(BUS_DIR, HIGH);
  BUS.write(txb, txn);
  BUS.flush();
  if (BUS_DIR >= 0) digitalWrite(BUS_DIR, LOW);
}

int rdByte(uint32_t until) {
  while ((int32_t)(millis() - until) < 0) { if (BUS.available()) return BUS.read(); }
  return -1;
}

// Reads the status packet from id into p (its parameters). Returns the parameter count, or -1. Skips our own echo.
int busReply(uint8_t id, uint8_t* p, int maxn, uint32_t ms = 6) {
  uint32_t until = millis() + ms;
  uint8_t pk[48];
  while (true) {
    int b = rdByte(until); if (b < 0) return -1;
    if (b != 0xFF) continue;
    b = rdByte(until); if (b < 0) return -1;
    if (b != 0xFF) continue;
    int pid = rdByte(until); if (pid == 0xFF) pid = rdByte(until);
    int len = rdByte(until);
    if (pid < 0 || len < 2 || len > 40) return -1;
    pk[0] = 0xFF; pk[1] = 0xFF; pk[2] = pid; pk[3] = len;
    uint8_t sum = pid + len;
    for (int i = 0; i < len; i++) { int c = rdByte(until); if (c < 0) return -1; pk[4 + i] = c; if (i < len - 1) sum += c; }
    if ((uint8_t)~sum != pk[3 + len]) continue;
    if (len + 4 == txn && memcmp(pk, txb, txn) == 0) continue;   // our own echo
    if (pid != id) continue;
    int n = len - 2;
    for (int i = 0; i < n && i < maxn; i++) p[i] = pk[5 + i];
    return n;
  }
}

bool ping(uint8_t id) { uint8_t p[4]; busSend(id, I_PING, nullptr, 0); return busReply(id, p, 4) >= 0; }
int readN(uint8_t id, uint8_t addr, uint8_t n, uint8_t* out) {
  uint8_t q[2] = {addr, n};
  for (int tries = 0; tries < 3; tries++) { busSend(id, I_READ, q, 2); if (busReply(id, out, n) == n) return n; }
  return -1;
}
int readWord(uint8_t id, uint8_t addr) { uint8_t b[2]; return readN(id, addr, 2, b) == 2 ? (b[0] << 8 | b[1]) : -1; }
int readByte(uint8_t id, uint8_t addr) { uint8_t b[1]; return readN(id, addr, 1, b) == 1 ? b[0] : -1; }
bool writeBytes(uint8_t id, uint8_t addr, const uint8_t* d, uint8_t n) {
  uint8_t q[16]; q[0] = addr; memcpy(q + 1, d, n);
  uint8_t p[4];
  for (int tries = 0; tries < 3; tries++) { busSend(id, I_WRITE, q, n + 1); if (busReply(id, p, 4) >= 0) return true; }
  return false;
}
bool torque(uint8_t id, bool on) { uint8_t v = on ? 1 : 0; return writeBytes(id, A_TORQUE, &v, 1); }
bool goal(uint8_t id, int pos) {   // position, time 0, speed 1000: our own ramps set the pace
  pos = constrain(pos, 0, 1023);
  uint8_t d[6] = {(uint8_t)(pos >> 8), (uint8_t)pos, 0, 0, (uint8_t)(1000 >> 8), (uint8_t)(1000 & 0xFF)};
  return writeBytes(id, A_GOAL, d, 6);
}
int readPos(uint8_t id) { return readWord(id, A_POS); }
int readPosAvg(uint8_t id) {
  long s = 0; int n = 0;
  for (int i = 0; i < 5; i++) { int v = readPos(id); if (v >= 0) { s += v; n++; } delay(5); }
  return n ? (int)(s / n) : -1;
}
// One SYNC WRITE packet (no replies) setting the goal of many servos.
void syncGoal(const uint8_t* id, const float* cnt, int n) {
  uint8_t d[2 + 9 * 7]; int k = 0;
  d[k++] = A_GOAL; d[k++] = 6;
  for (int i = 0; i < n; i++) {
    int pos = constrain((int)lroundf(cnt[i]), 0, 1023);
    d[k++] = id[i]; d[k++] = pos >> 8; d[k++] = pos & 0xFF; d[k++] = 0; d[k++] = 0; d[k++] = 1000 >> 8; d[k++] = 1000 & 0xFF;
  }
  busSend(0xFE, I_SYNC, d, k);
}

// ------------------------------------------------------------------ calibration and settings (ESP32 flash)
// Defaults = Sid's leg_cal.json (laptop, 4 Dec 2026). 'zero' re-captures the zeros (keeps IDs and directions).
struct Cal { uint32_t magic; uint8_t id[3][3]; int16_t zero[3][3]; int8_t sgn[3][3]; };
const uint32_t MAGIC = 0xCA1B0050;
const Cal CAL_DEFAULT = {MAGIC,
  {{1, 2, 3}, {4, 5, 6}, {7, 8, 9}},
  {{501, 507, 477}, {476, 564, 501}, {542, 504, 511}},
  {{1, -1, 1}, {1, -1, 1}, {1, -1, 1}}};
Cal cal;
Preferences prefs;
const char* LEG = "ABC";
const char* JN[3] = {"yaw", "lift", "knee"};

gait::Geo geo;
int legsRev = 50;                   // 50 = rev 5.0 legs (40 mm shin, stand 80/90), 47 = rev 4.7 (65.7 mm, 85/85)
void setLegs(int rev) {
  legsRev = rev == 47 ? 47 : 50;
  if (legsRev == 47) gait::setup(geo, gait::KNZ, 85, 85); else gait::setup(geo, 40.0, 80, 90);
}

void saveCal() { prefs.putBytes("cal", &cal, sizeof cal); }
void loadSettings() {
  prefs.begin("canbot", false);
  if (prefs.getBytes("cal", &cal, sizeof cal) != sizeof cal || cal.magic != MAGIC) cal = CAL_DEFAULT;
  setLegs(prefs.getInt("legs", 50));
}

// ------------------------------------------------------------------ Xbox controller (runs in its own task)
XboxSeriesXControllerESP32_asukiaaa::Core xbox;
struct PadState { bool conn; float y; bool A, B, X, Y, back, start, right, estop; };
PadState padShared = {};
portMUX_TYPE padMux = portMUX_INITIALIZER_UNLOCKED;
volatile bool estopFlag = false;
volatile bool padForget = false;
String padAddr; volatile int padBattery = 0;

void padTask(void*) {
  xbox.begin();
  bool wasEstop = false, wasConn = false;
  while (true) {
    if (padForget) { NimBLEDevice::deleteAllBonds(); padForget = false; }
    xbox.onLoop();
    PadState s = {};
    s.conn = xbox.isConnected() && !xbox.isWaitingForFirstNotification();
    if (s.conn) {
      auto& n = xbox.xboxNotif;
      float y = (float)n.joyLVert / XboxControllerNotificationParser::maxJoy * 2.0f - 1.0f;
      if (PAD_INVERT_Y) y = -y;
      if (n.btnDirUp) y = 1.0f; else if (n.btnDirDown) y = -1.0f;
      s.y = y; s.A = n.btnA; s.B = n.btnB; s.X = n.btnX; s.Y = n.btnY;
      s.back = n.btnSelect; s.start = n.btnStart; s.right = n.btnDirRight; s.estop = n.btnLB && n.btnRB;
      if (!wasConn) { padAddr = xbox.buildDeviceAddressStr(); }
      padBattery = xbox.battery;
    }
    if (s.estop && !wasEstop) estopFlag = true;   // seen by every motion loop within one frame
    wasEstop = s.estop; wasConn = s.conn;
    portENTER_CRITICAL(&padMux); padShared = s; portEXIT_CRITICAL(&padMux);
    vTaskDelay(pdMS_TO_TICKS(5));
  }
}
PadState padGet() { PadState s; portENTER_CRITICAL(&padMux); s = padShared; portEXIT_CRITICAL(&padMux); return s; }

// ------------------------------------------------------------------ LED
uint8_t ledR, ledG, ledB; uint32_t ledRedUntil = 0;
void ledSet(uint8_t r, uint8_t g, uint8_t b) {
  if (r == ledR && g == ledG && b == ledB) return;
  ledR = r; ledG = g; ledB = b;
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  rgbLedWrite(LED_PIN, r, g, b);
#else
  neopixelWrite(LED_PIN, r, g, b);
#endif
}
void otaStarting() {   // called by ArduinoOTA when a wireless upload begins (the robot is idle: loop() is running)
  Con.println("OTA: wireless firmware upload starting (servos keep holding)");
  ledSet(30, 0, 30);
}
void ledUpdate() {
  if ((int32_t)(millis() - ledRedUntil) < 0) ledSet(40, 0, 0);
  else if (padGet().conn) ledSet(0, 25, 0);
  else ledSet(0, 0, (millis() / 400) % 2 ? 30 : 0);
}

// ------------------------------------------------------------------ motion
enum { POSE_UNKNOWN = -1, POSE_STAND = 0, POSE_SIT = 1 };
int lastPose = POSE_UNKNOWN;
bool lying = false;                 // on its side after a tip (or a failed get-up): A runs the get-up
float dps = 90.0f;                  // sit/stand joint speed
bool hold = true;                   // servos keep holding after sit/stand
int gaitSel = 0;                    // 0 ripple, 1 level
const char* GAIT_NAME[2] = {"ripple", "level"};
// default s per cycle (console walk), pad slow / fast s per cycle, ramp-in s (as GAITS in canbot_bus.py)
const float G_DEF[2] = {2.5f, 0.625f}, G_SLOW[2] = {2.5f, 1.25f}, G_FAST[2] = {1.25f, 0.625f}, G_RAMP[2] = {1.25f, 1.0f};
float gPeriod[2] = {2.5f, 0.625f};
bool consoleMove = false;           // a console command is moving: any key stops it

bool stopReq() {
  if (estopFlag) return true;
  if (consoleMove && conAvailable()) { while (conAvailable()) conRead(); Con.println("stopped (holding)"); return true; }
  return false;
}
// Waits until t (millis), returns false if a stop was asked for.
bool waitUntil(uint32_t t) {
  while ((int32_t)(millis() - t) < 0) { if (stopReq()) return false; delay(1); }
  return !stopReq();
}

float poseDeg(int pose, int j) { return pose == POSE_SIT || j == 0 ? 0.0f : (j == 1 ? geo.standL : geo.standK); }
float cnt(int L, int j, float deg) { return cal.zero[L][j] + cal.sgn[L][j] * deg * CPD; }
float degOf(int L, int j, int c) { return (c - cal.zero[L][j]) / (cal.sgn[L][j] * CPD); }
void allIds(uint8_t* ids) { for (int L = 0; L < 3; L++) for (int j = 0; j < 3; j++) ids[L * 3 + j] = cal.id[L][j]; }
void torqueAll(bool on) { for (int L = 0; L < 3; L++) for (int j = 0; j < 3; j++) torque(cal.id[L][j], on); }

void doEstop() {
  for (int k = 0; k < 2; k++) torqueAll(false);   // twice: a dropped packet must not leave one servo powered
  lastPose = POSE_UNKNOWN;
  estopFlag = false;
  ledRedUntil = millis() + 1500;
  Con.println("EMERGENCY STOP: all servos limp");
}

// One servo ramped to target (the laptop's move_one, holding). For the step-by-step fallback.
bool moveOne(uint8_t id, float target) {
  int start = readPos(id);
  if (start < 0) { Con.printf("ID %d not answering, stopped\n", id); return false; }
  goal(id, start);
  torque(id, true);
  if (fabsf(target - start) >= 3) {
    int steps = max(1, (int)(fabsf(target - start) / (dps * CPD) * FPS));
    uint32_t t0 = millis();
    for (int i = 1; i <= steps; i++) {
      goal(id, (int)lroundf(start + (target - start) * i / steps));
      if (!waitUntil(t0 + i * 1000 / FPS)) return false;
    }
    if (!waitUntil(millis() + 100)) return false;
  }
  return true;
}

// Step mode (canbot_bus.py move_legs): one servo at a time in 10 deg slices keeping lift ~ knee. Used when the legs
// start far off the lift = knee path (after an emergency stop or hand-moving), where moving all together could swing
// the feet into each other under the hub.
bool moveStep(int pose) {
  Con.println("legs are off the lift = knee path: moving one servo at a time");
  const float step = 10.0f;
  float tl = poseDeg(pose, 1), tk = poseDeg(pose, 2);
  for (int L = 0; L < 3; L++) if (!moveOne(cal.id[L][0], cnt(L, 0, 0))) return false;
  float cur[3][2];
  for (int L = 0; L < 3; L++) {
    int pl = readPos(cal.id[L][1]), pk = readPos(cal.id[L][2]);
    if (pl < 0 || pk < 0) { Con.printf("leg %c not answering\n", LEG[L]); return false; }
    cur[L][0] = max(0.0f, degOf(L, 1, pl)); cur[L][1] = max(0.0f, degOf(L, 2, pk));
  }
  for (int guard = 0; guard < 200; guard++) {
    bool done = true;
    for (int L = 0; L < 3; L++) if (fabsf(cur[L][0] - tl) > 0.5f || fabsf(cur[L][1] - tk) > 0.5f) done = false;
    if (done) break;
    for (int L = 0; L < 3; L++) {
      float nl = cur[L][0] + constrain(tl - cur[L][0], -step, step);
      float nk = cur[L][1] + constrain(tk - cur[L][1], -step, step);
      nl = min(nl, nk + 40);                                  // lift <= knee + 40
      int order[2][2] = {{2, 1}, {1, 2}};                     // stand: knee then lift; sit: lift then knee
      for (int s = 0; s < 2; s++) {
        int j = order[pose == POSE_STAND ? 0 : 1][s];
        float c = cnt(L, j, j == 1 ? nl : nk);
        if (c < 0 || c > 1023) { Con.printf("leg %c %s: count %.0f outside the servo's range, stopped\n", LEG[L], JN[j], c); return false; }
        if (!moveOne(cal.id[L][j], c)) return false;
      }
      cur[L][0] = nl; cur[L][1] = nk;
    }
  }
  if (!hold) torqueAll(false);
  lastPose = pose;
  return true;
}

// All 9 servos together, eased, straight line in joint space (canbot_bus.py move_smooth).
bool moveSmooth(int pose) {
  uint8_t ids[9]; float st[9], en[9];
  allIds(ids);
  for (int L = 0; L < 3; L++) {
    for (int j = 0; j < 3; j++) {
      int p = readPos(cal.id[L][j]);
      if (p < 0) { Con.printf("leg %c %s (ID %d) not answering\n", LEG[L], JN[j], cal.id[L][j]); ledRedUntil = millis() + 1500; return false; }
      float e = cnt(L, j, poseDeg(pose, j));
      if (e < 0 || e > 1023) { Con.printf("leg %c %s: target count %.0f outside the servo's range\n", LEG[L], JN[j], e); return false; }
      st[L * 3 + j] = p; en[L * 3 + j] = e;
    }
    float l0 = degOf(L, 1, st[L * 3 + 1]), k0 = degOf(L, 2, st[L * 3 + 2]);
    if (fabsf(l0 - k0) > 25) return moveStep(pose);
  }
  float dmax = 0;
  for (int i = 0; i < 9; i++) dmax = max(dmax, fabsf(en[i] - st[i]) / CPD);
  int n = max(1, (int)(dmax / dps * FPS));
  syncGoal(ids, st, 9);
  for (int i = 0; i < 9; i++) torque(ids[i], true);
  uint32_t t0 = millis();
  float c[9];
  for (int i = 1; i <= n; i++) {
    float f = (float)i / n; f = f * f * (3 - 2 * f);
    for (int k = 0; k < 9; k++) c[k] = st[k] + (en[k] - st[k]) * f;
    syncGoal(ids, c, 9);
    if (!waitUntil(t0 + (uint32_t)i * 1000 / FPS)) { lastPose = POSE_UNKNOWN; return false; }
  }
  if (!waitUntil(millis() + 300)) { lastPose = POSE_UNKNOWN; return false; }
  if (!hold) torqueAll(false);
  lastPose = pose;
  return true;
}

bool gaitFrame(int g, double phase, double w, int dirn) {
  double a[3][3];
  if (g == 1) gait::level(geo, phase, w, dirn, a); else gait::ripple(geo, phase, w, dirn, a);
  uint8_t ids[9]; float c[9];
  for (int L = 0; L < 3; L++) {
    if (!gait::safe(a[L])) {
      Con.printf("gait frame out of the safe range on leg %c: %.0f/%.0f/%.0f, stopped\n", LEG[L], a[L][0], a[L][1], a[L][2]);
      return false;
    }
    for (int j = 0; j < 3; j++) { ids[L * 3 + j] = cal.id[L][j]; c[L * 3 + j] = cnt(L, j, a[L][j]); }
  }
  syncGoal(ids, c, 9);
  return true;
}

// Tip over onto its side (the sim's tip_pose, rev 4.1 onwards): from stand, legs B and C fold to can mode while leg A
// tucks up off the floor (lift = knee = 120), so the hub falls over towards A. Then all legs fold into the can.
// Open loop (no accelerometer yet). Afterwards it lies on its side in can mode: stand it up by hand, then A.
bool tipOver() {
  if (lastPose != POSE_STAND) { Con.println("stand first (A), then tip"); return false; }
  uint8_t ids[9]; float st[9], tuck[9], c[9];
  allIds(ids);
  for (int L = 0; L < 3; L++) for (int j = 0; j < 3; j++) {
    int p = readPos(cal.id[L][j]);
    st[L * 3 + j] = p >= 0 ? p : cnt(L, j, poseDeg(POSE_STAND, j));
    tuck[L * 3 + j] = cnt(L, j, L == 0 && j > 0 ? 120.0f : 0.0f);
    if (tuck[L * 3 + j] < 0 || tuck[L * 3 + j] > 1023) { Con.printf("leg %c %s: tip target outside the servo's range\n", LEG[L], JN[j]); return false; }
  }
  torqueAll(true);
  Con.println("tipping over (towards leg A)");
  lastPose = POSE_UNKNOWN;
  // 0.4 s eased into the tuck, hold until 1.0 s while it falls, then 0.4 s eased into the can.
  const int n1 = FPS * 4 / 10, nHold = FPS * 6 / 10, n2 = FPS * 4 / 10;
  uint32_t t0 = millis();
  for (int i = 1; i <= n1 + nHold + n2; i++) {
    float f;
    if (i <= n1) { f = (float)i / n1; f = f * f * (3 - 2 * f); for (int k = 0; k < 9; k++) c[k] = st[k] + (tuck[k] - st[k]) * f; }
    else if (i <= n1 + nHold) { for (int k = 0; k < 9; k++) c[k] = tuck[k]; }
    else {
      f = (float)(i - n1 - nHold) / n2; f = f * f * (3 - 2 * f);
      for (int L = 0; L < 3; L++) for (int j = 0; j < 3; j++) { int k = L * 3 + j; c[k] = tuck[k] + (cnt(L, j, 0) - tuck[k]) * f; }
    }
    syncGoal(ids, c, 9);
    if (!waitUntil(t0 + (uint32_t)i * 1000 / FPS)) return false;
  }
  if (!waitUntil(millis() + 300)) return false;
  if (!hold) torqueAll(false);
  lastPose = POSE_SIT; lying = true;   // all joints at 0 = can mode, same as sit
  Con.println("on its side in can mode. A gets it up (or set it upright by hand, then A).");
  return true;
}

// Full tip-over, found in the rev 5.0 MuJoCo sim (6 Dec 2026) because the move above rocks back upright on the real
// robot (and in the sim). Keyframes per leg (yaw, lift, knee) in deg, eased between them like the sim's keyframe_pose:
// B and C swing their yaw and drop while A pushes its lift up to 111, which throws the hub over towards leg A; then all
// fold. In the sim it lands on its side in 24 of 24 variations (floor grip x0.4-1.2, bus delay 4-20 ms, mass +-15 %,
// 3 or 6 A supply), peak ~4.6 A, rail stays above 4.9 V. Open loop.
struct Key { float t; float a[3][3]; };
const Key TIP_FULL[] = {
  {0.00f, {{0, 80.0f, 90.0f},  {0, 80.0f, 90.0f},       {0, 80.0f, 90.0f}}},
  {0.29f, {{0, 83.5f, 99.1f},  {14.5f, 76.3f, 69.6f},   {-14.5f, 76.3f, 69.6f}}},
  {0.77f, {{0, 111.1f, 97.0f}, {-13.3f, 51.8f, 92.0f},  {13.3f, 51.8f, 92.0f}}},
  {1.32f, {{0, 33.6f, 94.3f},  {0, 36.2f, 31.7f},       {0, 36.2f, 31.7f}}},
  {1.92f, {{0, 33.6f, 94.3f},  {0, 36.2f, 31.7f},       {0, 36.2f, 31.7f}}},   // hold while it lands
  {2.32f, {{0, 0, 0},          {0, 0, 0},               {0, 0, 0}}},           // fold into the can
};

bool tipFull() {
  if (lastPose != POSE_STAND) { Con.println("stand first (A), then X"); return false; }
  const int nk = sizeof TIP_FULL / sizeof TIP_FULL[0];
  for (int i = 0; i < nk; i++) for (int L = 0; L < 3; L++) {
    double a[3] = {TIP_FULL[i].a[L][0], TIP_FULL[i].a[L][1], TIP_FULL[i].a[L][2]};
    if (!gait::safe(a)) { Con.println("tip keyframe outside the safe range"); return false; }
    for (int j = 0; j < 3; j++) { float c = cnt(L, j, TIP_FULL[i].a[L][j]); if (c < 0 || c > 1023) { Con.printf("leg %c %s: tip target outside the servo's range\n", LEG[L], JN[j]); return false; } }
  }
  uint8_t ids[9]; float c[9];
  allIds(ids);
  torqueAll(true);
  Con.println("full tip-over (falls towards leg A)");
  lastPose = POSE_UNKNOWN;
  uint32_t t0 = millis();
  int n = (int)(TIP_FULL[nk - 1].t * FPS);
  for (int i = 1; i <= n; i++) {
    float t = (float)i / FPS;
    int s = 1; while (s < nk - 1 && t > TIP_FULL[s].t) s++;
    float u = (t - TIP_FULL[s - 1].t) / (TIP_FULL[s].t - TIP_FULL[s - 1].t);
    u = constrain(u, 0.0f, 1.0f); u = u * u * (3 - 2 * u);
    for (int L = 0; L < 3; L++) for (int j = 0; j < 3; j++)
      c[L * 3 + j] = cnt(L, j, TIP_FULL[s - 1].a[L][j] + (TIP_FULL[s].a[L][j] - TIP_FULL[s - 1].a[L][j]) * u);
    syncGoal(ids, c, 9);
    if (!waitUntil(t0 + (uint32_t)i * 1000 / FPS)) return false;
  }
  if (!waitUntil(millis() + 300)) return false;
  if (!hold) torqueAll(false);
  lastPose = POSE_SIT; lying = true;
  Con.println("on its side in can mode. A gets it up (or set it upright by hand, then A).");
  return true;
}

// ------------------------------------------------------------------ blind get-up (no accelerometer)
// Found in the rev 5.0 MuJoCo sim (6 Dec 2026, canbot_s3_pad/tools/getup/). The servos are the sensor:
//  1. STAR    legs spread one after another (A, B, C, 0.8 s apart) to lift = knee = 80. Lying on its side, it rolls
//             into one of a few fixed resting positions whatever angle it started at.
//  2. SENSE   read the 9 servo loads. Resting on two legs: the top leg's lift servo reads the highest load.
//             Propped on one leg: that leg's knee stalls (real: -70 %) -> fold it while a neighbour
//             swings its yaw, re-spread, read again (up to 4 times).
//  3. MOVE    three keyframes by role (top leg, the two bottom legs mirrored), then stand.
//  4. STAND   (no upright check: the real servos read ~0 load while standing; press A again if it didn't make it)
// Sim: 192/192 (24 lying angles, both sides, x8 variations: grip 0.4-1.2, 20 ms bus delay, +15 % mass, servos at
// 80 %, 3 A supply). The thresholds below are the sim's numbers: 'loads' on the console shows the real ones.
const float STAR_E = 80.0f, STAR_GAP = 0.8f;
const float YAW_LOADED = 12.0f, KNEE_STALL = 45.0f, LIFT_STANDING = 12.0f;   // % of full load
// role frames: {top leg (yaw, lift, knee)}, {bottom leg 1 = next after the top leg A->B->C->A}, bottom leg 2 = mirror
struct RoleKey { float t; float top[3]; float b1[3]; };
const RoleKey GETUP[] = {
  {0.000f, {0, 80.0f, 80.0f}, {0, 80.0f, 80.0f}},
  {0.289f, {0, 39.5f, 82.8f}, {6.3f, 39.2f, 107.9f}},
  {0.471f, {0, 76.9f, 71.3f}, {9.2f, 75.9f, 67.4f}},
  {1.331f, {0, 40.0f, 20.0f}, {-0.8f, 0.0f, 0.0f}},
};
float curDeg[9];                    // last commanded joint angles (deg), for the get-up's own moves

float readLoad(uint8_t id) {        // present load, % of full (sign = direction), NAN if no answer
  int v = readWord(id, A_LOAD);
  if (v < 0) return NAN;
  float p = (v & 0x3FF) / 10.0f;
  return (v & 0x400) ? -p : p;
}
bool readLoads(float ld[3][3]) {
  for (int L = 0; L < 3; L++) for (int j = 0; j < 3; j++) {
    ld[L][j] = readLoad(cal.id[L][j]);
    if (isnan(ld[L][j])) { Con.printf("leg %c %s (ID %d) not answering\n", LEG[L], JN[j], cal.id[L][j]); return false; }
  }
  Con.printf("  loads %%  A %+.0f %+.0f %+.0f   B %+.0f %+.0f %+.0f   C %+.0f %+.0f %+.0f  (yaw lift knee)\n",
             ld[0][0], ld[0][1], ld[0][2], ld[1][0], ld[1][1], ld[1][2], ld[2][0], ld[2][1], ld[2][2]);
  return true;
}
void sendDeg(const float d[9]) {
  uint8_t ids[9]; float c[9]; allIds(ids);
  for (int L = 0; L < 3; L++) for (int j = 0; j < 3; j++) c[L * 3 + j] = cnt(L, j, d[L * 3 + j]);
  syncGoal(ids, c, 9);
  memcpy(curDeg, d, sizeof curDeg);
}
// Eased move of all joints from curDeg to `to` in secs, then hold for `hold` s.
bool easeTo(const float to[9], float secs, float hold) {
  float from[9], d[9]; memcpy(from, curDeg, sizeof from);
  int n = max(1, (int)(secs * FPS)); uint32_t t0 = millis();
  for (int i = 1; i <= n; i++) {
    float u = (float)i / n; u = u * u * (3 - 2 * u);
    for (int k = 0; k < 9; k++) d[k] = from[k] + (to[k] - from[k]) * u;
    sendDeg(d);
    if (!waitUntil(t0 + (uint32_t)i * 1000 / FPS)) return false;
  }
  return waitUntil(millis() + (uint32_t)(hold * 1000));
}
bool foldToCan() {                  // from wherever the legs are: read them, then 0.6 s to all zeros
  for (int L = 0; L < 3; L++) for (int j = 0; j < 3; j++) {
    int p = readPos(cal.id[L][j]); curDeg[L * 3 + j] = p >= 0 ? degOf(L, j, p) : 0;
  }
  sendDeg(curDeg); torqueAll(true);
  float z[9] = {0}; return easeTo(z, 0.6f, 0.4f);
}
bool spreadStar() {                 // staggered: leg A, then B, then C, each 0.5 s, 0.8 s apart; then let it settle
  float d[9] = {0}; uint32_t t0 = millis();
  int n = (int)((2 * STAR_GAP + 0.5f) * FPS);
  for (int i = 1; i <= n; i++) {
    float t = (float)i / FPS;
    for (int L = 0; L < 3; L++) {
      float u = constrain((t - L * STAR_GAP) / 0.5f, 0.0f, 1.0f); u = u * u * (3 - 2 * u);
      d[L * 3] = 0; d[L * 3 + 1] = d[L * 3 + 2] = STAR_E * u;
    }
    sendDeg(d);
    if (!waitUntil(t0 + (uint32_t)i * 1000 / FPS)) return false;
  }
  return waitUntil(millis() + 1000);
}
float* starPose() { static float s[9]; for (int L = 0; L < 3; L++) { s[L * 3] = 0; s[L * 3 + 1] = s[L * 3 + 2] = STAR_E; } return s; }

// Returns the top leg (0-2), 3 = already upright, -1 = couldn't tell.
int senseTopLeg() {
  for (int attempt = 0; attempt < 4; attempt++) {
    float ld[3][3];
    if (!readLoads(ld)) return -1;
    int stall = -1; float kmax = 0;
    for (int L = 0; L < 3; L++) if (fabsf(ld[L][2]) > kmax) { kmax = fabsf(ld[L][2]); stall = L; }
    if (kmax >= KNEE_STALL) {                           // propped on one leg: fold it, swing a neighbour, re-spread
      Con.printf("  propped on leg %c: refolding it\n", LEG[stall]);
      float f[9]; memcpy(f, starPose(), sizeof f);
      f[stall * 3 + 1] = f[stall * 3 + 2] = 0;
      f[((stall + 1 + attempt) % 3) * 3] = 20.0f;
      if (!easeTo(f, 0.5f, 1.5f) || !easeTo(starPose(), 0.5f, 1.0f)) return -1;
      continue;
    }
    // Resting on two legs: the top leg's lift servo reads the highest (signed) load. The real servos gave
    // A -6, B -8, C +8 with C on top (6 Dec 2026); the sim agrees in all 192 cases. (Yaw loads, the sim's first
    // idea, read only 0-8 % on the real servos.)
    int top = 0;
    for (int L = 1; L < 3; L++) if (ld[L][1] > ld[top][1]) top = L;
    Con.printf("  lying on legs %c and %c, leg %c on top\n", LEG[(top + 1) % 3], LEG[(top + 2) % 3], LEG[top]);
    return top;
  }
  return -1;
}

bool isStanding() {
  float ld[3][3];
  if (!readLoads(ld)) return false;
  for (int L = 0; L < 3; L++)
    if (fabsf(ld[L][1]) < LIFT_STANDING || fabsf(ld[L][0]) >= YAW_LOADED || fabsf(ld[L][2]) >= KNEE_STALL) return false;
  return true;
}

bool getUp() {
  Con.println("get-up (no accelerometer: servo loads)");
  lastPose = POSE_UNKNOWN;
  for (int tryN = 1; tryN <= 3; tryN++) {
    Con.printf("try %d\n", tryN);
    if (!foldToCan() || !spreadStar()) return false;
    int top = senseTopLeg();
    if (top < 0) continue;
    if (top < 3) {
      int b1 = (top + 1) % 3, b2 = (top + 2) % 3;
      const int nk = sizeof GETUP / sizeof GETUP[0];
      float prevT = 0;
      for (int k = 1; k < nk; k++) {
        float d[9];
        for (int j = 0; j < 3; j++) { d[top * 3 + j] = GETUP[k].top[j]; d[b1 * 3 + j] = GETUP[k].b1[j]; d[b2 * 3 + j] = GETUP[k].b1[j]; }
        d[b2 * 3] = -GETUP[k].b1[0];                    // mirrored yaw
        if (!easeTo(d, GETUP[k].t - prevT, 0)) return false;
        prevT = GETUP[k].t;
      }
      if (!waitUntil(millis() + 200)) return false;
    }
    float st[9];
    for (int L = 0; L < 3; L++) { st[L * 3] = 0; st[L * 3 + 1] = geo.standL; st[L * 3 + 2] = geo.standK; }
    if (!easeTo(st, 0.6f, 1.0f)) return false;
    // The real SCS0009s report almost no load while holding a stand (6 Dec 2026: lift 0-8 %, sim said 27 %), so the
    // load-based upright check can't be trusted yet: log the loads and accept. Press A again if it didn't make it.
    isStanding();
    lastPose = POSE_STAND; lying = false; Con.println("get-up done (if it's not standing, press A again)"); return true;
  }
  foldToCan();
  lastPose = POSE_SIT; lying = true;
  Con.println("get-up failed 3 times: folded into the can. Send me the 'loads' lines above.");
  ledRedUntil = millis() + 1500;
  return false;
}

// Console: walk n cycles, from and back to stand (canbot_bus.py walk).
bool walkCycles(int dirn, int cycles) {
  if (lastPose != POSE_STAND && !moveSmooth(POSE_STAND)) return false;
  torqueAll(true);
  int g = gaitSel;
  float period = gPeriod[g];
  float ramp = max(0.5f * period, g == 1 ? G_RAMP[1] : 0.0f) * FPS;
  int n = (int)(cycles * period * FPS + 2 * ramp);
  uint32_t t0 = millis();
  for (int i = 0; i <= n; i++) {
    float w = max(0.0f, min(1.0f, min(i / ramp, (n - i) / ramp)));
    if (!gaitFrame(g, fmod(i / (period * FPS), 1.0), w, dirn)) { lastPose = POSE_UNKNOWN; return false; }
    if (!waitUntil(t0 + (uint32_t)((i + 1) * 1000 / FPS))) { lastPose = POSE_UNKNOWN; Con.println("stopped mid-step (holding). Type 'stand' to settle."); return false; }
  }
  lastPose = POSE_STAND;
  Con.printf("walked %d step cycle(s) %s (%s gait), back in stand\n", cycles, dirn > 0 ? "forward" : "backward", GAIT_NAME[g]);
  return true;
}

// Pad: walk while the stick is held (canbot_pad.py walk_live). Ramps in, stick push sets speed, ramps out on release
// (or if the controller drops out), then settles in stand.
bool walkLive(int dirn) {
  torqueAll(true);
  int g = gaitSel;
  float rampRate = 1.0f / G_RAMP[g], w = 0, phase = 0;
  Con.printf("walking %s (%s gait)\n", dirn > 0 ? "forward" : "backward", GAIT_NAME[g]);
  uint32_t tNext = millis();
  while (true) {
    if (estopFlag) return false;
    PadState s = padGet();
    bool want = s.conn && fabsf(s.y) > DEAD && ((s.y > 0) == (dirn > 0));
    w = want ? min(1.0f, w + rampRate / FPS) : max(0.0f, w - rampRate / FPS);
    float mag = want ? min(1.0f, (fabsf(s.y) - DEAD) / (1 - DEAD)) : 0.0f;
    float period = G_SLOW[g] + (G_FAST[g] - G_SLOW[g]) * mag;
    phase = fmodf(phase + 1.0f / (period * FPS), 1.0f);
    if (w <= 0 && !want) break;
    if (!gaitFrame(g, phase, w, dirn)) { lastPose = POSE_UNKNOWN; return false; }
    tNext += 1000 / FPS;
    int32_t dt = (int32_t)(tNext - millis());
    if (dt > 0) { if (!waitUntil(tNext)) { lastPose = POSE_UNKNOWN; return false; } }
    else tNext = millis();
  }
  bool ok = moveSmooth(POSE_STAND);
  if (ok) Con.println("standing");
  return ok;
}

// ------------------------------------------------------------------ console
String line;
bool readLine(String& out) {
  while (conAvailable()) {
    char c = conRead();
    if (c == '\r') continue;
    if (c == '\n') { out = line; line = ""; out.trim(); return true; }
    if (line.length() < 80) line += c;
  }
  return false;
}
void waitEnter() { String s; while (!readLine(s)) delay(5); }

void help() {
  Con.println(
    "Xbox: A stand | B sit | left stick/D-pad up/down walk | X full tip-over | D-pad right sit/stand speed | Y tip (old move) | Menu hold/limp | View gait | LB+RB e-stop\n"
    "Console:\n"
    "  scan                list servos (IDs 0-20): position, volts, temperature\n"
    "  pos                 joint angles of the 9 servos\n"
    "  free all|<id>       torque off (limp)\n"
    "  stand / sit         all legs to stand or into the can (all servos together)\n"
    "  tip                 old tip move (Y; rocks back upright on rev 5.0)\n"
    "  tipfull             full tip-over onto its side (X; sim-tuned), from stand\n"
    "  getup               get up from lying on its side, no accelerometer (A does this after a tip)\n"
    "  loads               servo loads now (% of full: yaw lift knee per leg)\n"
    "  walk f|b <n>        walk n step cycles forward / backward and settle in stand\n"
    "  gait [ripple|level] walking gait (level: lid stays ~level, low 3.7 mm steps, smooth floors only)\n"
    "  period <s>          seconds per step cycle for 'walk' (ripple 2.5, level 0.625)\n"
    "  speed <deg/s>       sit/stand joint speed 5-90\n"
    "  hold on|off         servos hold / go limp after sit and stand\n"
    "  legs [5.0|4.7]      which legs are fitted (shin length and stand pose); saved\n"
    "  zero                re-capture the zeros: all limp, fold into the can, Enter (IDs and directions kept)\n"
    "  show                calibration table   |  defaults   back to the built-in calibration\n"
    "  pad                 controller status and live stick value  |  pad forget   forget the paired controller\n"
    "  wifi                WiFi / wireless upload status  |  wifi set   enter WiFi name + password  |  wifi off");
}

void scanBus() {
  int found = 0;
  for (int id = 0; id <= 20; id++) {
    if (!ping(id)) continue;
    found++;
    int v = readByte(id, A_VOLT);
    Con.printf("  ID %2d  pos %4d  %.1f V  %d C\n", id, readPos(id), v / 10.0f, readByte(id, A_TEMP));
    if (v > 62) Con.println("    WARNING: above 6.2 V. The SC09 is a 4-6 V servo.");
  }
  Con.printf("%d servo(s) found\n", found);
  if (!found) {
    busSend(1, I_PING, nullptr, 0);
    delay(5);
    int n = 0; while (BUS.available()) { BUS.read(); n++; }
    Con.printf("  diag: sent a ping to ID 1, got %d byte(s) back.\n", n);
    Con.println(n ? "  Only our own echo came back: the adapter hears the S3 but no servo answers (servo power? plug?)."
                     : "  Nothing came back: check the adapter jumper is on UART (not USB), TX/RX the right way round\n"
                       "  (try swapping GPIO 5 and 6), shared GND, and 5-6 V on the adapter's power jack.");
  }
}

void showCal() {
  Con.printf("legs: rev %s (shin %.1f mm, stand lift %.0f / knee %.0f)\n", legsRev == 47 ? "4.7" : "5.0", geo.L2, geo.standL, geo.standK);
  for (int L = 0; L < 3; L++) {
    Con.printf("  leg %c:", LEG[L]);
    for (int j = 0; j < 3; j++) Con.printf("  %s ID %d zero %d dir %+d", JN[j], cal.id[L][j], cal.zero[L][j], cal.sgn[L][j]);
    Con.println();
    for (int j = 1; j < 3; j++) {
      float hi = cnt(L, j, 120);
      if (hi < 0 || hi > 1023) Con.printf("    WARNING %s: 120 deg would be count %.0f, past the servo's end. Refit that horn a tooth over.\n", JN[j], hi);
    }
  }
}

void zeroAll() {
  torqueAll(false);
  lastPose = POSE_UNKNOWN;
  Con.println("All limp. Fold the robot into the can shape (sit): each coxa lined up with the hub rim, thighs hanging\n"
                 "straight down, knees straight (CAL rings on if you have them). Hold it there, then press Enter.");
  waitEnter();
  int16_t z[3][3];
  for (int L = 0; L < 3; L++) for (int j = 0; j < 3; j++) {
    int p = readPosAvg(cal.id[L][j]);
    if (p < 0) { Con.printf("leg %c %s (ID %d) didn't answer, nothing saved\n", LEG[L], JN[j], cal.id[L][j]); return; }
    z[L][j] = p;
  }
  memcpy(cal.zero, z, sizeof z);
  saveCal();
  for (int L = 0; L < 3; L++) Con.printf("  leg %c: yaw %d, lift %d, knee %d\n", LEG[L], z[L][0], z[L][1], z[L][2]);
  Con.println("saved (directions kept from before)");
  showCal();
}

void posAll() {
  for (int L = 0; L < 3; L++) {
    Con.printf("  leg %c:", LEG[L]);
    for (int j = 0; j < 3; j++) {
      int p = readPos(cal.id[L][j]);
      if (p < 0) Con.printf("  %s ID %d ?", JN[j], cal.id[L][j]);
      else Con.printf("  %s %4d (%+.1f deg)", JN[j], p, degOf(L, j, p));
    }
    Con.println();
  }
}

void command(const String& ln) {
  int sp = ln.indexOf(' ');
  String cmd = sp < 0 ? ln : ln.substring(0, sp), arg = sp < 0 ? String("") : ln.substring(sp + 1);
  arg.trim();
  consoleMove = true;
  if (cmd == "help" || cmd == "?") help();
  else if (cmd == "scan") scanBus();
  else if (cmd == "pos") posAll();
  else if (cmd == "free") {
    if (arg == "all") { torqueAll(false); lastPose = POSE_UNKNOWN; Con.println("all limp"); }
    else if (arg.toInt() > 0) Con.printf("ID %d %s\n", (int)arg.toInt(), torque(arg.toInt(), false) ? "limp" : "not answering");
    else Con.println("free all | free <id>");
  }
  else if (cmd == "tip") tipOver();
  else if (cmd == "tipfull") tipFull();
  else if (cmd == "getup") getUp();
  else if (cmd == "loads") { float ld[3][3]; readLoads(ld); }
  else if (cmd == "stand" || cmd == "sit") { if (moveSmooth(cmd == "stand" ? POSE_STAND : POSE_SIT)) Con.printf("%s: done\n", cmd.c_str()); }
  else if (cmd == "walk") {
    int sp2 = arg.indexOf(' ');
    int n = sp2 < 0 ? 0 : arg.substring(sp2 + 1).toInt();
    if (sp2 < 0 || (arg[0] != 'f' && arg[0] != 'b') || n <= 0) Con.println("walk f <n> | walk b <n>");
    else walkCycles(arg[0] == 'f' ? 1 : -1, n);
  }
  else if (cmd == "gait") {
    if (arg == "ripple") gaitSel = 0; else if (arg == "level") gaitSel = 1; else if (arg.length()) Con.println("gait ripple | gait level");
    Con.printf("gait: %s (%.3g s per step cycle)%s\n", GAIT_NAME[gaitSel], gPeriod[gaitSel], gaitSel ? "  - lid stays ~level, low 3.7 mm steps: smooth floors only" : "");
  }
  else if (cmd == "period") {
    float p = arg.toFloat();
    if (p > 0) gPeriod[gaitSel] = constrain(p, gaitSel ? 0.5f : 1.0f, 8.0f);
    Con.printf("%s gait: one step cycle takes %.3g s (default %.3g s)\n", GAIT_NAME[gaitSel], gPeriod[gaitSel], G_DEF[gaitSel]);
  }
  else if (cmd == "speed") { float v = arg.toFloat(); if (v > 0) dps = constrain(v, 5.0f, 90.0f); Con.printf("speed %.0f deg/s\n", dps); }
  else if (cmd == "hold") { hold = arg != "off"; Con.println(hold ? "servos hold after moving" : "servos go limp after sit/stand"); }
  else if (cmd == "legs") {
    if (arg == "4.7" || arg == "47") setLegs(47); else if (arg == "5.0" || arg == "5" || arg == "50") setLegs(50);
    else if (arg.length()) Con.println("legs 5.0 | legs 4.7");
    prefs.putInt("legs", legsRev);
    lastPose = POSE_UNKNOWN;
    Con.printf("legs: rev %s (shin %.1f mm, stand %.0f/%.0f)\n", legsRev == 47 ? "4.7" : "5.0", geo.L2, geo.standL, geo.standK);
  }
  else if (cmd == "zero") zeroAll();
  else if (cmd == "show") showCal();
  else if (cmd == "defaults") { cal = CAL_DEFAULT; saveCal(); Con.println("built-in calibration restored"); showCal(); }
  else if (cmd == "pad") {
    if (arg == "forget") { padForget = true; Con.println("paired controller forgotten: hold the controller's pair button to pair again"); }
    else {
      PadState s = padGet();
      if (!s.conn) Con.println("controller: not connected (searching). Hold the pair button on top of the controller until the Xbox logo flashes fast.");
      else Con.printf("controller %s, battery %d %%, stick y %+.2f (up should be +), A%d B%d X%d Y%d View%d LB+RB%d\n",
                         padAddr.c_str(), padBattery, s.y, s.A, s.B, s.X, s.Y, s.back, s.estop);
    }
  }
  else if (cmd == "wifi") {
    if (arg == "set") {
      String ss, pw;
      Con.println("WiFi name (2.4 GHz network), then Enter:");
      while (!readLine(ss)) delay(5);
      Con.println("WiFi password, then Enter:");
      while (!readLine(pw)) delay(5);
      ota::setCreds(ss, pw);
    }
    else if (arg == "off") ota::setCreds("", "");
    else ota::status();
  }
  else if (ln.length()) Con.println("unknown command (help)");
  consoleMove = false;
}

// ------------------------------------------------------------------ setup / loop
PadState prev = {};
bool stickLatch = false;            // stick pushed while sitting: ignore it until released

void setup() {
  Serial.begin(115200);
  BUS.begin(BUS_BAUD, SERIAL_8N1, BUS_RX, BUS_TX);
  if (BUS_DIR >= 0) { pinMode(BUS_DIR, OUTPUT); digitalWrite(BUS_DIR, LOW); }
  loadSettings();
  xTaskCreatePinnedToCore(padTask, "pad", 8192, nullptr, 1, nullptr, 0);
  delay(1500);
  Con.printf("\nCanBot S3 controller (built %s %s): legs rev %s, gait %s. Type 'help'.\n", __DATE__, __TIME__,
                legsRev == 47 ? "4.7" : "5.0", GAIT_NAME[gaitSel]);
  Con.println("Looking for the Xbox controller (hold its pair button the first time).");
  ota::begin();
}

void loop() {
  ledUpdate();
  ota::handle();
  if (estopFlag) doEstop();
  String ln;
  if (readLine(ln)) command(ln);

  PadState s = padGet();
  auto edge = [&](bool now, bool before) { return now && !before; };
  if (s.conn && !prev.conn) Con.printf("controller connected (%s)\n", padAddr.c_str());
  if (!s.conn && prev.conn) Con.println("controller disconnected");
  if (s.conn) {
    if (s.estop) { /* handled through estopFlag */ }
    else if (edge(s.A, prev.A)) { if (lying) getUp(); else { Con.println("stand"); moveSmooth(POSE_STAND); } }
    else if (edge(s.B, prev.B)) { Con.println("sit"); moveSmooth(POSE_SIT); }
    else if (edge(s.X, prev.X)) { Con.println("full tip-over"); tipFull(); }
    else if (edge(s.right, prev.right)) { dps = dps == 90 ? 30 : (dps == 30 ? 60 : 90); Con.printf("sit/stand speed %.0f deg/s\n", dps); }
    else if (edge(s.Y, prev.Y)) { Con.println("tip"); tipOver(); }
    else if (edge(s.start, prev.start)) { hold = !hold; Con.println(hold ? "servos hold after moves" : "servos go limp after moves"); }
    else if (edge(s.back, prev.back)) {
      gaitSel = 1 - gaitSel;
      Con.printf("gait: %s%s\n", GAIT_NAME[gaitSel], gaitSel ? "  (lid stays ~level, low steps: smooth floors only)" : "");
    }
    else if (fabsf(s.y) > DEAD) {
      if (stickLatch) {}
      else if (lastPose != POSE_STAND) { Con.println("stand first (A)"); stickLatch = true; }
      else walkLive(s.y > 0 ? 1 : -1);   // returns in stand; a reversed stick walks the other way next
    }
    if (fabsf(s.y) <= DEAD) stickLatch = false;
  }
  prev = padGet();
  delay(10);
}
