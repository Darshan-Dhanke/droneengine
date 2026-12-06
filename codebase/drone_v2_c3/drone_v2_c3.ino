// drone_v2_c3 — flight firmware for drone v2 (ESP32-C3 SuperMini + 4x AO3400A + MPU-6050).
//
// Board: "ESP32C3 Dev Module", USB CDC On Boot: Enabled (Arduino core esp32 3.x).
// Same Wi-Fi AP and UDP protocol as v1, so the dronecontroller app works unchanged:
//   app -> drone  "x=LX,y=LY,z=RY,w=RX"   (each -1..1, stick up = negative)
//     left stick  up            = throttle (0..100 %, releases to 0 = motors off)
//     left stick  left/right    = yaw rate
//     right stick up/down       = pitch (forward/back), right stick left/right = roll
//     ARM:    hold left stick fully DOWN-RIGHT for 1 s   (or send "arm")
//     DISARM: hold left stick fully DOWN-LEFT  for 1 s   (or send "disarm")
//   bench tests (disarmed only):
//     "m=N,p=P"  run motor N (1-4, 0 = all) at P % (0 stops)      -> build steps B4/B5
//     "m=N,d=D"  v1 form: D=1 runs motor N at 30 %, D=0 stops
//   tuning (any time): "rkp=..", "rki=..", "rkd=..", "akp=..", "ykp=..", "yki=.."
//   drone -> app  "t=STATE,VBAT,ROLL,PITCH,YAWRATE,M1,M2,M3,M4" at 10 Hz (app ignores it for now)
//
// Safety: no arming while docked (5 V on the charger input), below 3.6 V, or without the IMU;
// link loss (500 ms) -> motors off; battery under 3.5 V under load for 1 s -> auto-land.

#include <WiFi.h>
#include <WiFiUdp.h>
#include "config.h"
#include "imu.h"
#include "motors.h"
#include "power.h"

enum State { DISARMED, ARMED, LANDING, TEST };
static const char* STATE_NAME[] = {"DISARMED", "ARMED", "LANDING", "TEST"};
static State state = DISARMED;

WiFiUDP udp;
static IPAddress peerIp;
static uint16_t peerPort = 0;
static unsigned long lastPacketMs = 0;
static bool linkUp = false;

// Pilot inputs
static float stickLX = 0, stickLY = 0, stickRX = 0, stickRY = 0;
static unsigned long gestureStartMs = 0;
static int gestureKind = 0;  // +1 arm, -1 disarm

// Bench test
static float testPct[4] = {0, 0, 0, 0};

// IMU / control
static bool imuOk = false;
static Attitude att = {0, 0, 0, 0, 0};
static float rkp = RATE_KP, rki = RATE_KI, rkd = RATE_KD, akp = ANGLE_KP, ykp = YAW_KP, yki = YAW_KI;

struct Pid { float i = 0, prevErr = 0; };
static Pid pidRoll, pidPitch, pidYaw;

static unsigned long lowBattSinceMs = 0;
static unsigned long landStartMs = 0;
static float landStartThrottle = 0;

static void resetPids() { pidRoll = Pid(); pidPitch = Pid(); pidYaw = Pid(); }

static float pidStep(Pid& p, float err, float kp, float ki, float kd, float dt) {
  p.i = constrain(p.i + err * ki * dt, -I_LIMIT_PCT, I_LIMIT_PCT);
  float d = (err - p.prevErr) / dt;
  p.prevErr = err;
  return constrain(kp * err + p.i + kd * d, -PID_OUT_LIMIT_PCT, PID_OUT_LIMIT_PCT);
}

static void setState(State s, const char* why) {
  if (s == state) return;
  Serial.printf("[state] %s -> %s (%s)\n", STATE_NAME[state], STATE_NAME[s], why);
  state = s;
  if (s != ARMED && s != LANDING) { motorsAllOff(); resetPids(); }
  if (s != TEST) for (int i = 0; i < 4; i++) testPct[i] = 0;
}

static bool canArm(const char** why) {
  if (!linkUp)                          { *why = "no link"; return false; }
  if (powerDocked())                    { *why = "docked / 5 V present"; return false; }
  if (!imuOk)                           { *why = "IMU not found"; return false; }
  if (powerVbat() < VBAT_MIN_TO_ARM)    { *why = "battery low"; return false; }
  if (-stickLY * 100.0f > THROTTLE_ACTIVE_PCT) { *why = "throttle not at zero"; return false; }
  return true;
}

static void tryArm() {
  const char* why = "";
  if (state == ARMED || state == LANDING) return;
  if (canArm(&why)) { resetPids(); setState(ARMED, "arm request"); }
  else Serial.printf("[arm] refused: %s\n", why);
}

// ---------------- UDP commands ----------------
static void handlePacket(char* msg) {
  float a, b, c, d;
  int n, ip;

  if (sscanf(msg, "x=%f,y=%f,z=%f,w=%f", &a, &b, &c, &d) == 4) {
    stickLX = constrain(a, -1.0f, 1.0f); stickLY = constrain(b, -1.0f, 1.0f);
    stickRY = constrain(c, -1.0f, 1.0f); stickRX = constrain(d, -1.0f, 1.0f);
    return;
  }
  bool isPct = sscanf(msg, "m=%d,p=%d", &n, &ip) == 2;
  bool isDir = !isPct && sscanf(msg, "m=%d,d=%d", &n, &ip) == 2;
  if (isPct || isDir) {
    if (isDir) ip = (ip != 0) ? 30 : 0;   // v1 form: "on" = 30 %
    if (state == ARMED || state == LANDING) { Serial.println("[test] ignored while armed"); return; }
    if (powerDocked()) { Serial.println("[test] refused: docked"); return; }
    float pct = constrain((float)ip, 0.0f, MAX_DUTY_PCT);
    bool any = false;
    for (int i = 0; i < 4; i++) {
      testPct[i] = (n == 0 || n == i + 1) ? pct : 0;
      any |= testPct[i] > 0;
    }
    if (any) setState(TEST, "bench test command");
    else setState(DISARMED, "bench test stop");
    return;
  }
  if (strcmp(msg, "arm") == 0)    { tryArm(); return; }
  if (strcmp(msg, "disarm") == 0) { setState(DISARMED, "disarm command"); return; }
  if (sscanf(msg, "rkp=%f", &a) == 1) { rkp = a; Serial.printf("rkp=%.4f\n", a); return; }
  if (sscanf(msg, "rki=%f", &a) == 1) { rki = a; Serial.printf("rki=%.4f\n", a); return; }
  if (sscanf(msg, "rkd=%f", &a) == 1) { rkd = a; Serial.printf("rkd=%.4f\n", a); return; }
  if (sscanf(msg, "akp=%f", &a) == 1) { akp = a; Serial.printf("akp=%.4f\n", a); return; }
  if (sscanf(msg, "ykp=%f", &a) == 1) { ykp = a; Serial.printf("ykp=%.4f\n", a); return; }
  if (sscanf(msg, "yki=%f", &a) == 1) { yki = a; Serial.printf("yki=%.4f\n", a); return; }
  Serial.printf("[udp] unknown: %s\n", msg);
}

static void pollUdp() {
  int size = udp.parsePacket();
  while (size > 0) {
    char buf[96];
    int len = udp.read(buf, sizeof(buf) - 1);
    if (len > 0) {
      buf[len] = '\0';
      peerIp = udp.remoteIP();
      peerPort = udp.remotePort();
      lastPacketMs = millis();
      if (!linkUp) Serial.println("[link] up");
      linkUp = true;
      handlePacket(buf);
    }
    size = udp.parsePacket();
  }
}

// ---------------- Arm / disarm stick gesture ----------------
static bool gestureFired = false;
static void checkGesture() {
  int kind = 0;
  if (stickLY > 0.9f && stickLX > 0.9f) kind = +1;
  else if (stickLY > 0.9f && stickLX < -0.9f) kind = -1;
  if (kind != gestureKind) { gestureKind = kind; gestureStartMs = millis(); gestureFired = false; return; }
  if (kind == 0 || gestureFired || millis() - gestureStartMs < ARM_GESTURE_MS) return;
  gestureFired = true;  // once per hold
  if (kind == +1) tryArm();
  else setState(DISARMED, "disarm gesture");
}

// ---------------- Safety checks ----------------
static void safety(float throttlePct) {
  if (linkUp && millis() - lastPacketMs > LINK_TIMEOUT_MS) {
    linkUp = false;
    stickLX = stickLY = stickRX = stickRY = 0;
    Serial.println("[link] lost");
    setState(DISARMED, "link lost");
  }
  if (powerDocked() && state != DISARMED) setState(DISARMED, "docked");

  if (state == ARMED && throttlePct > THROTTLE_ACTIVE_PCT && powerVbat() < VBAT_LAND_LOADED) {
    if (lowBattSinceMs == 0) lowBattSinceMs = millis();
    if (millis() - lowBattSinceMs > VBAT_LAND_HOLD_MS) {
      landStartMs = millis();
      landStartThrottle = throttlePct;
      setState(LANDING, "battery low under load");
    }
  } else {
    lowBattSinceMs = 0;
  }
}

// ---------------- Flight control ----------------
static void fly(float dt) {
  float throttle = constrain(-stickLY, 0.0f, 1.0f) * MAX_DUTY_PCT;
  if (state == LANDING) {
    float f = 1.0f - (float)(millis() - landStartMs) / LAND_RAMP_MS;
    if (f <= 0) { setState(DISARMED, "landed (auto)"); return; }
    throttle = min(throttle, landStartThrottle * f);
  }
  if (throttle < THROTTLE_ACTIVE_PCT) {  // on the ground: motors off, no integral wind-up
    resetPids();
    for (int i = 0; i < 4; i++) motorsSet(i, 0);
    return;
  }

  float rollSp  = stickRX * MAX_ANGLE_DEG;
  float pitchSp = stickRY * MAX_ANGLE_DEG;   // stick up (negative) = nose down = forward
  float yawSp   = stickLX * MAX_YAW_RATE_DPS;

  float uR = pidStep(pidRoll,  akp * (rollSp  - att.roll)  - att.rollRate,  rkp, rki, rkd, dt);
  float uP = pidStep(pidPitch, akp * (pitchSp - att.pitch) - att.pitchRate, rkp, rki, rkd, dt);
  float uY = pidStep(pidYaw,   yawSp - att.yawRate, ykp, yki, 0, dt) * YAW_MIX_SIGN;

  // X mixer. uR>0 rolls right side down, uP>0 lifts the nose, uY>0 turns the nose right.
  float m[4];
  m[0] = throttle - uR - uP - uY;   // M1 back-right  CW
  m[1] = throttle + uR - uP + uY;   // M2 back-left   CCW
  m[2] = throttle + uR + uP - uY;   // M3 front-left  CW
  m[3] = throttle - uR + uP + uY;   // M4 front-right CCW

  // If a motor would exceed the cap, lower all four together to keep the attitude correction.
  float over = 0;
  for (int i = 0; i < 4; i++) over = max(over, m[i] - MAX_DUTY_PCT);
  for (int i = 0; i < 4; i++) motorsSet(i, m[i] - over);
}

// ---------------- Telemetry / logging ----------------
static void telemetry() {
  static unsigned long lastMs = 0;
  if (millis() - lastMs < 1000 / TELEMETRY_HZ) return;
  lastMs = millis();
  char out[128];
  snprintf(out, sizeof(out), "t=%s,%.2f,%.1f,%.1f,%.0f,%.0f,%.0f,%.0f,%.0f",
           STATE_NAME[state], powerVbat(), att.roll, att.pitch, att.yawRate,
           motorsDuty(0), motorsDuty(1), motorsDuty(2), motorsDuty(3));
  if (linkUp && peerPort) { udp.beginPacket(peerIp, peerPort); udp.print(out); udp.endPacket(); }
  static int n = 0;
  if (++n % 5 == 0) Serial.printf("%s docked=%d imu=%d\n", out, powerDocked(), imuOk);
}

// ---------------- Setup / loop ----------------
void setup() {
  motorsBegin();          // first: drive every motor gate low right away
  Serial.begin(115200);
  delay(300);
  Serial.println("\ndrone_v2_c3 starting");

  powerBegin();
  Serial.printf("battery %.2f V, docked=%d\n", powerVbat(), powerDocked());

  imuOk = imuBegin();
  if (imuOk) {
    Serial.println("MPU-6050 found, calibrating gyro: keep the drone still");
    imuOk = imuCalibrate(500);
  }
  Serial.printf("IMU %s\n", imuOk ? "ready" : "NOT FOUND (arming disabled)");

  WiFi.softAP(WIFI_SSID, WIFI_PASS);
  WiFi.setSleep(false);
  udp.begin(UDP_PORT);
  Serial.printf("AP %s at %s, UDP %d\n", WIFI_SSID, WiFi.softAPIP().toString().c_str(), UDP_PORT);
}

void loop() {
  static unsigned long lastUs = micros();
  const unsigned long periodUs = 1000000UL / LOOP_HZ;
  unsigned long now = micros();
  if (now - lastUs < periodUs) { pollUdp(); return; }
  float dt = (now - lastUs) / 1e6f;
  lastUs = now;

  pollUdp();
  powerUpdate();
  if (imuOk && !imuUpdate(dt, att)) Serial.println("[imu] read failed");
  checkGesture();
  safety(constrain(-stickLY, 0.0f, 1.0f) * MAX_DUTY_PCT);

  switch (state) {
    case ARMED:
    case LANDING: fly(dt); break;
    case TEST:    for (int i = 0; i < 4; i++) motorsSet(i, testPct[i]); break;
    default:      for (int i = 0; i < 4; i++) motorsSet(i, 0); break;
  }
  motorsUpdate(dt);
  telemetry();
}
