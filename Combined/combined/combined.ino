// ================== IMU motion module (from version3.ino) ==================
// M5StickC Plus2 — IMU YPR over WebSocket (calm roll; no-mag Mahony w/ X,Y only)
// - Stronger gravity lock on pitch/roll (X,Y), no Z erstatic const uint16_tror (ez=0) to avoid yaw→roll leakage
// - Better gyro bias handling (initial avg + safe still-time leaky update)
// - Light LPF on raw gyro/accel and display EMA
// - BtnA = HOLD toggle, BtnB = ZERO pose
// - CSV out: "pitch,roll,yaw"

#include <M5Unified.h>
#include "M5StickCPlus2.h"
#include "M5_FPC1020A.h"
#include <math.h>
#include <WiFi.h>
#include <WebSocketsServer.h>
#include <Preferences.h>

// ===== Wi-Fi / WebSocket (IMU) =====
// ---------- WiFi ----------
//const char* WIFI_SSID = "Galaxy A54 5G ED29";
//const char* WIFI_PASS = "shakrin2024";

const char* WIFI_SSID = "IRLAB";
const char* WIFI_PASS = "VirtualRrules8";

static const uint16_t WS_PORT_IMU = 82;
WebSocketsServer wsIMU(WS_PORT_IMU);
IPAddress ipAddr;

static inline void mirrorImuToFingerprintWS(const char* line, int n);
static inline void mirrorGyroToFingerprintWS(const char* line, int n);

// ===== Axis sign/mapping (flip here if directions feel wrong) =====
static const int AX_SIGN = +1, AY_SIGN = +1, AZ_SIGN = +1;
static const int GX_SIGN = +1, GY_SIGN = +1, GZ_SIGN = +1;

// ===== UI & smoothing =====
static const uint32_t DISP_EVERY = 200;  // ms (5 Hz)
static const float DISP_EMA = 0.08f;     // display EMA
static const float RAW_LPF = 0.12f;      // light LPF on raw imu (0..1)

// ===== Mahony (NO magnetometer) — lock gravity on X/Y only =====
static const float KpXY = 5.0f;      // stronger proportional gain for roll/pitch
static const float KiXY = 0.02f;     // integral for X/Y (bias rejection)
static const float I_CLAMP = 0.15f;  // rad/s clamp for I-term (per-axis)

// ===== Still detection for bias updates =====
static const float GYRO_STILL_DPS = 0.35f;  // tighter still threshold
static const float ACC_MAG_TOL = 0.15f;     // | |a| - 1g | < tol
static const int STILL_FRAMES_REQ = 18;     // consecutive frames to accept still
static const float BIAS_ALPHA = 0.03f;      // leaky step when still

// ===== Boot settle-then-zero =====
static const uint32_t SETTLE_MS_MIN = 700;

// Bias (deg/s)
struct Bias {
  float gx = 0, gy = 0, gz = 0;
} bias;

// Quaternion
struct Quat {
  float w = 1, x = 0, y = 0, z = 0;
} q, q_zero;

// Integral term (rad/s) — only X,Y used (no Z without mag)
float exInt = 0, eyInt = 0;

// Displayed (smoothed) angles
float p_disp = 0, r_disp = 0, y_disp = 0;

// LPF states
struct LPF3 {
  float x = 0, y = 0, z = 0;
} accLPF, gyrLPF;

uint32_t last_us = 0, boot_ms = 0;
bool hold = false, bootZeroDone = false;
int stillFrames = 0;

// -------- math helpers --------
static inline float rad2deg(float r) {
  return r * 57.29577951308232f;
}
static inline float deg2rad(float d) {
  return d * 0.017453292519943295f;
}
static inline float clampf(float v, float lo, float hi) {
  return (v < lo) ? lo : ((v > hi) ? hi : v);
}

static inline void qNormalize(Quat& q) {
  float n = sqrtf(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
  if (n > 0) {
    q.w /= n;
    q.x /= n;
    q.y /= n;
    q.z /= n;
  }
}
static inline Quat qMul(const Quat& a, const Quat& b) {
  return Quat{
    a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
    a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
    a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
    a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w
  };
}
static inline Quat qConj(const Quat& a) {
  return Quat{ a.w, -a.x, -a.y, -a.z };
}

static inline void eulerZYXFromQ(const Quat& q, float& yaw, float& pitch, float& roll) {
  float sinr_cosp = 2.0f * (q.w * q.x + q.y * q.z);
  float cosr_cosp = 1.0f - 2.0f * (q.x * q.x + q.y * q.y);
  float r = atan2f(sinr_cosp, cosr_cosp);

  float sinp = 2.0f * (q.w * q.y - q.z * q.x);
  float p = (fabsf(sinp) >= 1.0f) ? copysignf(M_PI / 2.0f, sinp) : asinf(sinp);

  float siny_cosp = 2.0f * (q.w * q.z + q.x * q.y);
  float cosy_cosp = 1.0f - 2.0f * (q.y * q.y + q.z * q.z);
  float y = atan2f(siny_cosp, cosy_cosp);

  yaw = rad2deg(y);
  pitch = rad2deg(p);
  roll = rad2deg(r);
}

void mahonyUpdateXY(float gx_dps, float gy_dps, float gz_dps,
                    float ax, float ay, float az, float dt)
{
  // Normalize accelerometer
  float norm = sqrtf(ax * ax + ay * ay + az * az);
  bool accel_ok = (norm > 1e-6f);

  float axn = 0, ayn = 0, azn = 0;

  if (accel_ok) {
    float amag = norm; // assuming accel is already in "g"
    // Reject accel correction if not near 1g (motion / vibration)
    if (fabsf(amag - 1.0f) > 0.20f) {
      accel_ok = false;
    } else {
      axn = ax / norm;
      ayn = ay / norm;
      azn = az / norm;
    }
  }

  // Estimated gravity direction from quaternion
  float vx = 2.0f * (q.x * q.z - q.w * q.y);
  float vy = 2.0f * (q.w * q.x + q.y * q.z);
  float vz = q.w * q.w - q.x * q.x - q.y * q.y + q.z * q.z;

  float ex = 0.0f, ey = 0.0f;

  if (accel_ok) {
    // error is cross(acc_meas, acc_est) but we only use X/Y correction
    ex = (ayn * vz - azn * vy);
    ey = (azn * vx - axn * vz);

    // integral term (clamped)
    exInt = clampf(exInt + KiXY * ex * dt, -I_CLAMP, I_CLAMP);
    eyInt = clampf(eyInt + KiXY * ey * dt, -I_CLAMP, I_CLAMP);
  } else {
    // IMPORTANT: when accel is invalid, slowly bleed off integrator
    exInt *= 0.98f;
    eyInt *= 0.98f;
  }

  // Gyro (deg/s -> rad/s) with PI correction on X/Y only
  float wx = deg2rad(gx_dps) + KpXY * ex + exInt;
  float wy = deg2rad(gy_dps) + KpXY * ey + eyInt;
  float wz = deg2rad(gz_dps); // no yaw correction without mag

  // Integrate quaternion
  Quat qDot = {
    -0.5f * (q.x * wx + q.y * wy + q.z * wz),
     0.5f * (q.w * wx + q.y * wz - q.z * wy),
     0.5f * (q.w * wy - q.x * wz + q.z * wx),
     0.5f * (q.w * wz + q.x * wy - q.y * wx)
  };

  q.w += qDot.w * dt;
  q.x += qDot.x * dt;
  q.y += qDot.y * dt;
  q.z += qDot.z * dt;
  qNormalize(q);
}

void zeroPoseNow() {
  q_zero = q;
  p_disp = r_disp = y_disp = 0;
  exInt = eyInt = 0;
}

// gyro bias calibration (deg/s)
void calibrateGyroBias(int N) {
  bias = Bias{};
  exInt = eyInt = 0;
  int n = 0;
  LPF3 tmp{};
  while (n < N) {
    wsIMU.loop();
    delay(1);
    if (M5.Imu.update()) {
      auto d = M5.Imu.getImuData();
      tmp.x = (1.0f - RAW_LPF) * tmp.x + RAW_LPF * (GX_SIGN * d.gyro.x);
      tmp.y = (1.0f - RAW_LPF) * tmp.y + RAW_LPF * (GY_SIGN * d.gyro.y);
      tmp.z = (1.0f - RAW_LPF) * tmp.z + RAW_LPF * (GZ_SIGN * d.gyro.z);
      bias.gx += tmp.x;
      bias.gy += tmp.y;
      bias.gz += tmp.z;
      ++n;
    }
    delay(2);
  }
  bias.gx /= N;
  bias.gy /= N;
  bias.gz /= N;
}

bool updateBiasIfStill(float ax, float ay, float az, float gx_raw, float gy_raw, float gz_raw) {
  float gmag = sqrtf(gx_raw * gx_raw + gy_raw * gy_raw + gz_raw * gz_raw);
  float amag = sqrtf(ax * ax + ay * ay + az * az);
  bool still = (gmag < GYRO_STILL_DPS) && (fabsf(amag - 1.0f) < ACC_MAG_TOL);
  if (still) {
    bias.gx = (1.0f - BIAS_ALPHA) * bias.gx + BIAS_ALPHA * gx_raw;
    bias.gy = (1.0f - BIAS_ALPHA) * bias.gy + BIAS_ALPHA * gy_raw;
    bias.gz = (1.0f - BIAS_ALPHA) * bias.gz + BIAS_ALPHA * gz_raw;
  }
  return still;
}

// ===== WebSocket for IMU =====
void onWsEventIMU(uint8_t num, WStype_t type, uint8_t* payload, size_t len) {
  if (type == WStype_CONNECTED) {
    IPAddress ip = wsIMU.remoteIP(num);
    Serial.printf("[IMU WS] client [%u] connected: %s\n", num, ip.toString().c_str());
    return;
  }
  if (type == WStype_DISCONNECTED) {
    Serial.printf("[IMU WS] client [%u] disconnected\n", num);
    return;
  }

  if (type == WStype_TEXT) {
    String cmd((const char*)payload, len);
    cmd.trim();
    cmd.toUpperCase();
    if (cmd == "ZERO" || cmd == "BTN_B" || cmd == "ZERO_ALL") {
      zeroPoseNow();
      wsIMU.sendTXT(num, "ACK:ZERO");
    } else if (cmd == "HOLD:ON") {
      hold = true;
      wsIMU.sendTXT(num, "ACK:HOLD:ON");
    } else if (cmd == "HOLD:OFF") {
      hold = false;
      wsIMU.sendTXT(num, "ACK:HOLD:OFF");
    } else if (cmd == "PING") {
      wsIMU.sendTXT(num, "PONG");
    } else {
      wsIMU.sendTXT(num, "ERR:UNKNOWN_CMD");
    }
  }
}


// ---------- Display mode toggle between FP and IMU ----------
enum DisplayMode { DISP_FINGERPRINT,
                   DISP_IMU };
volatile DisplayMode displayMode = DISP_FINGERPRINT;

void toggleDisplayMode() {
  if (displayMode == DISP_FINGERPRINT)
    displayMode = DISP_IMU;
  else
    displayMode = DISP_FINGERPRINT;
}

// IMU setup
void motionSetup() {
  // We assume WiFi is already connected by connectToWiFi()
  ipAddr = WiFi.localIP();

  // IMU WebSocket
  wsIMU.onEvent(onWsEventIMU);
  wsIMU.begin();
  Serial.printf("[IMU] WS listening on port %u\n", WS_PORT_IMU);


  // warm up IMU using the existing M5 object
  for (int i = 0; i < 20; ++i) {
    M5.Imu.update();
    delay(2);
  }

  calibrateGyroBias(500);  // ~1s calm capture

  q = Quat{ 1, 0, 0, 0 };
  last_us = micros();
  boot_ms = millis();
  bootZeroDone = false;
  stillFrames = 0;
}

// IMU loop
void motionLoop() {
  //StickCP2.update();
  wsIMU.loop();

  static uint32_t last = 0;
  if (millis() - last > 2000) {
    last = millis();
    //Serial.printf("[IMU] connectedClients=%d\n", wsIMU.connectedClients());
  }


  if (M5.BtnA.wasPressed()) hold = !hold;
  if (M5.BtnB.wasPressed()) zeroPoseNow();

  if (M5.Imu.update() && !hold) {
    auto d = M5.Imu.getImuData();

    // ---- Raw with sign, then light LPF ----
    float ax_raw = AX_SIGN * d.accel.x;
    float ay_raw = AY_SIGN * d.accel.y;
    float az_raw = AZ_SIGN * d.accel.z;
    float gx_raw = GX_SIGN * d.gyro.x;
    float gy_raw = GY_SIGN * d.gyro.y;
    float gz_raw = GZ_SIGN * d.gyro.z;

    accLPF.x = (1.0f - RAW_LPF) * accLPF.x + RAW_LPF * ax_raw;
    accLPF.y = (1.0f - RAW_LPF) * accLPF.y + RAW_LPF * ay_raw;
    accLPF.z = (1.0f - RAW_LPF) * accLPF.z + RAW_LPF * az_raw;

    gyrLPF.x = (1.0f - RAW_LPF) * gyrLPF.x + RAW_LPF * gx_raw;
    gyrLPF.y = (1.0f - RAW_LPF) * gyrLPF.y + RAW_LPF * gy_raw;
    gyrLPF.z = (1.0f - RAW_LPF) * gyrLPF.z + RAW_LPF * gz_raw;

    // update bias when truly still
    bool still_now = updateBiasIfStill(accLPF.x, accLPF.y, accLPF.z, gyrLPF.x, gyrLPF.y, gyrLPF.z);


    // bias-corrected gyro
    float gx = gyrLPF.x - bias.gx;
    float gy = gyrLPF.y - bias.gy;
    float gz = gyrLPF.z - bias.gz;

    // dt
    uint32_t now_us = micros();
    float dt = (now_us - last_us) * 1e-6f;
    if (dt <= 0 || dt > 0.2f) dt = 1.0f / 60.0f;
    last_us = now_us;

    // Mahony 
    mahonyUpdateXY(gx, gy, gz, accLPF.x, accLPF.y, accLPF.z, dt);

    // ----- boot settle-then-zero -----
    if (!bootZeroDone && (millis() - boot_ms) >= SETTLE_MS_MIN) {
      float gmag = sqrtf(gx_raw * gx_raw + gy_raw * gy_raw + gz_raw * gz_raw);
      float amag = sqrtf(accLPF.x * accLPF.x + accLPF.y * accLPF.y + accLPF.z * accLPF.z);
      bool still = (gmag < GYRO_STILL_DPS) && (fabsf(amag - 1.0f) < ACC_MAG_TOL);
      stillFrames = still ? (stillFrames + 1) : 0;
      if (stillFrames >= STILL_FRAMES_REQ) {
        zeroPoseNow();
        bootZeroDone = true;
      }
    }

    // relative orientation
    Quat q_rel = qMul(qConj(q_zero), q);

    float yaw_deg, pitch_deg, roll_deg;
    eulerZYXFromQ(q_rel, yaw_deg, pitch_deg, roll_deg);

    // display EMA
    p_disp = (1.0f - DISP_EMA) * p_disp + DISP_EMA * pitch_deg;
    r_disp = (1.0f - DISP_EMA) * r_disp + DISP_EMA * roll_deg;
    y_disp = (1.0f - DISP_EMA) * y_disp + DISP_EMA * yaw_deg;

    // out: "pitch,roll,yaw"
    static uint32_t lastSendMs = 0;
    uint32_t nowMs = millis();
    static uint32_t lastAmagPrint = 0;

    if (nowMs - lastAmagPrint >= 1000) {
    lastAmagPrint = nowMs;
    
    // amag debug
    float amag_raw = sqrtf(ax_raw*ax_raw + ay_raw*ay_raw + az_raw*az_raw);
    float amag_lpf = sqrtf(accLPF.x*accLPF.x + accLPF.y*accLPF.y + accLPF.z*accLPF.z);

    //Serial.printf("[AMAG] raw=%.3f  lpf=%.3f\n", amag_raw, amag_lpf);
}
    if (nowMs - lastSendMs >= 10) {  // 10ms = 100Hz
      lastSendMs = nowMs;

      // -------- 1) ANGLES (keep your existing) --------
    char lineAngles[64];
    int nA = snprintf(lineAngles, sizeof(lineAngles), "%.2f,%.2f,%.2f", p_disp, r_disp, y_disp);

    if (nA > 0) {
     // port 82 (optional viewer)
       if (wsIMU.connectedClients() > 0) {
       wsIMU.broadcastTXT(lineAngles, nA);
  }

  // port 83 mirrored as IMU:pitch,roll,yaw
     mirrorImuToFingerprintWS(lineAngles, nA);
}

// -------- 2) GYRO (NEW for continuous auth) --------
// Use bias-corrected gyro you already computed (gx,gy,gz)
// These are in deg/s (because M5 gyro is deg/s and your bias is deg/s)
    char lineGyro[64];
    int nG = snprintf(lineGyro, sizeof(lineGyro), "%.3f,%.3f,%.3f", gx, gy, gz);

    if (nG > 0) {
   // Mirror gyro only to WS83 (your Unity is on 83)
       mirrorGyroToFingerprintWS(lineGyro, nG);
       }

    }
}
  // UI 5 Hz
  static uint32_t lastDisp = 0;
  uint32_t now = millis();
  if (now - lastDisp >= DISP_EVERY) {
    lastDisp = now;

    if (displayMode == DISP_IMU) {
      M5.Display.clear();
      M5.Display.setCursor(0, 12);
      if (WiFi.status() == WL_CONNECTED) {
        M5.Display.printf("IMU  A=Hold  B=Zero%s\nIP:%s:%u",
                          hold ? " [HOLD]" : "", ipAddr.toString().c_str(), WS_PORT_IMU);
      } else {
        M5.Display.printf("A=Hold  B=Zero%s\nWiFi: not connected", hold ? " [HOLD]" : "");
      }
      M5.Display.setCursor(0, 50);
      M5.Display.printf("Pitch: %7.2f deg\n", p_disp);
      M5.Display.printf("Roll : %7.2f deg\n", r_disp);
      M5.Display.printf("Yaw  : %7.2f deg\n", y_disp);
    }
  }
    // small IMU loop delay
    delay(1);
}

// ================== Fingerprint module (WebSocket3.ino) ==================
// (Your original WebSocket3.ino code, with only tiny additions:
//  - forward declarations above
//  - motionSetup() called at end of setup()
//  - motionLoop() called once per loop() iteration)

// // Forward declarations for motion IMU module
// void motionSetup();
// void motionLoop();

// ======== Optional HTTP (enabled=1 keeps tiny health endpoints) ========
#define ENABLE_HTTP 1
#if ENABLE_HTTP
#include <WebServer.h>
#endif

// ---------- Colors ----------
#define BLACK 0x0000
#define BLUE 0x001F
#define RED 0xF800
#define GREEN 0x07E0
#define CYAN 0x07FF
#define MAGENTA 0xF81F
#define YELLOW 0xFFE0
#define WHITE 0xFFFF

  // ---------- WS ----------
  const uint16_t WS_PORT = 83;
  WebSocketsServer ws(WS_PORT);

  static inline void mirrorImuToFingerprintWS(const char* line, int n) {
    if (n <= 0) return;
    if (ws.connectedClients() <= 0) return;

    char buf[80];
    int m = snprintf(buf, sizeof(buf), "IMU:%.*s", n, line);
    if (m > 0) ws.broadcastTXT(buf, m);
  }

  static inline void mirrorGyroToFingerprintWS(const char* line, int n) {
  if (n <= 0) return;
  if (ws.connectedClients() <= 0) return;

  char buf[96];
  int m = snprintf(buf, sizeof(buf), "GYRO:%.*s", n, line);
  if (m > 0) ws.broadcastTXT(buf, m);
}

#if ENABLE_HTTP
  const uint16_t HTTP_PORT = 81;
  WebServer server(HTTP_PORT);
#endif

  // ---------- Sensor pins ----------
  constexpr int FPC_RX = 26;  // ESP32 RX (from sensor TX)
  constexpr int FPC_TX = 0;   // ESP32 TX (to sensor RX)

  //HardwareSerial fpSerial(1);
  M5_FPC1020A finger;

  // ---------- Sensor baud (some units ship at different speeds) ----------
  const uint32_t BAUD_CANDIDATES[] = { 19200, 57600, 115200 };
  uint32_t ACTIVE_BAUD = 0;

  // ---------- Enrollment / Verify timings ----------
  constexpr uint32_t TOUCH_TIMEOUT_MS = 30000;  // 30s per sample
  constexpr uint8_t SAMPLES_TOTAL = 6;          // number of enrollment samples

  // Continuous verify timing
  constexpr uint32_t VERIFY_TIMEOUT_MS = 20000;
  constexpr uint32_t CONT_MIN_GAP_MS = 3000;              // min gap between auto verifies
  constexpr uint32_t CONT_STATE_PUSH_INTERVAL_MS = 1000;  // push state once per second while busy

  // Verify heuristics
  constexpr uint32_t VERIFY_ARM_DELAY_MS = 800;        // wait ~0.6s before treating deviations as "touch"
  constexpr uint32_t WRONG_DECISION_WINDOW_MS = 1500;  // after touch, give ~1s to find a positive match
  constexpr int NONSUCCESS_STREAK_N = 10;               // ~5*50ms cycles with no success => call it wrong

  // ---------- Preferences ----------
  Preferences preferences;

  struct LastResult {
    bool has = false;
    String action;
    String name;
    int id = -1;
    bool ok = false;
    String reason;
    uint32_t ts = 0;
  };
  LastResult lastResult;
  uint32_t lastPushedTs = 0;
  uint32_t lastStatePushMs = 0;

  volatile bool sensorReady = false;
  volatile bool enrollInProgress = false;
  volatile bool verifyInProgress = false;
  volatile bool btnATriggered = false;

  // Continuous mode
  bool contEnabled = false;
  String contUser = "";
  uint32_t contLastKickMs = 0;

  uint32_t btnHoldStart = 0;
  bool btnClearTriggered = false;
  //bool     btnBWasDown = false;

  // ---------- Display layout ----------
  static const int HEADER1_Y = 4;
  static const int HEADER2_Y = 26;
  static const int LOG_TOP = 48;
  static const int LINE_H = 20;
  static const int STATUS_H = 18;
  int logY = LOG_TOP;

  // ---------- App state ----------
  enum Op { OP_IDLE,
            OP_ENROLL,
            OP_VERIFY };
  volatile Op currentOp = OP_IDLE;
  volatile bool currentBusy = false;
  String currentUserName = "";
  uint32_t opDeadlineMs = 0;

  // ---------- Forward declarations ----------
  void wsBroadcastState();
  String makeStateJson();
  void handleRegisterRequest(const String& nameRaw);
  void handleVerifyRequest(const String& nameRaw);
  void handleDeleteRequest(const String& nameRaw);
  void sensorInitTask(void*);
  bool add_user_process(uint8_t id);

  // ---------- UI helpers ----------
  void drawHeader1(const String& s, uint16_t color = WHITE) {
    if (displayMode != DISP_FINGERPRINT) return;
    M5.Display.setTextColor(color, BLACK);
    M5.Display.setCursor(4, HEADER1_Y);
    M5.Display.fillRect(0, 0, M5.Display.width(), HEADER2_Y, BLACK);
    M5.Display.printf("%s", s.c_str());
  }
  void drawHeader2(const String& s, uint16_t color = WHITE) {
    if (displayMode != DISP_FINGERPRINT) return;
    M5.Display.setTextColor(color, BLACK);
    M5.Display.setCursor(4, HEADER2_Y);
    M5.Display.fillRect(0, HEADER2_Y, M5.Display.width(), LOG_TOP - HEADER2_Y, BLACK);
    M5.Display.printf("%s", s.c_str());
  }
  void screenClearLog() {
    if (displayMode != DISP_FINGERPRINT) return;
    M5.Display.fillRect(0, LOG_TOP, M5.Display.width(), M5.Display.height() - LOG_TOP - STATUS_H, BLACK);
    logY = LOG_TOP;
  }
  void statusBar(const String& s, uint16_t color = WHITE) {
    if (displayMode != DISP_FINGERPRINT) return;
    M5.Display.fillRect(0, M5.Display.height() - STATUS_H, M5.Display.width(), STATUS_H, BLACK);
    M5.Display.setTextColor(color, BLACK);
    M5.Display.setCursor(4, M5.Display.height() - STATUS_H + 2);
    M5.Display.printf("%s", s.c_str());
  }
  void screenLog(const String& msg, uint16_t color = WHITE) {
    if (displayMode != DISP_FINGERPRINT) return;
    int maxY = M5.Display.height() - STATUS_H - LINE_H;
    M5.Display.setTextColor(color, BLACK);
    M5.Display.setCursor(4, logY);
    M5.Display.println(msg);
    logY += LINE_H;
    if (logY > maxY) screenClearLog();
  }
  void logBoth(const String& msg, uint16_t color = WHITE) {
    Serial.println(msg);
    screenLog(msg, color);
  }
  inline String sLabel(uint8_t idx) {
    return String("Sample") + (idx + 1);
  }
  inline void showCountdown(const String& prefix, uint32_t msLeft, uint16_t color = YELLOW) {
    uint32_t sec = (msLeft + 999) / 1000;
    statusBar(prefix + " (" + String(sec) + "s)", color);
  }

  // Gate each sample on OK/BtnA
  void waitBtnA_StartNext(uint8_t nextIdx) {
    btnATriggered = false;
    while (M5.BtnA.isPressed()) {
      M5.update();
      delay(5);
    }

    String line = "Start " + sLabel(nextIdx) + ": Press OK and lift your finger";
    statusBar(line, YELLOW);
    ws.broadcastTXT(line);

    uint32_t pressStart = 0;
    bool seen = false;
    for (;;) {
      M5.update();

      if (btnATriggered) {
        btnATriggered = false;
        statusBar("Starting " + sLabel(nextIdx), GREEN);
        delay(60);
        return;
      }

      bool hwPressed = M5.BtnA.isPressed();
      if (hwPressed) {
        if (!seen) {
          pressStart = millis();
          seen = true;
        }
        if (millis() - pressStart >= 60) {
          statusBar("Starting " + sLabel(nextIdx), GREEN);
          delay(60);
          return;
        }
      } else {
        seen = false;
      }
      delay(5);
    }
  }

  // ---------- Wi-Fi ----------
  void connectToWiFi() {
    logBoth(String("Connecting: ") + WIFI_SSID, YELLOW);
    WiFi.mode(WIFI_STA);
    WiFi.begin(WIFI_SSID, WIFI_PASS);

    int tries = 0;

    // --- wait up to ~30s, no statusBar() here ---
    while (WiFi.status() != WL_CONNECTED && tries++ < 60) {
      delay(500);
    }

    if (WiFi.status() == WL_CONNECTED) {
      String ipStr = WiFi.localIP().toString();

      logBoth(String("WiFi: ") + ipStr, GREEN);
      Serial.print("IP: ");
      Serial.println(ipStr);

      // put IP in the header so it stays fixed
      drawHeader1("M5 Fingerprint", WHITE);
      drawHeader2("IP: " + ipStr, YELLOW);

      // single final status line
      statusBar("WiFi connected", GREEN);
    } else {
      logBoth("WiFi failed", RED);
      statusBar("WiFi failed", RED);
    }
  }

  // ---------- Sensor init (auto-baud) ----------
  bool tryInitAtBaud(uint32_t baud) {
    Serial2.end();
    delay(30);

    bool ok = finger.begin(&Serial2, FPC_RX, FPC_TX, baud);
    if (ok) ACTIVE_BAUD = baud;
    return ok;
  }

  void sensorInitTask(void*) {
    bool ok = false;
    for (uint32_t b : BAUD_CANDIDATES) {
      ok = tryInitAtBaud(b);
      if (ok) break;
    }
    sensorReady = ok;
    String s = String("Sensor: ") + (ok ? "ready" : "NOT found")
               + " (RX" + String(FPC_RX) + "/TX" + String(FPC_TX)
               + "@" + (ok ? String(ACTIVE_BAUD) : String("n/a")) + ")";
    logBoth(s, ok ? GREEN : RED);
    // keep WiFi status bar, just log a line in the log area instead
    if (ok) {
      screenLog("Sensor ready", GREEN);
    } else {
      screenLog("Sensor NOT found", RED);
    }
    vTaskDelete(NULL);
  }

  // ---------- Enrollment helpers ----------
  bool captureSample(uint8_t userId, uint8_t sampleIdx) {
    unsigned long tEnd = millis() + TOUCH_TIMEOUT_MS;
    const String bar = sLabel(sampleIdx) + " touch";
    Serial.printf("sample %u: place finger\n", sampleIdx + 1);
    while (millis() < tEnd) {
      showCountdown(bar, tEnd - millis(), CYAN);

      // Your library's single-sample capture/store:
      if (finger.addFinger(userId, 1, sampleIdx)) {
        String saved = sLabel(sampleIdx) + " saved";
        Serial.printf("[ENROLL] userID=%d sample=%d saved\n", userId, sampleIdx);
        logBoth(saved, GREEN);
        statusBar(saved, GREEN);
        ws.broadcastTXT(saved);
        return true;
      }
      delay(120);
    }
    logBoth("timeout: no finger", RED);
    statusBar(sLabel(sampleIdx) + " timeout", RED);
    return false;
  }

  bool add_user_process(uint8_t id) {
    screenClearLog();
    screenLog("Add fingerprint", GREEN);
    screenLog(String("User ID: ") + id, GREEN);

    //ws.broadcastTXT("Start S1: press OK and lift finger");
    waitBtnA_StartNext(0);

    for (uint8_t i = 0; i < SAMPLES_TOTAL; ++i) {
      screenLog(String("sample ") + (i + 1) + ": touch", CYAN);
      if (!captureSample(id, i)) {
        logBoth("registration failed", RED);
        statusBar("registration failed", RED);
        return false;
      }

      if (i < SAMPLES_TOTAL - 1) {
        screenLog("lift finger", YELLOW);
        ws.broadcastTXT("lift finger");
        waitBtnA_StartNext(i + 1);
      }
    }

    logBoth("registration ok", GREEN);
    statusBar("registration done", GREEN);
    ws.broadcastTXT("Registration done");
    return true;
  }

  // ---------- WS helpers ----------
  String makeStateJson() {
    String opStr = (currentOp == OP_IDLE) ? "idle" : (currentOp == OP_ENROLL ? "enroll" : "verify");
    uint32_t msLeft = 0;
    if (currentBusy && opDeadlineMs > millis()) msLeft = opDeadlineMs - millis();

    String json = "{";
    json += "\"sensorReady\":" + String(sensorReady ? "true" : "false");
    json += ",\"op\":\"" + opStr + "\"";
    json += ",\"busy\":" + String(currentBusy ? "true" : "false");
    json += ",\"user\":\"" + currentUserName + "\"";
    json += ",\"ms_left\":" + String(msLeft);
    json += ",\"cont\":" + String(contEnabled ? "true" : "false");
    json += ",\"cont_user\":\"" + contUser + "\"";
    if (lastResult.has) {
      json += ",\"last\":{";
      json += "\"ts\":" + String(lastResult.ts);
      json += ",\"action\":\"" + lastResult.action + "\"";
      json += ",\"name\":\"" + lastResult.name + "\"";
      json += ",\"id\":" + String(lastResult.id);
      json += ",\"ok\":" + String(lastResult.ok ? "true" : "false");
      json += ",\"reason\":\"" + lastResult.reason + "\"";
      json += "}";
    }
    json += "}";
    return json;
  }
  void wsBroadcastState() {
    String payload = makeStateJson();
    ws.broadcastTXT(payload);
  }
  void wsSendTo(uint8_t num, String txt) {
    ws.sendTXT(num, txt);
  }

  void addUserToList(const String& name) {
  String list = preferences.getString("user_list", "");

  // prevent duplicates
  String token = "," + name + ",";
  String wrapped = "," + list + ",";

  if (wrapped.indexOf(token) == -1) {
    if (list.length() == 0) list = name;
    else list += "," + name;

    preferences.putString("user_list", list);
  }
}

  // ---------- Ops ----------
  void handleRegisterRequest(const String& nameRaw) {
    String name = nameRaw;
    name.trim();
    if (!sensorReady) {
      logBoth("sensor not ready", RED);
      statusBar("sensor not ready", RED);
      return;
    }
    if (enrollInProgress || verifyInProgress) {
      logBoth("busy", YELLOW);
      statusBar("busy", YELLOW);
      return;
    }
    drawHeader2(String("Hi, ") + name + ".", YELLOW);

    int existing = preferences.getInt(("user_" + name + "_id").c_str(), -1);
    if (existing != -1) {
      logBoth("user already exists", RED);
      statusBar("user exists", RED);
      ws.broadcastTXT("user exist.");
      return;
    }

    int userID = preferences.getInt("next_user_id", 1);
    if (userID <= 0) userID = 1;

    logBoth(String("registering ") + name + " -> ID " + userID, WHITE);
    currentOp = OP_ENROLL;
    currentBusy = true;
    currentUserName = name;
    opDeadlineMs = millis() + (SAMPLES_TOTAL * TOUCH_TIMEOUT_MS) + 30000;
    lastResult = LastResult{};
    enrollInProgress = true;

    xTaskCreatePinnedToCore([](void* p) {
      int userID = (int)p;
      String snapName = currentUserName;
      bool ok = add_user_process((uint8_t)userID);
      if (ok) {
        preferences.putInt(("user_" + snapName + "_id").c_str(), userID);
        addUserToList(snapName);
        preferences.putInt("next_user_id", userID + 1);
        logBoth("user mapping saved: " + snapName + " -> " + String(userID), GREEN);
      } else {
        logBoth("enrollment failed; mapping not saved", RED);
      }
      lastResult = { true, "register", snapName, userID, ok, ok ? "registration ok" : "registration failed", millis() };
      enrollInProgress = false;
      currentBusy = false;
      currentOp = OP_IDLE;
      vTaskDelete(NULL);
    },
                            "RegisterTask", 4096, (void*)userID, 1, NULL, 1);

    wsBroadcastState();
  }

  void handleVerifyRequest(const String& name) {

  //reset continuous verify when starting manual login
  contEnabled = false;
  contUser = "";
  contLastKickMs = 0;

  //reset operation state
  btnATriggered = false;
  lastResult = LastResult{};
  lastPushedTs = 0;

    if (!sensorReady) {
      logBoth("sensor not ready", RED);
      statusBar("sensor not ready", RED);
      return;
    }
    if (enrollInProgress) {
      logBoth("busy enrolling", YELLOW);
      statusBar("busy enrolling", YELLOW);
      return;
    }

    if (verifyInProgress) {
      logBoth("reset old verify", YELLOW);

      verifyInProgress = false;
      currentBusy = false;
      currentOp = OP_IDLE;
      currentUserName = "";
      opDeadlineMs = 0;

      delay(100);
}

    drawHeader2(String("Hi, ") + name + ".", YELLOW);

    int storedID = preferences.getInt(("user_" + name + "_id").c_str(), -1);
    if (storedID == -1) {
      logBoth("user not found", RED);
      statusBar("user not found", RED);
      ws.broadcastTXT("user not found");  // <-- let Unity bounce the UI
      return;
    }

    logBoth(String("verifying ID ") + storedID, WHITE);

    currentOp = OP_VERIFY;
    currentBusy = true;
    currentUserName = name;
    opDeadlineMs = millis() + VERIFY_TIMEOUT_MS;
    lastResult = LastResult{};
    verifyInProgress = true;

    xTaskCreatePinnedToCore([](void* p) {
      int storedID = (int)p;

      screenClearLog();
      screenLog("Verify: touch", CYAN);
      screenLog(String("Expect ID: ") + storedID, CYAN);
      statusBar("touch to verify", CYAN);
      ws.broadcastTXT("place finger");  // <-- one prompt for Unity

      uint32_t tStart = millis();
      uint32_t tEnd = tStart + VERIFY_TIMEOUT_MS;

      bool ok = false, wrong = false;

      // touch detection heuristics
      bool touchDetected = false;
      uint32_t touchStart = 0;
      int nonSuccessStreak = 0;

      // baseline the sensor "idle" value
      bool baselineSet = false;
      uint8_t baseline = 0xFF;
      int baselineConfirm = 0;

      while ((int32_t)(tEnd - millis()) > 0) {
        showCountdown("verify", tEnd - millis(), CYAN);

        uint8_t res = finger.available();  // library-specific status code

        // --- baseline learning (idle value seen a few times) ---
        if (!baselineSet) {
          if (baselineConfirm == 0) {
            baseline = res;
            baselineConfirm = 1;
          } else if (res == baseline) {
            baselineConfirm++;
          } else {
            baseline = res;
            baselineConfirm = 1;
          }
          if (baselineConfirm >= 3) baselineSet = true;
        }

        // --- success path ---
        if (res == ACK_SUCCESS) {
          int id = finger.getFingerID();
          Serial.printf("[VERIFY] ACK_SUCCESS, sensor returned ID=%d, expected=%d\n", id, storedID);

          if (id == storedID) {
            ok = true;
            break;
          }
          if (id > 0 && id != storedID) {
            wrong = true;
            logBoth(String("verify: WRONG FINGER (saw ID ") + id + ")", RED);
            statusBar("wrong finger", RED);
            break;
          }
          // id == 0 → still no success; continue loop
        }

        // --- touch detect by deviation from baseline after a small arm delay ---
        if (baselineSet && (res != baseline)) {
          if (!touchDetected && millis() - tStart > VERIFY_ARM_DELAY_MS) {
            touchDetected = true;
            touchStart = millis();
            nonSuccessStreak = 0;
          }
        }

        if (touchDetected) {
        //   if (res == ACK_SUCCESS) {
        //     int id2 = finger.getFingerID();
        //     if (id2 == storedID) {
        //       ok = true;
        //       break;
        //     }
        //     if (id2 > 0 && id2 != storedID) {
        //       wrong = true;
        //       statusBar("wrong finger", RED);
        //       logBoth("verify: WRONG FINGER", RED);
        //       break;
        //     }
        //   }
        //   // If we've been touching but never got a positive match for a while, call it wrong
           nonSuccessStreak++;

           if ((millis() - touchStart >= WRONG_DECISION_WINDOW_MS) && (nonSuccessStreak >= NONSUCCESS_STREAK_N)) {
            wrong = true;
            statusBar("wrong finger", RED);
            logBoth("verify: WRONG FINGER (no positive match after touch)", RED);
            break;
          }
        }

        delay(50);
      }

      if (ok) {
  logBoth("verify ok", GREEN);
  statusBar("verify ok", GREEN);
  ws.broadcastTXT("verified");
  lastResult = { true, "verify", currentUserName, storedID, true, "verify ok", millis() };
}
else if (wrong) {
  statusBar("wrong finger", RED);
  ws.broadcastTXT("wrong finger");
  lastResult = { true, "verify", currentUserName, storedID, false, "wrong finger", millis() };
}
else if (touchDetected) {
  logBoth("verify: WRONG FINGER (no enrolled match)", RED);
  statusBar("wrong finger", RED);
  ws.broadcastTXT("wrong finger");
  lastResult = { true, "verify", currentUserName, storedID, false, "wrong finger", millis() };
}
else {
  logBoth("verify failed (timeout)", RED);
  statusBar("verify failed", RED);
  ws.broadcastTXT("verify timeout");
  lastResult = { true, "verify", currentUserName, storedID, false, "timeout", millis() };
}

      verifyInProgress = false;
      currentBusy = false;
      currentOp = OP_IDLE;

      currentUserName = "";
      opDeadlineMs = 0;
      btnATriggered = false;
      touchDetected = false;
      nonSuccessStreak = 0;

      vTaskDelete(NULL);
    },
                            "VerifyTask", 4096, (void*)storedID, 1, NULL, 1);

    wsBroadcastState();
  }


  void handleDeleteRequest(const String& nameRaw) {
    String name = nameRaw;
    name.trim();
    int storedID = preferences.getInt(("user_" + name + "_id").c_str(), -1);
    if (storedID == -1) {
      logBoth("user not found", RED);
      statusBar("user not found", RED);
      return;
    }
    logBoth(String("deleting ID ") + storedID, WHITE);

    if (finger.delFinger(storedID)) {
      preferences.remove(("user_" + name + "_id").c_str());
      logBoth("sensor delete ok", GREEN);
      statusBar("delete ok", GREEN);
      lastResult = { true, "delete", name, storedID, true, "sensor delete ok", millis() };
    } else {
      logBoth("sensor delete failed", RED);
      statusBar("delete failed", RED);
      lastResult = { true, "delete", name, storedID, false, "sensor delete failed", millis() };
    }
    wsBroadcastState();
  }

String makeUsersJson() {
  String list = preferences.getString("user_list", "");
  String json = "{\"type\":\"USERS\",\"users\":[";
  bool first = true;

  int start = 0;
  while (start < list.length()) {
    int comma = list.indexOf(',', start);
    if (comma == -1) comma = list.length();

    String name = list.substring(start, comma);
    name.trim();

    if (name.length() > 0) {
      int id = preferences.getInt(("user_" + name + "_id").c_str(), -1);

      // only include valid users that still exist
      if (id != -1) {
        if (!first) json += ",";
        json += "{\"name\":\"" + name + "\",\"id\":" + String(id) + "}";
        first = false;
      }
    }

    start = comma + 1;
  }

  json += "]}";
  return json;
}

  // ---------- WebSocket handlers ----------
  void onWsEvent(uint8_t num, WStype_t type, uint8_t * payload, size_t length) {
    switch (type) {
      case WStype_CONNECTED:
        {
          IPAddress ip = ws.remoteIP(num);
          Serial.printf("WS client [%u] connected: %s\n", num, ip.toString().c_str());
          String payload = makeStateJson();  // create lvalue
          ws.sendTXT(num, payload);
        }
        break;

      case WStype_DISCONNECTED:
        Serial.printf("WS client [%u] disconnected\n", num);
        break;

      case WStype_TEXT:
        {
          String msg = String((char*)payload, length);
          msg.trim();
          Serial.printf("WS RX[%u]: %s\n", num, msg.c_str());

          if (msg.equalsIgnoreCase("ping")) {
            ws.sendTXT(num, "pong");
            return;
          }
          if (msg.equalsIgnoreCase("state")) {
            String payload = makeStateJson();
            ws.sendTXT(num, payload);
            return;
          }

          if (msg.equalsIgnoreCase("list")) {
            String payload = makeUsersJson();
            ws.sendTXT(num, payload);
            return;
          }
          
          if (msg.startsWith("register:")) {
            handleRegisterRequest(msg.substring(9));
            return;
          }
          if (msg.startsWith("verify:")) {
            handleVerifyRequest(msg.substring(7));
            return;
          }
          if (msg.startsWith("delete:")) {
            handleDeleteRequest(msg.substring(7));
            return;
          }
          if (msg.startsWith("cont_start:")) {
            contUser = msg.substring(11);
            contEnabled = (contUser.length() > 0);
            wsBroadcastState();
            return;
          }
          if (msg.equalsIgnoreCase("cont_stop")) {
            contEnabled = false;
            contUser = "";
            wsBroadcastState();
            return;
          }
          if (msg.equalsIgnoreCase("btnA")) {
            btnATriggered = true;
            return;
          }
        }
        break;

      default: break;
    }
  }

// ---------- HTTP (optional) ----------
#if ENABLE_HTTP
  void handleRoot() {
    String body = String("M5 Fingerprint @ ") + WiFi.localIP().toString() + "\n";
    server.send(200, "text/plain", body);
  }
  void handleStateHTTP() {
    server.send(200, "application/json", makeStateJson());
  }
#endif

  // ---------- setup / loop ----------
  void setup() {
    auto cfg = M5.config();
    M5.begin(cfg);
    M5.Display.setRotation(1);
    M5.Display.setTextSize(2);
    M5.Display.setTextWrap(false);
    M5.Display.fillScreen(BLACK);
    Serial.begin(115200);
    drawHeader1("M5 Fingerprint");
    drawHeader2("Starting...", YELLOW);
    screenClearLog();
    statusBar("booting...", YELLOW);

    connectToWiFi();
    preferences.begin("users", false);

    // WebSocket
    ws.begin();
    ws.onEvent(onWsEvent);
    logBoth(String("WS:   ws://") + WiFi.localIP().toString() + ":" + WS_PORT + "/", WHITE);

// Optional HTTP
#if ENABLE_HTTP
    server.on("/", HTTP_GET, handleRoot);
    server.on("/state", HTTP_GET, handleStateHTTP);
    server.begin();
    logBoth(String("http:") + WiFi.localIP().toString() + ":" + HTTP_PORT + "/", WHITE);
#endif

    // Sensor init (auto-baud)
    xTaskCreatePinnedToCore(sensorInitTask, "SensorInit", 4096, NULL, 0, NULL, 0);
    motionSetup();
  }

  void loop() {
    //if(isFingerPrint){
    M5.update();

    // ---- Short press of power button toggles FP <-> IMU display ----
    if (M5.BtnPWR.wasPressed()) {
      toggleDisplayMode();  // switch mode

      if (displayMode == DISP_IMU) {
        // Force a quick IMU header refresh
        M5.Display.clear();
        M5.Display.setCursor(0, 12);
        M5.Display.printf("IMU  A=Hold  B=Zero");
      } else {
        // Back to fingerprint view: redraw header & log area
        M5.Display.fillScreen(BLACK);
        drawHeader1("M5 Fingerprint");
        // if WiFi is connected, show IP in header2
        if (WiFi.status() == WL_CONNECTED) {
          drawHeader2("IP: " + WiFi.localIP().toString(), YELLOW);
        } else {
          drawHeader2("WiFi not connected", RED);
        }
        screenClearLog();
      }
    }
    ws.loop();
#if ENABLE_HTTP
    server.handleClient();
#endif

    // Push WS updates: new result -> broadcast once
    if (lastResult.has && lastResult.ts != 0 && lastResult.ts != lastPushedTs) {
      lastPushedTs = lastResult.ts;
      wsBroadcastState();
    }
    // While busy, also push state periodically for smooth UIs
    if (currentBusy && millis() - lastStatePushMs > CONT_STATE_PUSH_INTERVAL_MS) {
      lastStatePushMs = millis();
      wsBroadcastState();
    }
    // Long-press BtnB (~5s) to clear all
    // BtnB behavior:
    //  - Short press (<800 ms)  -> toggle display: FP <-> IMU
    //  - Long press (>=5000 ms) -> clear all fingerprints (same as before)
    // Long-press BtnB (~5s) to clear all fingerprints (original behaviour)
    if (M5.BtnB.isPressed()) {
      if (btnHoldStart == 0) btnHoldStart = millis();

      if (!btnClearTriggered && millis() - btnHoldStart > 5000) {
        btnClearTriggered = true;

        bool ok = finger.delAllFinger();
        Serial.printf("[CLEAR] delAllFinger returned: %s\n", ok ? "true" : "false");

        if (ok) {
          preferences.clear();
          preferences.putInt("next_user_id", 1);

          logBoth("All fingerprints & users cleared.", YELLOW);
          screenClearLog();
          statusBar("data cleared", YELLOW);
    }   else {
          logBoth("WARNING: sensor clear failed", RED);
          statusBar("sensor clear failed", RED);
    }

      wsBroadcastState();
  }
}   else {
     btnHoldStart = 0;
     btnClearTriggered = false;
}
    // Continuous mode: trigger verifies at a safe cadence when idle
    if (contEnabled && sensorReady && !currentBusy && !enrollInProgress && !verifyInProgress) {
      if (millis() - contLastKickMs >= CONT_MIN_GAP_MS && contUser.length() > 0) {
        contLastKickMs = millis();
        handleVerifyRequest(contUser);
      }
    }
    motionLoop();
    delay(5);
    //}
    //else{
    // continuous auth code
    // if continuous parity is lost, set isFingerPrint to 1

    // added just if else in the lopp
    //}
  }
