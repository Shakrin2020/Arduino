// M5StickC Plus2 — IMU YPR over WebSocket (calm roll; no-mag Mahony w/ X,Y only)
// - Stronger gravity lock on pitch/roll (X,Y), no Z error (ez=0) to avoid yaw→roll leakage
// - Better gyro bias handling (initial avg + safe still-time leaky update)
// - Light LPF on raw gyro/accel and display EMA
// - BtnA = HOLD toggle, BtnB = ZERO pose
// - CSV out: "pitch,roll,yaw"

#include "M5StickCPlus2.h"
#include <math.h>
#include <WiFi.h>
#include <WebSocketsServer.h>

// ===== Wi-Fi / WebSocket =====
static const char* WIFI_SSID = "Galaxy A54 5G ED29";
static const char* WIFI_PASS = "shakrin2024";
static const uint16_t WS_PORT = 82;
WebSocketsServer ws(WS_PORT);
IPAddress ipAddr;

// ===== Axis sign/mapping (flip here if directions feel wrong) =====
static const int AX_SIGN = +1, AY_SIGN = +1, AZ_SIGN = +1;
static const int GX_SIGN = +1, GY_SIGN = +1, GZ_SIGN = +1;

// ===== UI & smoothing =====
static const uint32_t DISP_EVERY = 200;     // ms (5 Hz)
static const float    DISP_EMA    = 0.20f;  // display EMA
static const float    RAW_LPF     = 0.12f;  // light LPF on raw imu (0..1)

// ===== Mahony (NO magnetometer) — lock gravity on X/Y only =====
static const float KpXY   = 5.0f;   // stronger proportional gain for roll/pitch
static const float KiXY   = 0.02f;  // integral for X/Y (bias rejection)
static const float I_CLAMP= 0.15f;  // rad/s clamp for I-term (per-axis)

// ===== Still detection for bias updates =====
static const float GYRO_STILL_DPS   = 0.35f; // tighter still threshold
static const float ACC_MAG_TOL      = 0.05f; // | |a| - 1g | < tol
static const int   STILL_FRAMES_REQ = 18;    // consecutive frames to accept still
static const float BIAS_ALPHA       = 0.03f; // leaky step when still

// ===== Boot settle-then-zero =====
static const uint32_t SETTLE_MS_MIN = 700;

// Bias (deg/s)
struct Bias { float gx=0, gy=0, gz=0; } bias;

// Quaternion
struct Quat { float w=1, x=0, y=0, z=0; } q, q_zero;

// Integral term (rad/s) — only X,Y used (no Z without mag)
float exInt=0, eyInt=0;

// Displayed (smoothed) angles
float p_disp=0, r_disp=0, y_disp=0;

// LPF states
struct LPF3 { float x=0,y=0,z=0; } accLPF, gyrLPF;

uint32_t last_us=0, boot_ms=0;
bool hold=false, bootZeroDone=false;
int stillFrames=0;

// -------- math helpers --------
static inline float rad2deg(float r){ return r * 57.29577951308232f; }
static inline float deg2rad(float d){ return d * 0.017453292519943295f; }
static inline float clampf(float v,float lo,float hi){ return (v<lo)?lo:((v>hi)?hi:v); }
static inline void  qNormalize(Quat& q){
  float n = sqrtf(q.w*q.w+q.x*q.x+q.y*q.y+q.z*q.z);
  if(n>0){ q.w/=n; q.x/=n; q.y/=n; q.z/=n; }
}
static inline Quat qMul(const Quat&a,const Quat&b){
  return Quat{
    a.w*b.w - a.x*b.x - a.y*b.y - a.z*b.z,
    a.w*b.x + a.x*b.w + a.y*b.z - a.z*b.y,
    a.w*b.y - a.x*b.z + a.y*b.w + a.z*b.x,
    a.w*b.z + a.x*b.y - a.y*b.x + a.z*b.w
  };
}
static inline Quat qConj(const Quat&a){ return Quat{a.w,-a.x,-a.y,-a.z}; }

static inline void eulerZYXFromQ(const Quat& q,float& yaw,float& pitch,float& roll){
  float sinr_cosp=2.0f*(q.w*q.x + q.y*q.z);
  float cosr_cosp=1.0f-2.0f*(q.x*q.x + q.y*q.y);
  float r=atan2f(sinr_cosp, cosr_cosp);

  float sinp=2.0f*(q.w*q.y - q.z*q.x);
  float p=(fabsf(sinp)>=1.0f)?copysignf(M_PI/2.0f, sinp):asinf(sinp);

  float siny_cosp=2.0f*(q.w*q.z + q.x*q.y);
  float cosy_cosp=1.0f-2.0f*(q.y*q.y + q.z*q.z);
  float y=atan2f(siny_cosp, cosy_cosp);

  roll=rad2deg(r); pitch=rad2deg(p); yaw=rad2deg(y);
}

// ===== Mahony (no mag): use only X,Y error from gravity, ez=0 =====
void mahonyUpdateXY(float gx_dps,float gy_dps,float gz_dps, float ax,float ay,float az, float dt){
  // accel normalize if sane
  float an = sqrtf(ax*ax + ay*ay + az*az);
  bool accel_ok=(an>0.5f && an<2.0f);
  if(accel_ok){ ax/=an; ay/=an; az/=an; }

  // estimated gravity from q
  float vx = 2.0f*(q.x*q.z - q.w*q.y);
  float vy = 2.0f*(q.w*q.x + q.y*q.z);
  float vz = q.w*q.w - q.x*q.x - q.y*q.y + q.z*q.z;

  float ex=0, ey=0; // no ez without mag!
  if(accel_ok){
    ex = (ay*vz - az*vy);
    ey = (az*vx - ax*vz);

    // I-term only for X,Y, clamped
    exInt = clampf(exInt + KiXY * ex * dt, -I_CLAMP, I_CLAMP);
    eyInt = clampf(eyInt + KiXY * ey * dt, -I_CLAMP, I_CLAMP);
  }

  // Gyro (deg/s → rad/s) + PI on X,Y only
  float wx = deg2rad(gx_dps) + KpXY*ex + exInt;
  float wy = deg2rad(gy_dps) + KpXY*ey + eyInt;
  float wz = deg2rad(gz_dps); // no ez term here

  // integrate q
  Quat qDot = {
    -0.5f*(q.x*wx + q.y*wy + q.z*wz),
     0.5f*(q.w*wx + q.y*wz - q.z*wy),
     0.5f*(q.w*wy - q.x*wz + q.z*wx),
     0.5f*(q.w*wz + q.x*wy - q.y*wx)
  };
  q.w+=qDot.w*dt; q.x+=qDot.x*dt; q.y+=qDot.y*dt; q.z+=qDot.z*dt;
  qNormalize(q);
}

void zeroPoseNow(){
  q_zero=q;
  p_disp=r_disp=y_disp=0;
  exInt=eyInt=0;
}

void calibrateGyroBias(int N){
  bias={};
  exInt=eyInt=0;
  int n=0;
  // small LPF during capture to reject flicker
  LPF3 tmp={};
  while(n<N){
    if(StickCP2.Imu.update()){
      auto d=StickCP2.Imu.getImuData();
      tmp.x = (1.0f-RAW_LPF)*tmp.x + RAW_LPF*(GX_SIGN*d.gyro.x);
      tmp.y = (1.0f-RAW_LPF)*tmp.y + RAW_LPF*(GY_SIGN*d.gyro.y);
      tmp.z = (1.0f-RAW_LPF)*tmp.z + RAW_LPF*(GZ_SIGN*d.gyro.z);
      bias.gx += tmp.x; bias.gy += tmp.y; bias.gz += tmp.z;
      ++n;
    }
    delay(2);
  }
  bias.gx/=N; bias.gy/=N; bias.gz/=N;
}

bool updateBiasIfStill(float ax,float ay,float az,float gx_raw,float gy_raw,float gz_raw){
  float gmag = sqrtf(gx_raw*gx_raw + gy_raw*gy_raw + gz_raw*gz_raw);
  float amag = sqrtf(ax*ax + ay*ay + az*az);
  bool still = (gmag < GYRO_STILL_DPS) && (fabsf(amag-1.0f) < ACC_MAG_TOL);
  if(still){
    bias.gx = (1.0f-BIAS_ALPHA)*bias.gx + BIAS_ALPHA*(GX_SIGN*gx_raw);
    bias.gy = (1.0f-BIAS_ALPHA)*bias.gy + BIAS_ALPHA*(GY_SIGN*gy_raw);
    bias.gz = (1.0f-BIAS_ALPHA)*bias.gz + BIAS_ALPHA*(GZ_SIGN*gz_raw);
  }
  return still;
}

// ===== WebSocket =====
void onWsEvent(uint8_t num, WStype_t type, uint8_t * payload, size_t len){
  if(type==WStype_TEXT){
    String cmd((const char*)payload,len); cmd.trim(); cmd.toUpperCase();
    if(cmd=="ZERO"||cmd=="BTN_B"||cmd=="ZERO_ALL"){ zeroPoseNow(); ws.sendTXT(num,"ACK:ZERO"); }
    else if(cmd=="HOLD:ON"){ hold=true; ws.sendTXT(num,"ACK:HOLD:ON"); }
    else if(cmd=="HOLD:OFF"){ hold=false; ws.sendTXT(num,"ACK:HOLD:OFF"); }
    else if(cmd=="PING"){ ws.sendTXT(num,"PONG"); }
    else { ws.sendTXT(num,"ERR:UNKNOWN_CMD"); }
  }
}

void setup(){
  auto cfg = M5.config();
  StickCP2.begin(cfg);
  Serial.begin(115200);

  StickCP2.Display.setRotation(1);
  StickCP2.Display.setTextColor(WHITE);
  StickCP2.Display.setFont(&fonts::FreeSansBold9pt7b);
  StickCP2.Display.setTextSize(1);
  StickCP2.Display.clear();
  StickCP2.Display.setCursor(0, 18);
  StickCP2.Display.printf("IMU  A=Hold  B=Zero");

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  uint32_t t0=millis();
  while(WiFi.status()!=WL_CONNECTED && millis()-t0<10000){ delay(100); }
  ipAddr = WiFi.localIP();

  ws.begin();
  ws.onEvent(onWsEvent);

  // warm up IMU
  for(int i=0;i<20;++i){ StickCP2.Imu.update(); delay(2); }

  calibrateGyroBias(500); // ~1s calm capture

  q = Quat{1,0,0,0};
  last_us = micros();
  boot_ms  = millis();
  bootZeroDone=false; stillFrames=0;
}

void loop(){
  StickCP2.update();
  ws.loop();

  if(StickCP2.BtnA.wasPressed()) hold = !hold;
  if(StickCP2.BtnB.wasPressed()) zeroPoseNow();

  if(StickCP2.Imu.update() && !hold){
    auto d = StickCP2.Imu.getImuData();

    // ---- Raw with sign, then light LPF ----
    float ax_raw = AX_SIGN * d.accel.x;
    float ay_raw = AY_SIGN * d.accel.y;
    float az_raw = AZ_SIGN * d.accel.z;
    float gx_raw = GX_SIGN * d.gyro.x;
    float gy_raw = GY_SIGN * d.gyro.y;
    float gz_raw = GZ_SIGN * d.gyro.z;

    accLPF.x = (1.0f-RAW_LPF)*accLPF.x + RAW_LPF*ax_raw;
    accLPF.y = (1.0f-RAW_LPF)*accLPF.y + RAW_LPF*ay_raw;
    accLPF.z = (1.0f-RAW_LPF)*accLPF.z + RAW_LPF*az_raw;

    gyrLPF.x = (1.0f-RAW_LPF)*gyrLPF.x + RAW_LPF*gx_raw;
    gyrLPF.y = (1.0f-RAW_LPF)*gyrLPF.y + RAW_LPF*gy_raw;
    gyrLPF.z = (1.0f-RAW_LPF)*gyrLPF.z + RAW_LPF*gz_raw;

    // update bias when truly still (consecutive frames check below)
    bool still_now = updateBiasIfStill(accLPF.x,accLPF.y,accLPF.z, gx_raw,gy_raw,gz_raw);

    // bias-corrected gyro
    float gx = gyrLPF.x - bias.gx;
    float gy = gyrLPF.y - bias.gy;
    float gz = gyrLPF.z - bias.gz;

    // dt
    uint32_t now_us = micros();
    float dt = (now_us - last_us) * 1e-6f;
    if (dt<=0 || dt>0.2f) dt = 1.0f/60.0f;
    last_us = now_us;

    // Mahony (X,Y only correction)
    mahonyUpdateXY(gx, gy, gz, accLPF.x, accLPF.y, accLPF.z, dt);

    // ----- boot settle-then-zero -----
    if(!bootZeroDone && (millis()-boot_ms)>=SETTLE_MS_MIN){
      // use raw magnitudes for decisiveness
      float gmag = sqrtf(gx_raw*gx_raw + gy_raw*gy_raw + gz_raw*gz_raw);
      float amag = sqrtf(accLPF.x*accLPF.x + accLPF.y*accLPF.y + accLPF.z*accLPF.z);
      bool still = (gmag < GYRO_STILL_DPS) && (fabsf(amag - 1.0f) < ACC_MAG_TOL);
      stillFrames = still ? (stillFrames+1) : 0;
      if(stillFrames >= STILL_FRAMES_REQ){
        zeroPoseNow();
        bootZeroDone=true;
      }
    }
    // ----------------------------------

    // relative orientation
    Quat q_rel = qMul(qConj(q_zero), q);

    float yaw_deg, pitch_deg, roll_deg;
    eulerZYXFromQ(q_rel, yaw_deg, pitch_deg, roll_deg);

    // display smoothing
    p_disp = (1.0f-DISP_EMA)*p_disp + DISP_EMA*pitch_deg;
    r_disp = (1.0f-DISP_EMA)*r_disp + DISP_EMA*roll_deg;
    y_disp = (1.0f-DISP_EMA)*y_disp + DISP_EMA*yaw_deg;

    // out
    char line[64];
    int n = snprintf(line,sizeof(line),"%.2f,%.2f,%.2f", p_disp,r_disp,y_disp);
    if(n>0){ Serial.println(line); ws.broadcastTXT(line,n); }
  }

  // UI 5 Hz
  static uint32_t lastDisp=0; uint32_t now=millis();
  if(now-lastDisp>=DISP_EVERY){
    lastDisp=now;
    StickCP2.Display.clear();
    StickCP2.Display.setCursor(0,12);
    if(WiFi.status()==WL_CONNECTED){
      StickCP2.Display.printf("IMU  A=Hold  B=Zero%s\nIP:%s:%u",
        hold?" [HOLD]":"", ipAddr.toString().c_str(), WS_PORT);
    }else{
      StickCP2.Display.printf("A=Hold  B=Zero%s\nWiFi: not connected", hold?" [HOLD]":"");
    }
    StickCP2.Display.setCursor(0,50);
    StickCP2.Display.printf("Pitch: %7.2f deg\n", p_disp);
    StickCP2.Display.printf("Roll : %7.2f deg\n", r_disp);
    StickCP2.Display.printf("Yaw  : %7.2f deg\n",  y_disp);
  }

  ws.loop();
  delay(1);
}
