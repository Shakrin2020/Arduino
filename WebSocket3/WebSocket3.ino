// ================== M5StickC Plus2 – Fingerprint (WebSocket-first, Continuous Auth) ==================
// Board: ESP32 (M5StickC Plus2)
// Requires libs: M5Unified, arduinoWebSockets (Links2004/WebSockets), Preferences (built-in), WiFi (built-in)
// Sensor lib: M5_FPC1020A

#include <M5Unified.h>
#include "M5_FPC1020A.h"
#include <WiFi.h>
#include <Preferences.h>
#include <WebSocketsServer.h>

// ======== Optional HTTP (enabled=1 keeps tiny health endpoints) ========
#define ENABLE_HTTP 1
#if ENABLE_HTTP
  #include <WebServer.h>
#endif

// ---------- WiFi ----------
const char* WIFI_SSID = "Galaxy A54 5G ED29";
const char* WIFI_PASS = "shakrin2024";

// ---------- WS ----------
const uint16_t WS_PORT = 82;
WebSocketsServer ws(WS_PORT);

#if ENABLE_HTTP
const uint16_t HTTP_PORT = 81;
WebServer      server(HTTP_PORT);
#endif

// ---------- Sensor pins ----------
constexpr int FPC_RX = 26;   // ESP32 RX (from sensor TX)
constexpr int FPC_TX = 0;    // ESP32 TX (to sensor RX)

//HardwareSerial fpSerial(1);
M5_FPC1020A    finger;

// Try multiple bauds (some units differ)
const uint32_t BAUD_CANDIDATES[] = {19200, 57600, 115200};
uint32_t ACTIVE_BAUD = 0;

// ---------- Enrollment/Verify timings ----------
constexpr uint32_t TOUCH_TIMEOUT_MS = 30000; // 30s per sample
constexpr uint8_t  SAMPLES_TOTAL    = 6;     // number of enrollment samples

// Verify heuristics (kept for possible extensions)
constexpr uint32_t VERIFY_TIMEOUT_MS            = 20000;
constexpr uint32_t CONT_MIN_GAP_MS              = 3000;   // min gap between auto verifies
constexpr uint32_t CONT_STATE_PUSH_INTERVAL_MS  = 1000;   // push state once per second while busy
// Verify heuristics (add these if missing)
constexpr uint32_t VERIFY_ARM_DELAY_MS         = 600;   // wait ~0.6s before treating deviations as "touch"
constexpr uint32_t WRONG_DECISION_WINDOW_MS    = 1000;  // after touch, give ~1s to find a positive match
constexpr int      NONSUCCESS_STREAK_N         = 5;     // ~5*50ms cycles with no success => call it wrong


// ---------- Globals ----------
Preferences    preferences;   // NVS namespace: "users"

struct LastResult {
  bool   has = false;
  String action;
  String name;
  int    id = -1;
  bool   ok = false;
  String reason;
  uint32_t ts = 0;
};
LastResult lastResult;
uint32_t   lastPushedTs = 0;
uint32_t   lastStatePushMs = 0;

volatile bool sensorReady      = false;
volatile bool enrollInProgress = false;
volatile bool verifyInProgress = false;
volatile bool btnATriggered    = false;

// Continuous mode
bool           contEnabled     = false;
String         contUser        = "";
uint32_t       contLastKickMs  = 0;

uint32_t btnHoldStart = 0;
bool     btnClearTriggered = false;

// ---------- Display layout ----------
static const int HEADER1_Y = 4;
static const int HEADER2_Y = 26;
static const int LOG_TOP   = 48;
static const int LINE_H    = 20;
static const int STATUS_H  = 18;
int logY = LOG_TOP;

// ---------- App state ----------
enum Op { OP_IDLE, OP_ENROLL, OP_VERIFY };
volatile Op       currentOp       = OP_IDLE;
volatile bool     currentBusy     = false;
String            currentUserName = "";
uint32_t          opDeadlineMs    = 0;

// ---------- Forward declarations ----------
void wsBroadcastState();
String makeStateJson();
void handleRegisterRequest(const String& nameRaw);
void handleVerifyRequest(const String& nameRaw);
void handleDeleteRequest(const String& nameRaw);
void sensorInitTask(void*);
bool  add_user_process(uint8_t id);

// ---------- UI helpers ----------
void drawHeader1(const String& s, uint16_t color = WHITE) {
  M5.Display.setTextColor(color, BLACK);
  M5.Display.setCursor(4, HEADER1_Y);
  M5.Display.fillRect(0, 0, M5.Display.width(), HEADER2_Y, BLACK);
  M5.Display.printf("%s", s.c_str());
}
void drawHeader2(const String& s, uint16_t color = WHITE) {
  M5.Display.setTextColor(color, BLACK);
  M5.Display.setCursor(4, HEADER2_Y);
  M5.Display.fillRect(0, HEADER2_Y, M5.Display.width(), LOG_TOP - HEADER2_Y, BLACK);
  M5.Display.printf("%s", s.c_str());
}
void screenClearLog() {
  M5.Display.fillRect(0, LOG_TOP, M5.Display.width(), M5.Display.height() - LOG_TOP - STATUS_H, BLACK);
  logY = LOG_TOP;
}
void statusBar(const String& s, uint16_t color = WHITE) {
  M5.Display.fillRect(0, M5.Display.height() - STATUS_H, M5.Display.width(), STATUS_H, BLACK);
  M5.Display.setTextColor(color, BLACK);
  M5.Display.setCursor(4, M5.Display.height() - STATUS_H + 2);
  M5.Display.printf("%s", s.c_str());
}
void screenLog(const String& msg, uint16_t color = WHITE) {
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
inline String sLabel(uint8_t idx) { return String("S") + (idx + 1); }
inline void showCountdown(const String& prefix, uint32_t msLeft, uint16_t color = YELLOW) {
  uint32_t sec = (msLeft + 999) / 1000;
  statusBar(prefix + " (" + String(sec) + "s)", color);
}

// Gate each sample on OK/BtnA
void waitBtnA_StartNext(uint8_t nextIdx) {
  btnATriggered = false;
  while (M5.BtnA.isPressed()) { M5.update(); delay(5); }

  String line = "Start " + sLabel(nextIdx) + ": press A and lift your finger";
  statusBar(line, YELLOW);
  ws.broadcastTXT(line);

  uint32_t pressStart = 0; bool seen = false;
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
      if (!seen) { pressStart = millis(); seen = true; }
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
  while (WiFi.status() != WL_CONNECTED && tries++ < 60) {
    delay(500);
    statusBar("WiFi connecting...", YELLOW);
  }
  if (WiFi.status() == WL_CONNECTED) {
    logBoth(String("WiFi: ") + WiFi.localIP().toString(), GREEN);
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
  statusBar(ok ? "sensor ready" : "sensor NOT found", ok ? GREEN : RED);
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

  ws.broadcastTXT("Start S1: press A and lift finger");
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

// ---------- Ops ----------
void handleRegisterRequest(const String& nameRaw) {
  String name = nameRaw; name.trim();
  if (!sensorReady)                         { logBoth("sensor not ready", RED); statusBar("sensor not ready", RED); return; }
  if (enrollInProgress || verifyInProgress) { logBoth("busy", YELLOW);         statusBar("busy", YELLOW);         return; }
  drawHeader2(String("Hi, ") + name + ".", YELLOW);

  int existing = preferences.getInt(("user_" + name + "_id").c_str(), -1);
  if (existing != -1) { logBoth("user already exists", RED); statusBar("user exists", RED); ws.broadcastTXT("user exist."); return; }

  int userID = preferences.getInt("next_user_id", 1);
  if (userID <= 0) userID = 1;

  logBoth(String("registering ") + name + " -> ID " + userID, WHITE);
  currentOp        = OP_ENROLL;
  currentBusy      = true;
  currentUserName  = name;
  opDeadlineMs     = millis() + (SAMPLES_TOTAL * TOUCH_TIMEOUT_MS) + 30000;
  lastResult       = LastResult{};
  enrollInProgress = true;

  xTaskCreatePinnedToCore([](void* p){
    int userID = (int)p;
    String snapName = currentUserName;
    bool ok = add_user_process((uint8_t)userID);
    if (ok) {
      preferences.putInt(("user_" + snapName + "_id").c_str(), userID);
      preferences.putInt("next_user_id", userID + 1);
      logBoth("user mapping saved: " + snapName + " -> " + String(userID), GREEN);
    } else {
      logBoth("enrollment failed; mapping not saved", RED);
    }
    lastResult = { true, "register", snapName, userID, ok, ok ? "registration ok" : "registration failed", millis() };
    enrollInProgress = false; currentBusy = false; currentOp = OP_IDLE;
    vTaskDelete(NULL);
  }, "RegisterTask", 4096, (void*)userID, 1, NULL, 1);

  wsBroadcastState();
}

void handleVerifyRequest(const String& name) {
  if (!sensorReady)                         { logBoth("sensor not ready", RED); statusBar("sensor not ready", RED); return; }
  if (enrollInProgress || verifyInProgress) { logBoth("busy", YELLOW);         statusBar("busy", YELLOW);         return; }

  drawHeader2(String("Hi, ") + name + ".", YELLOW);

  int storedID = preferences.getInt(("user_" + name + "_id").c_str(), -1);
  if (storedID == -1) {
    logBoth("user not found", RED);
    statusBar("user not found", RED);
    ws.broadcastTXT("user not found");           // <-- let Unity bounce the UI
    return;
  }

  logBoth(String("verifying ID ") + storedID, WHITE);

  currentOp        = OP_VERIFY;
  currentBusy      = true;
  currentUserName  = name;
  opDeadlineMs     = millis() + VERIFY_TIMEOUT_MS;
  lastResult       = LastResult{};
  verifyInProgress = true;

  xTaskCreatePinnedToCore([](void* p){
    int storedID = (int)p;

    screenClearLog();
    screenLog("Verify: touch", CYAN);
    screenLog(String("Expect ID: ") + storedID, CYAN);
    statusBar("touch to verify", CYAN);
    ws.broadcastTXT("place finger");            // <-- one prompt for Unity

    uint32_t tStart = millis();
    uint32_t tEnd   = tStart + VERIFY_TIMEOUT_MS;

    bool ok = false, wrong = false;

    // touch detection heuristics
    bool     touchDetected    = false;
    uint32_t touchStart       = 0;
    int      nonSuccessStreak = 0;

    // baseline the sensor "idle" value
    bool     baselineSet      = false;
    uint8_t  baseline         = 0xFF;
    int      baselineConfirm  = 0;

    while ((int32_t)(tEnd - millis()) > 0) {
      showCountdown("verify", tEnd - millis(), CYAN);

      uint8_t res = finger.available();   // library-specific status code

      // --- baseline learning (idle value seen a few times) ---
      if (!baselineSet) {
        if (baselineConfirm == 0) { baseline = res; baselineConfirm = 1; }
        else if (res == baseline) { baselineConfirm++; }
        else { baseline = res; baselineConfirm = 1; }
        if (baselineConfirm >= 3) baselineSet = true;
      }

      // --- success path ---
      if (res == ACK_SUCCESS) {
        int id = finger.getFingerID();
        if (id == storedID) { ok = true; break; }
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
        if (res == ACK_SUCCESS) {
          int id2 = finger.getFingerID();
          if (id2 == storedID) { ok = true; break; }
          if (id2 > 0 && id2 != storedID) {
            wrong = true;
            statusBar("wrong finger", RED);
            logBoth("verify: WRONG FINGER", RED);
            break;
          }
        }
        // If we've been touching but never got a positive match for a while, call it wrong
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
      ws.broadcastTXT("verified");                        // <-- notify Unity
      lastResult = { true, "verify", currentUserName, storedID, true,  "verify ok", millis() };
    } else if (wrong) {
      ws.broadcastTXT("wrong finger");
      lastResult = { true, "verify", currentUserName, storedID, false, "wrong finger", millis() };
    } else {
      logBoth("verify failed (timeout)", RED);
      statusBar("verify failed", RED);
      ws.broadcastTXT("verify timeout");
      lastResult = { true, "verify", currentUserName, storedID, false, "timeout", millis() };
    }

    verifyInProgress = false;
    currentBusy = false;
    currentOp = OP_IDLE;

    vTaskDelete(NULL);
  }, "VerifyTask", 4096, (void*)storedID, 1, NULL, 1);

  wsBroadcastState();
}


void handleDeleteRequest(const String& nameRaw) {
  String name = nameRaw; name.trim();
  int storedID = preferences.getInt(("user_" + name + "_id").c_str(), -1);
  if (storedID == -1) { logBoth("user not found", RED); statusBar("user not found", RED); return; }
  logBoth(String("deleting ID ") + storedID, WHITE);

  if (finger.delFinger(storedID)) {
    preferences.remove(("user_" + name + "_id").c_str());
    logBoth("sensor delete ok", GREEN); statusBar("delete ok", GREEN);
    lastResult = { true, "delete", name, storedID, true,  "sensor delete ok", millis() };
  } else {
    logBoth("sensor delete failed", RED); statusBar("delete failed", RED);
    lastResult = { true, "delete", name, storedID, false, "sensor delete failed", millis() };
  }
  wsBroadcastState();
}

// ---------- WebSocket handlers ----------
void onWsEvent(uint8_t num, WStype_t type, uint8_t * payload, size_t length) {
  switch (type) {
    case WStype_CONNECTED: {
       IPAddress ip = ws.remoteIP(num);
       Serial.printf("WS client [%u] connected: %s\n", num, ip.toString().c_str());
       String payload = makeStateJson();      // ✅ create lvalue
       ws.sendTXT(num, payload);
} break;

    case WStype_DISCONNECTED:
      Serial.printf("WS client [%u] disconnected\n", num);
      break;

    case WStype_TEXT: {
      String msg = String((char*)payload, length); msg.trim();
      Serial.printf("WS RX[%u]: %s\n", num, msg.c_str());

      if (msg.equalsIgnoreCase("ping"))      { ws.sendTXT(num, "pong"); return; }
      if (msg.equalsIgnoreCase("state"))     { String payload = makeStateJson(); ws.sendTXT(num, payload); return; }
      if (msg.startsWith("register:"))       { handleRegisterRequest(msg.substring(9)); return; }
      if (msg.startsWith("verify:"))         { handleVerifyRequest(msg.substring(7)); return; }
      if (msg.startsWith("delete:"))         { handleDeleteRequest(msg.substring(7)); return; }
      if (msg.startsWith("cont_start:"))     { contUser = msg.substring(11); contEnabled = (contUser.length()>0); wsBroadcastState(); return; }
      if (msg.equalsIgnoreCase("cont_stop")) { contEnabled = false; contUser = ""; wsBroadcastState(); return; }
      if (msg.equalsIgnoreCase("btnA"))      { btnATriggered = true; return; }
    } break;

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
  M5.Display.setRotation(1); M5.Display.setTextSize(2); M5.Display.setTextWrap(false); M5.Display.fillScreen(BLACK);
  Serial.begin(115200);
  drawHeader1("M5 Fingerprint"); drawHeader2("Starting...", YELLOW); screenClearLog(); statusBar("booting...", YELLOW);

  connectToWiFi();
  preferences.begin("users", false);

  // WebSocket
  ws.begin(); ws.onEvent(onWsEvent);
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
}

void loop() {
  //if(isFingerPrint){
    M5.update();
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
    if (M5.BtnB.isPressed()) {
      if (btnHoldStart == 0) btnHoldStart = millis();
      if (!btnClearTriggered && millis() - btnHoldStart > 5000) {
        btnClearTriggered = true;
        finger.delAllFinger();
        preferences.clear();
        preferences.putInt("next_user_id", 1);
        logBoth("All fingerprints & users cleared.", YELLOW);
        screenClearLog(); statusBar("data cleared", YELLOW);
        wsBroadcastState();
      }
    } else { btnHoldStart = 0; btnClearTriggered = false; }

    // Continuous mode: trigger verifies at a safe cadence when idle
    if (contEnabled && sensorReady && !currentBusy && !enrollInProgress && !verifyInProgress) {
      if (millis() - contLastKickMs >= CONT_MIN_GAP_MS && contUser.length() > 0) {
        contLastKickMs = millis();
        handleVerifyRequest(contUser);
      }
    }
    delay(5);
  //}
  //else{
    // continuous auth code
    // if continuous parity is lost, set isFingerPrint to 1

    // added just if else in the lopp
  //}
}
