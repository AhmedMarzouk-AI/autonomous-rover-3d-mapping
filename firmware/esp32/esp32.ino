#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <LittleFS.h>
#include <WebSocketsServer.h>

// Configuration
static const char*    AP_SSID   = "AI-Rover-3D";
static const char*    AP_PASS   = "rover1234";
static const char*    STA_SSID  = "";
static const char*    STA_PASS  = "";
static const uint16_t HTTP_PORT = 80;
static const uint16_t WS_PORT   = 81;

#define PIN_UART_RX2         16
#define PIN_UART_TX2         19
#define UART_BAUD            9600UL

#define PIN_L298_ENA         14
#define PIN_L298_IN1         27
#define PIN_L298_IN2         26
#define PIN_L298_IN3         25
#define PIN_L298_IN4         33
#define PIN_L298_ENB         32

#define INVERT_LEFT_MOTORS   false
#define INVERT_RIGHT_MOTORS  false
#define LEFT_MOTOR_TRIM      1.00f
#define RIGHT_MOTOR_TRIM     1.00f
#define VIRTUAL_POT_MAX      180
#define ESTOP_OBSTACLE_CM    15.0f
#define MOVE_WATCHDOG_MS     2500UL
#define RAMP_INTERVAL_MS     12UL
#define RAMP_STEP_PWM        35
#define ACTIVE_BRAKE_MS      80UL

enum EstopCode : uint8_t {
  ESTOP_NONE = 0, ESTOP_IR_LEFT, ESTOP_IR_RIGHT, ESTOP_IR_BOTH,
  ESTOP_FRONT_OBSTACLE, ESTOP_REAR_OBSTACLE, ESTOP_WATCHDOG
};

// State
static WebServer        server(HTTP_PORT);
static WebSocketsServer ws(WS_PORT);

static bool          fsReady       = false;
static bool          safetyEnabled = true;

static int           curTheta      = 90;
static float         curFront      = 300.0f;
static float         curRear       = 300.0f;
static int           curIrL        = 0;
static int           curIrR        = 0;
static unsigned long lastUartRxMs  = 0;
static EstopCode     pendingEstop  = ESTOP_NONE;

static int           targetL       = 0, targetR      = 0;
static int           curL          = 0, curR         = 0;
static unsigned long lastRampMs    = 0;
static unsigned long lastCmdMs     = 0;
static unsigned long cmdStopAtMs   = 0;
static unsigned long brakeUntilMs  = 0;
static char          uartBuf[80];
static size_t        uartLen       = 0;

// JSON helpers
static int jsonValPos(const String& s, const char* key) {
  int p = s.indexOf(String("\"") + key + "\""); if (p < 0) return -1;
  int c = s.indexOf(':', p); if (c < 0) return -1;
  int i = c + 1; while (i < (int)s.length() && s[i] == ' ') i++;
  return i < (int)s.length() ? i : -1;
}

static String jsonGetString(const String& s, const char* key) {
  int i = jsonValPos(s, key); if (i < 0 || s[i] != '"') return "";
  int q2 = s.indexOf('"', i + 1);
  return q2 > i ? s.substring(i + 1, q2) : "";
}

static long jsonGetLong(const String& s, const char* key, long defVal = 0) {
  int i = jsonValPos(s, key); if (i < 0) return defVal;
  if (s[i] == '"') i++;
  return s.substring(i).toInt();
}

static bool jsonGetBool(const String& s, const char* key, bool defVal = false) {
  int i = jsonValPos(s, key); if (i < 0) return defVal;
  if (s.startsWith("true", i)  || s[i] == '1') return true;
  if (s.startsWith("false", i) || s[i] == '0') return false;
  return defVal;
}

// Motor control
static void writeMotorsRaw(int lPwm, int rPwm) {
  int l = constrain((int)(lPwm * LEFT_MOTOR_TRIM),  -VIRTUAL_POT_MAX, VIRTUAL_POT_MAX);
  int r = constrain((int)(rPwm * RIGHT_MOTOR_TRIM), -VIRTUAL_POT_MAX, VIRTUAL_POT_MAX);
  if (INVERT_LEFT_MOTORS)  l = -l;
  if (INVERT_RIGHT_MOTORS) r = -r;

  if      (l > 0) { digitalWrite(PIN_L298_IN1, HIGH); digitalWrite(PIN_L298_IN2, LOW);  analogWrite(PIN_L298_ENA, l); }
  else if (l < 0) { digitalWrite(PIN_L298_IN1, LOW);  digitalWrite(PIN_L298_IN2, HIGH); analogWrite(PIN_L298_ENA, -l); }
  else            { digitalWrite(PIN_L298_IN1, LOW);  digitalWrite(PIN_L298_IN2, LOW);  analogWrite(PIN_L298_ENA, 0); }

  if      (r > 0) { digitalWrite(PIN_L298_IN3, HIGH); digitalWrite(PIN_L298_IN4, LOW);  analogWrite(PIN_L298_ENB, r); }
  else if (r < 0) { digitalWrite(PIN_L298_IN3, LOW);  digitalWrite(PIN_L298_IN4, HIGH); analogWrite(PIN_L298_ENB, -r); }
  else            { digitalWrite(PIN_L298_IN3, LOW);  digitalWrite(PIN_L298_IN4, LOW);  analogWrite(PIN_L298_ENB, 0); }
}

static void stopMotors() {
  targetL = targetR = curL = curR = 0;
  cmdStopAtMs = brakeUntilMs = 0;
  digitalWrite(PIN_L298_IN1, LOW); digitalWrite(PIN_L298_IN2, LOW);
  digitalWrite(PIN_L298_IN3, LOW); digitalWrite(PIN_L298_IN4, LOW);
  analogWrite(PIN_L298_ENA, 0);
  analogWrite(PIN_L298_ENB, 0);
}

static void broadcastTelemetry();

static void fastBrakeNow(EstopCode code) {
  targetL = targetR = curL = curR = 0;
  cmdStopAtMs = 0;
  digitalWrite(PIN_L298_IN1, LOW); digitalWrite(PIN_L298_IN2, LOW);
  digitalWrite(PIN_L298_IN3, LOW); digitalWrite(PIN_L298_IN4, LOW);
  analogWrite(PIN_L298_ENA, 255);
  analogWrite(PIN_L298_ENB, 255);
  brakeUntilMs = millis() + ACTIVE_BRAKE_MS;
  pendingEstop = code;
}

static bool isSafeToDrive(int l, int r, EstopCode& outCode) {
  outCode = ESTOP_NONE;
  if (!safetyEnabled) return true;

  bool movingFwd = (l + r > 20);
  bool movingBwd = (l + r < -20);

  if (movingFwd) {
    if (curIrL && curIrR) { outCode = ESTOP_IR_BOTH;  return false; }
    if (curIrL)           { outCode = ESTOP_IR_LEFT;  return false; }
    if (curIrR)           { outCode = ESTOP_IR_RIGHT; return false; }
    if (curTheta >= 60 && curTheta <= 120 && curFront < ESTOP_OBSTACLE_CM) {
      outCode = ESTOP_FRONT_OBSTACLE;
      return false;
    }
  }
  if (movingBwd && curRear < ESTOP_OBSTACLE_CM) {
    outCode = ESTOP_REAR_OBSTACLE;
    return false;
  }
  return true;
}

static void setDriveTarget(int l, int r, unsigned long durMs) {
  l = constrain(l, -VIRTUAL_POT_MAX, VIRTUAL_POT_MAX);
  r = constrain(r, -VIRTUAL_POT_MAX, VIRTUAL_POT_MAX);

  EstopCode code = ESTOP_NONE;
  if (!isSafeToDrive(l, r, code)) {
    fastBrakeNow(code);
    broadcastTelemetry();
    return;
  }

  brakeUntilMs = 0;
  targetL = l;
  targetR = r;
  lastCmdMs = millis();
  cmdStopAtMs = durMs ? (lastCmdMs + durMs) : 0;
}

static void checkLiveSafety() {
  if (targetL == 0 && targetR == 0 && curL == 0 && curR == 0) return;
  EstopCode code = ESTOP_NONE;
  if (!isSafeToDrive(targetL ? targetL : curL, targetR ? targetR : curR, code)) fastBrakeNow(code);
}

static void updateMotorsLoop() {
  unsigned long now = millis();

  if (brakeUntilMs && (long)(now - brakeUntilMs) >= 0) {
    brakeUntilMs = 0;
    analogWrite(PIN_L298_ENA, 0);
    analogWrite(PIN_L298_ENB, 0);
  }
  if (cmdStopAtMs && (long)(now - cmdStopAtMs) >= 0) {
    stopMotors();
    return;
  }
  if ((targetL || targetR) && (now - lastCmdMs > MOVE_WATCHDOG_MS)) {
    stopMotors();
    pendingEstop = ESTOP_WATCHDOG;
    broadcastTelemetry();
    return;
  }

  if (!brakeUntilMs && (now - lastRampMs >= RAMP_INTERVAL_MS)) {
    lastRampMs = now;
    if (curL != targetL || curR != targetR) {
      if      (curL < targetL) curL = min(curL + RAMP_STEP_PWM, targetL);
      else if (curL > targetL) curL = max(curL - RAMP_STEP_PWM, targetL);
      if      (curR < targetR) curR = min(curR + RAMP_STEP_PWM, targetR);
      else if (curR > targetR) curR = max(curR - RAMP_STEP_PWM, targetR);
      writeMotorsRaw(curL, curR);
    }
  }
}

// Telemetry
static void broadcastTelemetry() {
  if (ws.connectedClients() == 0) return;
  char buf[192];
  snprintf(buf, sizeof(buf),
           "{\"type\":\"scan\",\"theta\":%d,\"phi\":0,\"r_front\":%.1f,\"r_rear\":%.1f,"
           "\"ir_l\":%d,\"ir_r\":%d,\"v_max\":%d,\"estop\":%d}",
           curTheta, curFront, curRear, curIrL, curIrR, VIRTUAL_POT_MAX, (int)pendingEstop);
  ws.broadcastTXT(buf);
  if (pendingEstop != ESTOP_NONE) pendingEstop = ESTOP_NONE;
}

// UART receiver
static void parseUartLine(const char* line) {
  if (line[0] == 'I' && line[1] == ':') {
    int l = 0, r = 0;
    if (sscanf(line + 2, "%d,%d", &l, &r) == 2) {
      curIrL = l ? 1 : 0; curIrR = r ? 1 : 0;
      lastUartRxMs = millis();
      checkLiveSafety();
      broadcastTelemetry();
    }
  } else if (line[0] == 'D' && line[1] == ':') {
    int th = 90, l = 0, r = 0; float rf = 300.0f, rr = 300.0f;
    if (sscanf(line + 2, "%d,%f,%f,%d,%d", &th, &rf, &rr, &l, &r) == 5) {
      curTheta = th; curFront = rf; curRear = rr; curIrL = l ? 1 : 0; curIrR = r ? 1 : 0;
      lastUartRxMs = millis();
      checkLiveSafety();
      broadcastTelemetry();
    }
  } else if (strcmp(line, "DONE") == 0) {
    lastUartRxMs = millis();
    ws.broadcastTXT("{\"type\":\"scan_complete\"}");
  }
}

static void readArduinoUART() {
  while (Serial2.available()) {
    char c = (char)Serial2.read();
    if (c == '\n') {
      uartBuf[uartLen] = '\0';
      parseUartLine(uartBuf);
      uartLen = 0;
    } else if (c != '\r') {
      uartLen = (uartLen < sizeof(uartBuf) - 1) ? (uartBuf[uartLen] = c, uartLen + 1) : 0;
    }
  }
}

// WebSocket handler
static void onWsEvent(uint8_t num, WStype_t type, uint8_t* payload, size_t len) {
  if (type == WStype_CONNECTED) { broadcastTelemetry(); return; }
  if (type == WStype_DISCONNECTED) { if (ws.connectedClients() == 0) stopMotors(); return; }
  if (type != WStype_TEXT) return;

  String msg; msg.reserve(len + 1);
  for (size_t i = 0; i < len; i++) msg += (char)payload[i];
  String cmd = jsonGetString(msg, "cmd"); cmd.toUpperCase();

  if (cmd == "PING") {
    char resp[48];
    snprintf(resp, sizeof(resp), "{\"type\":\"pong\",\"ts\":%ld}", jsonGetLong(msg, "ts", 0));
    ws.sendTXT(num, resp);
  } else if (cmd == "STOP") {
    stopMotors();
  } else if (cmd == "MOVE") {
    String dir = jsonGetString(msg, "dir"); dir.toUpperCase();
    int spd = (int)constrain(jsonGetLong(msg, "spd", 150), 0L, 255L);
    unsigned long dur = (unsigned long)max(0L, jsonGetLong(msg, "dur", 0));
    if      (dir == "F") setDriveTarget(spd, spd, dur);
    else if (dir == "B") setDriveTarget(-spd, -spd, dur);
    else if (dir == "L") setDriveTarget(-spd, spd, dur);
    else if (dir == "R") setDriveTarget(spd, -spd, dur);
    else                 stopMotors();
  } else if (cmd == "DIFF") {
    int l = (int)constrain(jsonGetLong(msg, "l_spd", 0), -255L, 255L);
    int r = (int)constrain(jsonGetLong(msg, "r_spd", 0), -255L, 255L);
    unsigned long dur = (unsigned long)max(0L, jsonGetLong(msg, "dur", 0));
    if (!l && !r) stopMotors(); else setDriveTarget(l, r, dur);
  } else if (cmd == "SAFETY") {
    safetyEnabled = jsonGetBool(msg, "enabled", true);
  } else if (cmd == "SCAN_3D") {
    stopMotors();
    Serial2.write('S');
  } else if (cmd == "HOME_TURRET") {
    Serial2.write('H');
  }
}

// HTTP server
static bool serveFs(String path) {
  if (!fsReady) return false;
  if (path.endsWith("/")) path += "index.html";
  String gz = path + ".gz";
  bool useGz = LittleFS.exists(gz);
  String tgt = useGz ? gz : path;
  if (!LittleFS.exists(tgt)) return false;

  File f = LittleFS.open(tgt, "r");
  if (!f) return false;
  const char* mime = path.endsWith(".html") ? "text/html; charset=utf-8"
                   : path.endsWith(".css")  ? "text/css; charset=utf-8"
                   : path.endsWith(".js")   ? "application/javascript; charset=utf-8"
                   : path.endsWith(".json") ? "application/json; charset=utf-8"
                   : "application/octet-stream";
  server.sendHeader("Access-Control-Allow-Origin", "*");
  server.sendHeader("Cache-Control", path.startsWith("/vendor/") ? "public, max-age=86400" : "no-cache");
  if (useGz) {
    server.sendHeader("Content-Encoding", "gzip");
    server.setContentLength(f.size());
    server.send(200, mime, "");
    WiFiClient cli = server.client();
    uint8_t buf[1024];
    while (f.available()) {
      size_t n = f.read(buf, sizeof(buf));
      if (n) cli.write(buf, n);
      readArduinoUART();
      ws.loop();
      updateMotorsLoop();
      yield();
    }
  } else {
    server.streamFile(f, mime);
  }
  f.close();
  return true;
}

// Setup and loop
void setup() {
  const uint8_t mPins[6] = { PIN_L298_ENA, PIN_L298_IN1, PIN_L298_IN2, PIN_L298_IN3, PIN_L298_IN4, PIN_L298_ENB };
  for (uint8_t p : mPins) pinMode(p, OUTPUT);
  stopMotors();

  Serial.begin(115200);
  Serial2.begin(UART_BAUD, SERIAL_8N1, PIN_UART_RX2, PIN_UART_TX2);

  if (LittleFS.begin(true)) fsReady = LittleFS.exists("/index.html");

  WiFi.setSleep(false);
  if (strlen(STA_SSID)) { WiFi.mode(WIFI_AP_STA); WiFi.begin(STA_SSID, STA_PASS); }
  else                  { WiFi.mode(WIFI_AP); }
  WiFi.softAP(AP_SSID, AP_PASS);

  server.on("/api/status", HTTP_GET, []() {
    bool uartOk = (lastUartRxMs > 0 && (millis() - lastUartRxMs) < 2500UL);
    char j[180];
    snprintf(j, sizeof(j),
             "{\"ap_ip\":\"%s\",\"ws_port\":%u,\"littlefs\":%s,\"uart_ok\":%s,\"theta\":%d,\"r_front\":%.1f,\"r_rear\":%.1f,\"v_max\":%d}",
             WiFi.softAPIP().toString().c_str(), WS_PORT, fsReady ? "true" : "false", uartOk ? "true" : "false",
             curTheta, curFront, curRear, VIRTUAL_POT_MAX);
    server.sendHeader("Access-Control-Allow-Origin", "*");
    server.send(200, "application/json", j);
  });
  server.onNotFound([]() {
    if (!serveFs(server.uri()))
      server.send(200, "text/html", "<h3>AI-Rover-3D Online</h3><p>Upload <code>esp32/data/</code> to LittleFS.</p>");
  });
  server.begin();

  ws.begin();
  ws.onEvent(onWsEvent);

  Serial.printf("[ROVER] AP '%s' -> http://%s | WS :%u | FS:%s\n",
                AP_SSID, WiFi.softAPIP().toString().c_str(), WS_PORT, fsReady ? "OK" : "MISSING");
}

void loop() {
  readArduinoUART();
  ws.loop();
  server.handleClient();
  updateMotorsLoop();
}
