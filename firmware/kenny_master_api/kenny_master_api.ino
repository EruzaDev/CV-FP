/* KENNY Master ESP32 API Server + Local Side Motor Controller
 * Target: ESP32-WROOM-32 (Arduino-ESP32 3.x) + L298N + 2x JGB37-520 Encoders
 *
 * Role:
 *  - Hosts Wi-Fi Access Point (KENNY-Park-AP @ 192.168.4.1)
 *  - Exposes CORS-enabled HTTP REST API on port 80 for the phone CV parking app
 *  - Drives local side (default Left: M1=rear, M2=front) directly via L298N
 *  - Forwards opposite-side motor commands to Slave ESP32 (192.168.4.2) via Wi-Fi UDP port 4210
 *  - Receives Slave encoder/PWM telemetry over UDP and reports all 4 wheels in GET /api/status
 */
#include <Arduino.h>
#include <Preferences.h>
#include <WebServer.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <esp_system.h>
#include "config.h"
#include "kenny_protocol.h"

struct EncoderChannel {
  uint8_t pinA;
  uint8_t pinB;
  volatile int32_t count;
  volatile uint32_t errors;
  volatile uint8_t prevAB;
};

EncoderChannel enc0 = {PIN_ENC0_A, PIN_ENC0_B, 0, 0, 0};
EncoderChannel enc1 = {PIN_ENC1_A, PIN_ENC1_B, 0, 0, 0};
portMUX_TYPE encMux = portMUX_INITIALIZER_UNLOCKED;

DRAM_ATTR int8_t QDEC_TABLE[16] = {
   0, -1,  1,  0,
   1,  0,  0, -1,
  -1,  0,  0,  1,
   0,  1, -1,  0
};

void IRAM_ATTR onEncoderEdge(void* arg) {
  EncoderChannel* ch = static_cast<EncoderChannel*>(arg);
  uint8_t ab = (static_cast<uint8_t>(digitalRead(ch->pinA)) << 1) |
               static_cast<uint8_t>(digitalRead(ch->pinB));
  portENTER_CRITICAL_ISR(&encMux);
  uint8_t prev = ch->prevAB;
  if ((prev ^ ab) == 0x03) {
    ch->errors++;
  } else {
    ch->count += QDEC_TABLE[(prev << 2) | ab];
  }
  ch->prevAB = ab;
  portEXIT_CRITICAL_ISR(&encMux);
}

Preferences prefs;
WebServer server(80);
WiFiUDP udp;

kenny::ControlState controlState;
int maxPwm = kenny::DEFAULT_MAX_PWM;
int localPwm0 = 0;
int localPwm1 = 0;

IPAddress slaveIp(DEFAULT_SLAVE_IP[0], DEFAULT_SLAVE_IP[1], DEFAULT_SLAVE_IP[2], DEFAULT_SLAVE_IP[3]);
bool slaveSeen = false;
uint32_t slaveLastSeenMs = 0;
kenny::SlaveTelemetry slaveTelemetry = {};
String lastParkZone = "idle";
String lastParkCmd = "stop";
uint32_t slaveRxPkts = 0;
uint32_t lastDebugPrintMs = 0;

void applyMotorRaw(uint8_t pinEn, uint8_t pinInA, uint8_t pinInB, int pwm, bool invertDir) {
  if (pwm == 0) {
    ledcWrite(pinEn, 0);
    digitalWrite(pinInA, LOW);
    digitalWrite(pinInB, LOW);
    return;
  }
  bool forward = (pwm > 0);
  if (invertDir) forward = !forward;
  int duty = abs(pwm);
  if (duty > maxPwm) duty = maxPwm;
  if (duty > kenny::PWM_HARD_MAX) duty = kenny::PWM_HARD_MAX;

  digitalWrite(pinInA, forward ? HIGH : LOW);
  digitalWrite(pinInB, forward ? LOW : HIGH);
  ledcWrite(pinEn, static_cast<uint32_t>(duty));
}

void applyLocalOutputs(int p0, int p1) {
  p0 = kenny::clampSignedPwm(p0, maxPwm);
  p1 = kenny::clampSignedPwm(p1, maxPwm);
  localPwm0 = p0;
  localPwm1 = p1;
  bool invertM1 = (MASTER_SIDE == 'L');
  bool invertM2 = false;
  applyMotorRaw(PIN_ENA, PIN_IN1, PIN_IN2, p0, invertM1);
  applyMotorRaw(PIN_ENB, PIN_IN3, PIN_IN4, p1, invertM2);
}

void sendUdpToSlave(const char* payload) {
  udp.beginPacket(slaveIp, kenny::UDP_PORT);
  udp.print(payload);
  udp.endPacket();
}

void stopBothSides(uint32_t reason = kenny::FAULT_NONE) {
  controlState.stop(reason);
  applyLocalOutputs(0, 0);
  // Repeat STOP 3x over UDP for burst-loss resilience
  for (int i = 0; i < 3; ++i) {
    sendUdpToSlave("STOP\n");
  }
}

bool isSlaveOnline(uint32_t now) {
  return slaveSeen && (static_cast<uint32_t>(now - slaveLastSeenMs) <= kenny::SLAVE_ONLINE_TIMEOUT_MS);
}

void sendCorsHeaders() {
  server.sendHeader("Access-Control-Allow-Origin", "*");
  server.sendHeader("Access-Control-Allow-Methods", "GET, POST, OPTIONS");
  server.sendHeader("Access-Control-Allow-Headers", "Content-Type");
  server.sendHeader("Cache-Control", "no-store");
}

void sendJson(int code, const String& body) {
  sendCorsHeaders();
  server.send(code, "application/json", body);
}

void handleOptions() {
  sendCorsHeaders();
  server.send(204);
}

void handleHealth() {
  const uint32_t now = millis();
  String json = "{";
  json += "\"ok\":true,";
  json += "\"role\":\"master\",";
  json += "\"side\":\""; json += MASTER_SIDE; json += "\",";
  json += "\"armed\":"; json += controlState.armed ? "true" : "false"; json += ",";
  json += "\"slave_online\":"; json += isSlaveOnline(now) ? "true" : "false"; json += ",";
  json += "\"uptime_ms\":"; json += String(now);
  json += "}";
  sendJson(200, json);
}

void handleStatus() {
  const uint32_t now = millis();
  int32_t c0, c1;
  uint32_t e0, e1;
  portENTER_CRITICAL(&encMux);
  c0 = enc0.count;
  c1 = enc1.count;
  e0 = enc0.errors;
  e1 = enc1.errors;
  portEXIT_CRITICAL(&encMux);

  const bool slaveOnline = isSlaveOnline(now);
  const uint32_t slaveAge = slaveSeen ? static_cast<uint32_t>(now - slaveLastSeenMs) : 999999UL;

  // Map left/right blocks cleanly depending on MASTER_SIDE
  const bool masterIsLeft = (MASTER_SIDE == 'L');
  auto formatSide = [](int p0, int p1, int32_t encA, int32_t encB, uint32_t er0, uint32_t er1) {
    String s = "{";
    s += "\"m1_pwm\":"; s += String(p0);
    s += ",\"m2_pwm\":"; s += String(p1);
    s += ",\"c0\":"; s += String(encA);
    s += ",\"c1\":"; s += String(encB);
    s += ",\"err0\":"; s += String(er0);
    s += ",\"err1\":"; s += String(er1);
    s += "}";
    return s;
  };

  String localJson = formatSide(localPwm0, localPwm1, c0, c1, e0, e1);
  String slaveJson = formatSide(slaveTelemetry.pwm0, slaveTelemetry.pwm1,
                                slaveTelemetry.c0, slaveTelemetry.c1,
                                slaveTelemetry.err0, slaveTelemetry.err1);

  String json = "{";
  json += "\"ok\":true,";
  json += "\"role\":\"master\",";
  json += "\"master_side\":\""; json += MASTER_SIDE; json += "\",";
  json += "\"armed\":"; json += controlState.armed ? "true" : "false"; json += ",";
  json += "\"lease\":"; json += String(controlState.lease); json += ",";
  json += "\"faults\":"; json += String(controlState.faults); json += ",";
  json += "\"max_pwm\":"; json += String(maxPwm); json += ",";
  json += "\"uptime_ms\":"; json += String(now); json += ",";
  json += "\"slave_online\":"; json += slaveOnline ? "true" : "false"; json += ",";
  json += "\"slave_armed\":"; json += slaveTelemetry.armed ? "true" : "false"; json += ",";
  json += "\"slave_age_ms\":"; json += String(slaveAge); json += ",";
  json += "\"slave_ip\":\""; json += slaveIp.toString(); json += "\",";
  json += "\"cmd\":{\"v\":"; json += String(controlState.v, 3);
  json += ",\"w\":"; json += String(controlState.w, 3);
  json += ",\"seq\":"; json += String(controlState.sequence); json += "},";
  json += "\"left\":"; json += (masterIsLeft ? localJson : slaveJson); json += ",";
  json += "\"right\":"; json += (masterIsLeft ? slaveJson : localJson);
  json += "}";
  sendJson(200, json);
}

void handleArm() {
  const uint32_t now = millis();
  if (REQUIRE_SLAVE_ONLINE && !isSlaveOnline(now)) {
    controlState.faults |= kenny::FAULT_SLAVE_OFFLINE;
    sendJson(503, "{\"ok\":false,\"error\":\"slave_offline\"}");
    return;
  }

  uint32_t newLease = esp_random();
  if (newLease == 0) newLease = 1;
  if (!controlState.arm(newLease, now)) {
    sendJson(409, "{\"ok\":false,\"error\":\"already_armed\"}");
    return;
  }

  applyLocalOutputs(0, 0);
  char cfgBuf[32];
  snprintf(cfgBuf, sizeof(cfgBuf), "MAXPWM %d\n", maxPwm);
  for (int i = 0; i < 2; ++i) {
    sendUdpToSlave(cfgBuf);
    sendUdpToSlave("ARM\n");
  }

  String json = "{\"ok\":true,\"lease\":";
  json += String(newLease);
  json += ",\"max_pwm\":";
  json += String(maxPwm);
  json += ",\"slave_online\":";
  json += isSlaveOnline(now) ? "true" : "false";
  json += "}";
  sendJson(200, json);
}

void handleDrive() {
  const uint32_t now = millis();
  uint32_t lease = 0, seq = 0;
  float v = 0.0f, w = 0.0f;

  if (!kenny::readUnsigned(server.arg("lease").c_str(), lease) ||
      !kenny::readUnsigned(server.arg("seq").c_str(), seq) ||
      !kenny::readFloat(server.arg("v").c_str(), v) ||
      !kenny::readFloat(server.arg("w").c_str(), w)) {
    sendJson(400, "{\"ok\":false,\"error\":\"invalid_params\"}");
    return;
  }

  if (REQUIRE_SLAVE_ONLINE && !isSlaveOnline(now)) {
    stopBothSides(kenny::FAULT_SLAVE_OFFLINE);
    sendJson(503, "{\"ok\":false,\"error\":\"slave_offline\"}");
    return;
  }

  if (!controlState.drive(lease, seq, v, w, now)) {
    if (!controlState.armed) {
      applyLocalOutputs(0, 0);
      sendUdpToSlave("STOP\n");
    }
    sendJson(409, "{\"ok\":false,\"error\":\"drive_rejected\"}");
    return;
  }

  if (server.hasArg("zone")) {
    lastParkZone = server.arg("zone");
  }
  if (server.hasArg("cmd")) {
    lastParkCmd = server.arg("cmd");
  }

  int leftPwm = 0, rightPwm = 0;
  String sideSel = server.hasArg("side") ? server.arg("side") : "both";
  if (sideSel == "left") {
    leftPwm = kenny::clampSignedPwm(static_cast<int>(lroundf(controlState.v * static_cast<float>(maxPwm))), maxPwm);
    rightPwm = 0;
  } else if (sideSel == "right") {
    leftPwm = 0;
    rightPwm = kenny::clampSignedPwm(static_cast<int>(lroundf(controlState.v * static_cast<float>(maxPwm))), maxPwm);
  } else {
    kenny::mixDifferentialPwm(controlState.v, controlState.w, maxPwm, leftPwm, rightPwm);
  }

  const int localPwm = (MASTER_SIDE == 'L') ? leftPwm : rightPwm;
  const int remotePwm = (MASTER_SIDE == 'L') ? rightPwm : leftPwm;

  applyLocalOutputs(localPwm, localPwm);

  char pkt[64];
  if (kenny::formatPwmPacket(pkt, sizeof(pkt), seq, remotePwm, remotePwm)) {
    size_t len = strlen(pkt);
    if (len + 1 < sizeof(pkt)) {
      pkt[len] = '\n';
      pkt[len + 1] = '\0';
    }
    sendUdpToSlave(pkt);
  }
  Serial.printf("[SERVER] HTTP /drive side=%s v=%.2f w=%.2f -> L=%d R=%d (slave=%s)\n",
                sideSel.c_str(), controlState.v, controlState.w, leftPwm, rightPwm,
                isSlaveOnline(now) ? "YES" : "NO");

  String json = "{\"ok\":true,\"left_pwm\":";
  json += String(leftPwm);
  json += ",\"right_pwm\":";
  json += String(rightPwm);
  json += ",\"seq\":";
  json += String(seq);
  json += ",\"slave_online\":";
  json += isSlaveOnline(now) ? "true" : "false";
  json += "}";
  sendJson(200, json);
}

void handleStop() {
  stopBothSides(kenny::FAULT_NONE);
  sendJson(200, "{\"ok\":true,\"armed\":false}");
}

void handleConfig() {
  bool changed = false;
  if (server.hasArg("max_pwm")) {
    uint32_t req = 0;
    if (!kenny::readUnsigned(server.arg("max_pwm").c_str(), req)) {
      sendJson(400, "{\"ok\":false,\"error\":\"invalid_max_pwm\"}");
      return;
    }
    maxPwm = kenny::clampPwmCap(static_cast<int>(req));
    prefs.putInt("max_pwm", maxPwm);
    char buf[32];
    snprintf(buf, sizeof(buf), "MAXPWM %d\n", maxPwm);
    sendUdpToSlave(buf);
    changed = true;
  }

  if (server.hasArg("zero_encoders") && server.arg("zero_encoders") == "1") {
    portENTER_CRITICAL(&encMux);
    enc0.count = 0;
    enc1.count = 0;
    enc0.errors = 0;
    enc1.errors = 0;
    portEXIT_CRITICAL(&encMux);
    sendUdpToSlave("ZERO\n");
    changed = true;
  }

  String json = "{\"ok\":true,\"changed\":";
  json += changed ? "true" : "false";
  json += ",\"max_pwm\":";
  json += String(maxPwm);
  json += "}";
  sendJson(200, json);
}

void pollSlaveUdp() {
  int pktSize = udp.parsePacket();
  while (pktSize > 0) {
    char buf[160];
    int n = udp.read(buf, sizeof(buf) - 1);
    if (n > 0) {
      buf[n] = '\0';
      while (n > 0 && (buf[n - 1] == '\n' || buf[n - 1] == '\r')) {
        buf[--n] = '\0';
      }
      slaveIp = udp.remoteIP();
      slaveSeen = true;
      slaveLastSeenMs = millis();

      kenny::SlaveTelemetry parsed;
      if (kenny::parseTelemetryPacket(buf, parsed)) {
        slaveTelemetry = parsed;
        slaveRxPkts++;
      }
    }
    pktSize = udp.parsePacket();
  }
}

void setup() {
  // Safe motor pin initialization before anything else
  pinMode(PIN_IN1, OUTPUT);
  pinMode(PIN_IN2, OUTPUT);
  pinMode(PIN_IN3, OUTPUT);
  pinMode(PIN_IN4, OUTPUT);
  digitalWrite(PIN_IN1, LOW);
  digitalWrite(PIN_IN2, LOW);
  digitalWrite(PIN_IN3, LOW);
  digitalWrite(PIN_IN4, LOW);

  ledcAttach(PIN_ENA, PWM_FREQ_HZ, PWM_RES_BITS);
  ledcAttach(PIN_ENB, PWM_FREQ_HZ, PWM_RES_BITS);
  ledcWrite(PIN_ENA, 0);
  ledcWrite(PIN_ENB, 0);

  prefs.begin("kenny_master", false);
  maxPwm = kenny::clampPwmCap(prefs.getInt("max_pwm", kenny::DEFAULT_MAX_PWM));

  pinMode(PIN_ENC0_A, INPUT);
  pinMode(PIN_ENC0_B, INPUT);
  pinMode(PIN_ENC1_A, INPUT);
  pinMode(PIN_ENC1_B, INPUT);

  enc0.prevAB = (static_cast<uint8_t>(digitalRead(PIN_ENC0_A)) << 1) |
                static_cast<uint8_t>(digitalRead(PIN_ENC0_B));
  enc1.prevAB = (static_cast<uint8_t>(digitalRead(PIN_ENC1_A)) << 1) |
                static_cast<uint8_t>(digitalRead(PIN_ENC1_B));

  attachInterruptArg(digitalPinToInterrupt(PIN_ENC0_A), onEncoderEdge, &enc0, CHANGE);
  attachInterruptArg(digitalPinToInterrupt(PIN_ENC0_B), onEncoderEdge, &enc0, CHANGE);
  attachInterruptArg(digitalPinToInterrupt(PIN_ENC1_A), onEncoderEdge, &enc1, CHANGE);
  attachInterruptArg(digitalPinToInterrupt(PIN_ENC1_B), onEncoderEdge, &enc1, CHANGE);

  Serial.begin(115200);
  delay(50);

  WiFi.mode(WIFI_AP);
  WiFi.softAPConfig(
    IPAddress(AP_IP[0], AP_IP[1], AP_IP[2], AP_IP[3]),
    IPAddress(AP_GATEWAY[0], AP_GATEWAY[1], AP_GATEWAY[2], AP_GATEWAY[3]),
    IPAddress(AP_SUBNET[0], AP_SUBNET[1], AP_SUBNET[2], AP_SUBNET[3])
  );
  WiFi.softAP(AP_SSID, AP_PASSWORD);

  udp.begin(kenny::UDP_PORT);

  server.on("/api/health", HTTP_GET, handleHealth);
  server.on("/api/status", HTTP_GET, handleStatus);
  server.on("/api/arm", HTTP_POST, handleArm);
  server.on("/api/drive", HTTP_POST, handleDrive);
  server.on("/api/park", HTTP_POST, handleDrive);
  server.on("/api/stop", HTTP_POST, handleStop);
  server.on("/api/config", HTTP_POST, handleConfig);

  server.on("/api/health", HTTP_OPTIONS, handleOptions);
  server.on("/api/status", HTTP_OPTIONS, handleOptions);
  server.on("/api/arm", HTTP_OPTIONS, handleOptions);
  server.on("/api/drive", HTTP_OPTIONS, handleOptions);
  server.on("/api/park", HTTP_OPTIONS, handleOptions);
  server.on("/api/stop", HTTP_OPTIONS, handleOptions);
  server.on("/api/config", HTTP_OPTIONS, handleOptions);
  server.onNotFound([]() {
    if (server.method() == HTTP_OPTIONS) {
      handleOptions();
    } else {
      sendJson(404, "{\"ok\":false,\"error\":\"not_found\"}");
    }
  });
  server.begin();

  Serial.printf("KENNY MASTER API READY | Side=%c | AP=%s | IP=%s | UDP=%u | MaxPWM=%d\n",
                MASTER_SIDE, AP_SSID, WiFi.softAPIP().toString().c_str(),
                kenny::UDP_PORT, maxPwm);
}

void loop() {
  server.handleClient();
  pollSlaveUdp();

  const uint32_t now = millis();
  if (controlState.tick(now)) {
    applyLocalOutputs(0, 0);
    for (int i = 0; i < 3; ++i) {
      sendUdpToSlave("STOP\n");
    }
  }

  // Serial command: send "PING" to probe Slave ESP32 over UDP
  if (Serial.available()) {
    String cmd = Serial.readStringUntil('\n');
    cmd.trim();
    if (cmd.equalsIgnoreCase("PING")) {
      sendUdpToSlave("STATUS\n");
      Serial.printf("[SERVER] Sent UDP STATUS ping to %s:%u\n", slaveIp.toString().c_str(), kenny::UDP_PORT);
    } else if (cmd.equalsIgnoreCase("TESTRIGHT")) {
      Serial.printf("[SERVER] Sending Right-motor test PWM=180 to %s:%u\n", slaveIp.toString().c_str(), kenny::UDP_PORT);
      sendUdpToSlave("MAXPWM 200\n");
      sendUdpToSlave("ARM\n");
      sendUdpToSlave("P 1 180 180\n");
    } else if (cmd.equalsIgnoreCase("STOPRIGHT")) {
      sendUdpToSlave("STOP\n");
      Serial.println("[SERVER] Sent STOP to Slave");
    }
  }

  if (static_cast<uint32_t>(now - lastDebugPrintMs) >= 2000) {
    lastDebugPrintMs = now;
    const bool online = isSlaveOnline(now);
    const uint32_t age = slaveSeen ? static_cast<uint32_t>(now - slaveLastSeenMs) : 999999UL;
    Serial.printf("[SERVER] ap_clients=%u | slave_online=%s | slave_ip=%s | age_ms=%lu | rx_telem=%lu | slave_pwm=%d/%d | armed=%d\n",
                  WiFi.softAPgetStationNum(),
                  online ? "YES" : "NO",
                  slaveIp.toString().c_str(),
                  static_cast<unsigned long>(age),
                  static_cast<unsigned long>(slaveRxPkts),
                  slaveTelemetry.pwm0, slaveTelemetry.pwm1,
                  controlState.armed ? 1 : 0);
  }
}
