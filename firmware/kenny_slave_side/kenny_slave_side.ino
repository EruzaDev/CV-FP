/* KENNY Slave ESP32 Side Motor Controller (Wi-Fi UDP Client)
 * Target: ESP32-WROOM-32 (Arduino-ESP32 3.x) + L298N + 2x JGB37-520 Encoders
 *
 * Role:
 *  - Connects to Master ESP32 Wi-Fi AP (KENNY-Park-AP) with static IP 192.168.4.2
 *  - Listens on UDP port 4210 for commands from Master:
 *      ARM | STOP | DISARM | P <seq> <p0> <p1> | MAXPWM <cap> | ZERO | STATUS
 *  - Drives its side's 2 motors (default Right: M1=front, M2=rear) via L298N
 *  - Auto-arms on valid P <seq> <p0> <p1> packets & resets seq on seq==1
 *  - Sends 10 Hz encoder/PWM telemetry packets ("S ...") back to 192.168.4.1:4210
 *  - Enforces an independent 350 ms watchdog + automatic stop on Wi-Fi drop
 */
#include <Arduino.h>
#include <Preferences.h>
#include <WiFi.h>
#include <WiFiUdp.h>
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
WiFiUDP udp;
IPAddress masterIp(MASTER_IP[0], MASTER_IP[1], MASTER_IP[2], MASTER_IP[3]);

int maxPwm = kenny::DEFAULT_MAX_PWM;
bool armed = false;
bool hasSeq = false;
uint32_t lastSeq = 0;
uint32_t lastCmdMs = 0;
uint32_t lastTelemetryMs = 0;
uint32_t lastReconnectAttemptMs = 0;
int curPwm0 = 0;
int curPwm1 = 0;
bool wasWifiConnected = false;
uint32_t rxCmdCount = 0;
uint32_t txTelemCount = 0;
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

void applyOutputs(int p0, int p1) {
  p0 = kenny::clampSignedPwm(p0, maxPwm);
  p1 = kenny::clampSignedPwm(p1, maxPwm);
  curPwm0 = p0;
  curPwm1 = p1;
  bool invertM1 = (SLAVE_SIDE == 'L');
  bool invertM2 = false;
  applyMotorRaw(PIN_ENA, PIN_IN1, PIN_IN2, p0, invertM1);
  applyMotorRaw(PIN_ENB, PIN_IN3, PIN_IN4, p1, invertM2);
}

void stopAndDisarm() {
  armed = false;
  hasSeq = false;
  applyOutputs(0, 0);
}

void sendTelemetry() {
  if (WiFi.status() != WL_CONNECTED) return;
  kenny::SlaveTelemetry t;
  portENTER_CRITICAL(&encMux);
  t.c0 = enc0.count;
  t.c1 = enc1.count;
  t.err0 = enc0.errors;
  t.err1 = enc1.errors;
  portEXIT_CRITICAL(&encMux);

  t.uptimeMs = millis();
  t.armed = armed;
  t.lastSeq = lastSeq;
  t.pwm0 = curPwm0;
  t.pwm1 = curPwm1;

  char pkt[128];
  if (kenny::formatTelemetryPacket(pkt, sizeof(pkt), t)) {
    udp.beginPacket(masterIp, kenny::UDP_PORT);
    udp.print(pkt);
    udp.print("\n");
    udp.endPacket();
    txTelemCount++;
  }
}

void handleCommand(char* line) {
  while (*line == ' ' || *line == '\t' || *line == '\r' || *line == '\n') line++;
  size_t len = strlen(line);
  while (len > 0 && (line[len - 1] == ' ' || line[len - 1] == '\t' ||
                     line[len - 1] == '\r' || line[len - 1] == '\n')) {
    line[--len] = '\0';
  }
  if (len == 0) return;

  if (strcmp(line, "STOP") == 0 || strcmp(line, "DISARM") == 0) {
    stopAndDisarm();
    sendTelemetry();
    Serial.println("[CLIENT] RX STOP -> motors=0/0");
    return;
  }
  if (strcmp(line, "ARM") == 0) {
    if (!armed) {
      armed = true;
      hasSeq = false;
      applyOutputs(0, 0);
    }
    lastCmdMs = millis();
    sendTelemetry();
    return;
  }
  if (strcmp(line, "STATUS") == 0) {
    sendTelemetry();
    return;
  }
  if (strcmp(line, "ZERO") == 0) {
    portENTER_CRITICAL(&encMux);
    enc0.count = 0;
    enc1.count = 0;
    enc0.errors = 0;
    enc1.errors = 0;
    portEXIT_CRITICAL(&encMux);
    sendTelemetry();
    return;
  }
  if (strncmp(line, "MAXPWM ", 7) == 0) {
    uint32_t req = 0;
    if (kenny::readUnsigned(line + 7, req)) {
      maxPwm = kenny::clampPwmCap(static_cast<int>(req));
      prefs.putInt("max_pwm", maxPwm);
      if (armed) applyOutputs(curPwm0, curPwm1);
    }
    return;
  }

  uint32_t seq = 0;
  int p0 = 0, p1 = 0;
  if (kenny::parsePwmPacket(line, seq, p0, p1)) {
    if (seq == 1) {
      hasSeq = false;
    }
    if (hasSeq && !kenny::newerSeq(seq, lastSeq)) {
      return;
    }
    armed = true;
    hasSeq = true;
    lastSeq = seq;
    lastCmdMs = millis();
    applyOutputs(p0, p1);
    sendTelemetry();
    Serial.printf("[CLIENT] RX PWM seq=%lu -> driving Right motors pwm=%d/%d (cap=%d)\n",
                  static_cast<unsigned long>(seq), curPwm0, curPwm1, maxPwm);
  }
}

void startWifi() {
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.config(
    IPAddress(SLAVE_IP[0], SLAVE_IP[1], SLAVE_IP[2], SLAVE_IP[3]),
    IPAddress(MASTER_IP[0], MASTER_IP[1], MASTER_IP[2], MASTER_IP[3]),
    IPAddress(SUBNET_MASK[0], SUBNET_MASK[1], SUBNET_MASK[2], SUBNET_MASK[3])
  );
  WiFi.begin(AP_SSID, AP_PASSWORD);
}

void setup() {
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

  prefs.begin("kenny_slave", false);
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

  startWifi();
  lastReconnectAttemptMs = millis();
  udp.begin(kenny::UDP_PORT);

  Serial.printf("KENNY SLAVE SIDE READY | Side=%c | Joining=%s | StaticIP=%u.%u.%u.%u | UDP=%u\n",
                SLAVE_SIDE, AP_SSID, SLAVE_IP[0], SLAVE_IP[1], SLAVE_IP[2], SLAVE_IP[3],
                kenny::UDP_PORT);
}

void loop() {
  const uint32_t now = millis();

  if (WiFi.status() != WL_CONNECTED) {
    wasWifiConnected = false;
    if (armed) {
      stopAndDisarm();
    }
    if (static_cast<uint32_t>(now - lastReconnectAttemptMs) >= 8000) {
      lastReconnectAttemptMs = now;
      Serial.printf("[CLIENT] Wi-Fi not connected (status=%d), retrying %s...\n",
                    static_cast<int>(WiFi.status()), AP_SSID);
      WiFi.disconnect(false);
      startWifi();
    }
    return;
  }

  if (!wasWifiConnected) {
    wasWifiConnected = true;
    udp.stop();
    udp.begin(kenny::UDP_PORT);
    Serial.printf("[CLIENT] Wi-Fi CONNECTED! IP=%s RSSI=%d dBm -> Server %s:%u\n",
                  WiFi.localIP().toString().c_str(), WiFi.RSSI(),
                  masterIp.toString().c_str(), kenny::UDP_PORT);
    sendTelemetry();
  }

  int pktSize = udp.parsePacket();
  while (pktSize > 0) {
    char buf[160];
    int n = udp.read(buf, sizeof(buf) - 1);
    if (n > 0) {
      buf[n] = '\0';
      masterIp = udp.remoteIP();
      rxCmdCount++;
      handleCommand(buf);
    }
    pktSize = udp.parsePacket();
  }

  if (armed && static_cast<uint32_t>(now - lastCmdMs) > kenny::SLAVE_WATCHDOG_MS) {
    stopAndDisarm();
    sendTelemetry();
  }

  if (static_cast<uint32_t>(now - lastTelemetryMs) >= TELEMETRY_INTERVAL_MS) {
    lastTelemetryMs = now;
    sendTelemetry();
  }

  if (static_cast<uint32_t>(now - lastDebugPrintMs) >= 2000) {
    lastDebugPrintMs = now;
    Serial.printf("[CLIENT] wifi=OK | ip=%s | rssi=%d | tx_telem=%lu | rx_cmds=%lu | armed=%d | pwm=%d/%d\n",
                  WiFi.localIP().toString().c_str(), WiFi.RSSI(),
                  static_cast<unsigned long>(txTelemCount),
                  static_cast<unsigned long>(rxCmdCount),
                  armed ? 1 : 0, curPwm0, curPwm1);
  }
}
