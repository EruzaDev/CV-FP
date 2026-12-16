#pragma once
#include <cerrno>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace kenny {

constexpr uint32_t WATCHDOG_MS = 300;
constexpr uint32_t SLAVE_WATCHDOG_MS = 350;
constexpr uint32_t SLAVE_ONLINE_TIMEOUT_MS = 1000;
constexpr uint16_t UDP_PORT = 4210;

constexpr int PWM_MIN_CAP = 60;
constexpr int PWM_HARD_MAX = 255;
constexpr int DEFAULT_MAX_PWM = 140;

enum Fault : uint32_t {
  FAULT_NONE = 0,
  FAULT_WATCHDOG = 1U << 0,
  FAULT_BAD_COMMAND = 1U << 1,
  FAULT_SLAVE_OFFLINE = 1U << 2,
};

inline int clampPwmCap(int req) {
  if (req < PWM_MIN_CAP) return PWM_MIN_CAP;
  if (req > PWM_HARD_MAX) return PWM_HARD_MAX;
  return req;
}

inline int clampSignedPwm(int pwm, int maxPwm) {
  const int cap = clampPwmCap(maxPwm);
  if (pwm > cap) return cap;
  if (pwm < -cap) return -cap;
  return pwm;
}

inline bool readUnsigned(const char* text, uint32_t& value) {
  if (!text || *text < '0' || *text > '9') return false;
  errno = 0;
  char* end = nullptr;
  unsigned long long parsed = std::strtoull(text, &end, 10);
  if (errno || !end || *end != '\0' || parsed > UINT32_MAX) return false;
  value = static_cast<uint32_t>(parsed);
  return true;
}

inline bool readFloat(const char* text, float& value) {
  if (!text || *text == '\0') return false;
  errno = 0;
  char* end = nullptr;
  float parsed = std::strtof(text, &end);
  if (end == text || !end || *end != '\0' || errno || !std::isfinite(parsed)) {
    return false;
  }
  value = parsed;
  return true;
}

inline bool newerSeq(uint32_t value, uint32_t previous) {
  uint32_t delta = value - previous;
  return delta != 0U && delta < 0x80000000UL;
}

// Curvature-preserving differential drive mixer.
// vNorm in [-1, 1] (positive = forward)
// wNorm in [-1, 1] (positive = CCW / turn left: right faster than left)
inline void mixDifferentialPwm(float vNorm, float wNorm, int maxPwm,
                               int& leftPwm, int& rightPwm) {
  if (!std::isfinite(vNorm) || !std::isfinite(wNorm)) {
    leftPwm = 0;
    rightPwm = 0;
    return;
  }
  const int cap = clampPwmCap(maxPwm);
  float left = vNorm - wNorm;
  float right = vNorm + wNorm;
  const float peak = std::fmax(std::fabs(left), std::fabs(right));
  if (peak > 1.0f) {
    left /= peak;
    right /= peak;
  }
  leftPwm = clampSignedPwm(static_cast<int>(std::lround(left * static_cast<float>(cap))), cap);
  rightPwm = clampSignedPwm(static_cast<int>(std::lround(right * static_cast<float>(cap))), cap);
}

struct ControlState {
  bool armed = false;
  bool hasSequence = false;
  uint32_t lease = 0;
  uint32_t sequence = 0;
  uint32_t lastCommandMs = 0;
  uint32_t faults = FAULT_NONE;
  float v = 0.0f;
  float w = 0.0f;

  void stop(uint32_t reason = FAULT_NONE) {
    armed = false;
    hasSequence = false;
    lease = 0;
    v = 0.0f;
    w = 0.0f;
    faults |= reason;
  }

  bool tick(uint32_t now) {
    if (armed && static_cast<uint32_t>(now - lastCommandMs) >= WATCHDOG_MS) {
      stop(FAULT_WATCHDOG);
      return true;
    }
    return false;
  }

  bool arm(uint32_t newLease, uint32_t now) {
    tick(now);
    if (armed || newLease == 0U) return false;
    armed = true;
    hasSequence = false;
    lease = newLease;
    sequence = 0;
    lastCommandMs = now;
    faults = FAULT_NONE;
    v = 0.0f;
    w = 0.0f;
    return true;
  }

  bool drive(uint32_t cmdLease, uint32_t seq, float vNorm, float wNorm, uint32_t now) {
    tick(now);
    if (!armed || cmdLease == 0U || cmdLease != lease) return false;
    if (!std::isfinite(vNorm) || !std::isfinite(wNorm) ||
        std::fabs(vNorm) > 1.001f || std::fabs(wNorm) > 1.001f) {
      stop(FAULT_BAD_COMMAND);
      return false;
    }
    if (hasSequence && !newerSeq(seq, sequence)) {
      return false;
    }
    if (vNorm > 1.0f) vNorm = 1.0f;
    if (vNorm < -1.0f) vNorm = -1.0f;
    if (wNorm > 1.0f) wNorm = 1.0f;
    if (wNorm < -1.0f) wNorm = -1.0f;
    hasSequence = true;
    sequence = seq;
    lastCommandMs = now;
    v = vNorm;
    w = wNorm;
    return true;
  }
};

struct SlaveTelemetry {
  uint32_t uptimeMs = 0;
  bool armed = false;
  uint32_t lastSeq = 0;
  int32_t c0 = 0;
  int32_t c1 = 0;
  uint32_t err0 = 0;
  uint32_t err1 = 0;
  int pwm0 = 0;
  int pwm1 = 0;
};

inline bool formatPwmPacket(char* out, size_t cap, uint32_t seq, int p0, int p1) {
  if (!out || cap == 0) return false;
  int n = std::snprintf(out, cap, "P %lu %d %d",
                        static_cast<unsigned long>(seq), p0, p1);
  return n > 0 && static_cast<size_t>(n) < cap;
}

inline bool parsePwmPacket(const char* line, uint32_t& seq, int& p0, int& p1) {
  if (!line || line[0] != 'P' || line[1] != ' ') return false;
  unsigned long parsedSeq = 0;
  int parsed0 = 0;
  int parsed1 = 0;
  char trailing = '\0';
  if (std::sscanf(line + 2, "%lu %d %d %c", &parsedSeq, &parsed0, &parsed1, &trailing) != 3) {
    return false;
  }
  if (parsedSeq > UINT32_MAX) return false;
  seq = static_cast<uint32_t>(parsedSeq);
  p0 = parsed0;
  p1 = parsed1;
  return true;
}

inline bool formatTelemetryPacket(char* out, size_t cap, const SlaveTelemetry& t) {
  if (!out || cap == 0) return false;
  int n = std::snprintf(out, cap, "S %lu %d %lu %ld %ld %lu %lu %d %d",
                        static_cast<unsigned long>(t.uptimeMs),
                        t.armed ? 1 : 0,
                        static_cast<unsigned long>(t.lastSeq),
                        static_cast<long>(t.c0),
                        static_cast<long>(t.c1),
                        static_cast<unsigned long>(t.err0),
                        static_cast<unsigned long>(t.err1),
                        t.pwm0,
                        t.pwm1);
  return n > 0 && static_cast<size_t>(n) < cap;
}

inline bool parseTelemetryPacket(const char* line, SlaveTelemetry& t) {
  if (!line || line[0] != 'S' || line[1] != ' ') return false;
  unsigned long up = 0, seq = 0, e0 = 0, e1 = 0;
  long c0 = 0, c1 = 0;
  int armedInt = 0, p0 = 0, p1 = 0;
  char trailing = '\0';
  int count = std::sscanf(line + 2, "%lu %d %lu %ld %ld %lu %lu %d %d %c",
                          &up, &armedInt, &seq, &c0, &c1, &e0, &e1, &p0, &p1, &trailing);
  if (count != 9) return false;
  t.uptimeMs = static_cast<uint32_t>(up);
  t.armed = (armedInt != 0);
  t.lastSeq = static_cast<uint32_t>(seq);
  t.c0 = static_cast<int32_t>(c0);
  t.c1 = static_cast<int32_t>(c1);
  t.err0 = static_cast<uint32_t>(e0);
  t.err1 = static_cast<uint32_t>(e1);
  t.pwm0 = p0;
  t.pwm1 = p1;
  return true;
}

}  // namespace kenny
