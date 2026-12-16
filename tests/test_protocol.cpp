#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include "../firmware/common/kenny_protocol.h"

static void testDifferentialMixing() {
  int l = 0, r = 0;

  // Straight forward
  kenny::mixDifferentialPwm(0.5f, 0.0f, 140, l, r);
  assert(l == 70 && r == 70);

  // Spin left in place (+w -> right positive, left negative)
  kenny::mixDifferentialPwm(0.0f, 1.0f, 140, l, r);
  assert(l == -140 && r == 140);

  // Curvature-preserving saturation: v=0.8, w=0.6 -> raw (-0.2? no: l=0.2, r=1.4 -> scaled by 1.4)
  kenny::mixDifferentialPwm(0.8f, 0.6f, 140, l, r);
  assert(r == 140);
  assert(l == 20);  // 0.2 / 1.4 * 140 = 20

  // NaN / Inf safety
  kenny::mixDifferentialPwm(std::numeric_limits<float>::quiet_NaN(), 0.2f, 140, l, r);
  assert(l == 0 && r == 0);
  kenny::mixDifferentialPwm(0.5f, std::numeric_limits<float>::infinity(), 140, l, r);
  assert(l == 0 && r == 0);

  // Clamp PWM cap boundaries
  assert(kenny::clampPwmCap(10) == kenny::PWM_MIN_CAP);
  assert(kenny::clampPwmCap(999) == kenny::PWM_HARD_MAX);
}

static void testControlStateAndWatchdog() {
  kenny::ControlState st;

  // Reject arm with zero lease
  assert(!st.arm(0, 1000));
  assert(!st.armed);

  // Valid arm
  assert(st.arm(4242, 1000));
  assert(st.armed && st.lease == 4242 && st.faults == kenny::FAULT_NONE);

  // Reject second arm while armed
  assert(!st.arm(9999, 1050));

  // Reject wrong lease
  assert(!st.drive(1111, 1, 0.4f, 0.0f, 1050));
  assert(st.armed);

  // Accept valid drive
  assert(st.drive(4242, 1, 0.5f, -0.25f, 1100));
  assert(std::fabs(st.v - 0.5f) < 1e-5f);
  assert(std::fabs(st.w + 0.25f) < 1e-5f);

  // Reject replay / older sequence
  assert(!st.drive(4242, 1, 0.1f, 0.0f, 1120));
  assert(!st.drive(4242, 0, 0.1f, 0.0f, 1130));

  // Accept uint32 wraparound sequence (advance via fresh arm starting near UINT32_MAX)
  st.stop();
  assert(st.arm(4243, 1150));
  assert(st.drive(4243, 0xFFFFFFFEU, 0.2f, 0.0f, 1200));
  assert(st.drive(4243, 0xFFFFFFFFU, 0.2f, 0.0f, 1250));
  assert(st.drive(4243, 0U, 0.2f, 0.0f, 1300));
  assert(st.drive(4243, 1U, 0.2f, 0.0f, 1350));

  // Watchdog expiry after >= 300ms
  assert(!st.tick(1649));
  assert(st.armed);
  assert(st.tick(1650));
  assert(!st.armed);
  assert((st.faults & kenny::FAULT_WATCHDOG) != 0U);

  // Re-arm and verify NaN/out-of-range disarms with BAD_COMMAND
  assert(st.arm(777, 2000));
  assert(!st.drive(777, 1, 2.5f, 0.0f, 2050));
  assert(!st.armed);
  assert((st.faults & kenny::FAULT_BAD_COMMAND) != 0U);
}

static void testUdpPacketCodec() {
  char buf[128];

  // PWM packet round-trip
  assert(kenny::formatPwmPacket(buf, sizeof(buf), 12345U, -110, 125));
  assert(std::strcmp(buf, "P 12345 -110 125") == 0);
  uint32_t seq = 0;
  int p0 = 0, p1 = 0;
  assert(kenny::parsePwmPacket(buf, seq, p0, p1));
  assert(seq == 12345U && p0 == -110 && p1 == 125);
  assert(!kenny::parsePwmPacket("P 10 20", seq, p0, p1));
  assert(!kenny::parsePwmPacket("P 10 20 30 extra", seq, p0, p1));

  // Telemetry packet round-trip
  kenny::SlaveTelemetry tx;
  tx.uptimeMs = 987654U;
  tx.armed = true;
  tx.lastSeq = 55U;
  tx.c0 = -4321;
  tx.c1 = 8765;
  tx.err0 = 2;
  tx.err1 = 0;
  tx.pwm0 = -95;
  tx.pwm1 = 95;

  assert(kenny::formatTelemetryPacket(buf, sizeof(buf), tx));
  kenny::SlaveTelemetry rx;
  assert(kenny::parseTelemetryPacket(buf, rx));
  assert(rx.uptimeMs == tx.uptimeMs);
  assert(rx.armed == tx.armed);
  assert(rx.lastSeq == tx.lastSeq);
  assert(rx.c0 == tx.c0 && rx.c1 == tx.c1);
  assert(rx.err0 == tx.err0 && rx.err1 == tx.err1);
  assert(rx.pwm0 == tx.pwm0 && rx.pwm1 == tx.pwm1);
  assert(!kenny::parseTelemetryPacket("S 1 2 3", rx));
}

static void testParsers() {
  uint32_t u = 0;
  float f = 0.0f;
  assert(kenny::readUnsigned("4294967295", u) && u == 4294967295U);
  assert(!kenny::readUnsigned("-1", u));
  assert(!kenny::readUnsigned("12abc", u));
  assert(kenny::readFloat("-0.75", f) && std::fabs(f + 0.75f) < 1e-6f);
  assert(!kenny::readFloat("NaN", f));
  assert(!kenny::readFloat("1.0x", f));
}

int main() {
  testDifferentialMixing();
  testControlStateAndWatchdog();
  testUdpPacketCodec();
  testParsers();
  std::puts("ALL PROTOCOL TESTS PASSED");
  return 0;
}
