#pragma once
#include <cstdint>

// Master ESP32 configuration (hosts Wi-Fi AP + HTTP API + controls one side)
constexpr char AP_SSID[] = "KENNY-Park-AP";
constexpr char AP_PASSWORD[] = "KennyPark!2026";
static_assert(sizeof(AP_PASSWORD) >= 9, "Wi-Fi AP password must be at least 8 characters");

// Static IP layout on the AP subnet
constexpr uint8_t AP_IP[4] = {192, 168, 4, 1};
constexpr uint8_t AP_GATEWAY[4] = {192, 168, 4, 1};
constexpr uint8_t AP_SUBNET[4] = {255, 255, 255, 0};
constexpr uint8_t DEFAULT_SLAVE_IP[4] = {192, 168, 4, 2};

// Side owned directly by this Master ESP32 ('L' = Left, 'R' = Right).
// Per docs/WIRING_AND_SETUP.md (from Kenny): Left side inverts M1 H-bridge polarity.
constexpr char MASTER_SIDE = 'L';

// Set true to disarm if the Slave ESP32 has not reported within SLAVE_ONLINE_TIMEOUT_MS.
// Keep false during single-board bench tests; set true for full 4WD floor runs.
constexpr bool REQUIRE_SLAVE_ONLINE = false;

// Verified KENNY_SIDE_V3 pinout (classic 38-pin ESP32-WROOM-32 + L298N)
constexpr uint8_t PIN_ENA = 32;
constexpr uint8_t PIN_IN1 = 23;
constexpr uint8_t PIN_IN2 = 13;

constexpr uint8_t PIN_ENB = 27;
constexpr uint8_t PIN_IN3 = 19;
constexpr uint8_t PIN_IN4 = 4;

constexpr uint8_t PIN_ENC0_A = 34;  // Input-only, no internal pull-up
constexpr uint8_t PIN_ENC0_B = 25;
constexpr uint8_t PIN_ENC1_A = 18;
constexpr uint8_t PIN_ENC1_B = 21;

constexpr uint32_t PWM_FREQ_HZ = 20000;
constexpr uint8_t PWM_RES_BITS = 8;

// Inter-ESP32 wired UART2 link (cross TX2=17 -> Slave RX2=16, RX2=16 <- Slave TX2=17, plus shared GND)
constexpr uint8_t PIN_LINK_RX = 16;
constexpr uint8_t PIN_LINK_TX = 17;
constexpr uint32_t LINK_UART_BAUD = 115200;
