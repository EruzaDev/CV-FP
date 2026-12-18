#pragma once
#include <cstdint>

// Slave ESP32 configuration (joins Master ESP32's Wi-Fi AP and drives the opposite side)
constexpr char AP_SSID[] = "KENNY-Park-AP";
constexpr char AP_PASSWORD[] = "KennyPark!2026";

// Static STA IP on Master AP's subnet
constexpr uint8_t SLAVE_IP[4] = {192, 168, 4, 2};
constexpr uint8_t MASTER_IP[4] = {192, 168, 4, 1};
constexpr uint8_t SUBNET_MASK[4] = {255, 255, 255, 0};

// Side owned directly by this Slave ESP32 ('R' = Right, 'L' = Left)
constexpr char SLAVE_SIDE = 'R';

// Periodic telemetry cadence back to Master ESP32
constexpr uint32_t TELEMETRY_INTERVAL_MS = 100;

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

// Inter-ESP32 wired UART2 link (RX2=16 <- Master TX2=17, TX2=17 -> Master RX2=16, plus shared GND)
constexpr uint8_t PIN_LINK_RX = 16;
constexpr uint8_t PIN_LINK_TX = 17;
constexpr uint32_t LINK_UART_BAUD = 115200;
