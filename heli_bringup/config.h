// =====================================================
// config.h - pins and fixed constants
// =====================================================
#pragma once

#include <Arduino.h>

#define FW_NAME "heli_bringup"
#define FW_VERSION "2.15"

// ---------- pins (Teensy 4.1)
constexpr uint8_t PIN_ESC_MAIN = 9;     // DShot300, Tarot MT4008 330KV
constexpr uint8_t PIN_ESC_TAIL = 8;     // DShot300, 2300KV tail motor
constexpr uint8_t PIN_PPM      = 14;    // FS-iA10B PPM
constexpr uint8_t PIN_MPU_INT  = 2;     // MPU6050 data ready (SDA 18, SCL 19)
constexpr uint8_t PIN_ENC_CS   = 10;    // AS5047P (MOSI 11, MISO 12, SCK 13)
// MechFlow V1 optical flow + rangefinder: Serial1, module TX -> pin 0 (RX1), 115200 MSP v2 (flow.h)
// VL53L1X rangefinder (7Semi breakout, tof.h): Wire1 = SDA 17, SCL 16, XSHUT 15, VCC 3.3 V
constexpr uint8_t PIN_TOF_XSHUT = 15;
constexpr uint8_t PIN_LED_R    = 39;
constexpr uint8_t PIN_LED_G    = 38;
constexpr uint8_t PIN_LED_B    = 40;
constexpr uint8_t PIN_BUZZER   = 36;    // PWM-capable: tone generated in hardware

// ---------- motor output
constexpr uint16_t DSHOT_MAX    = 2047;
constexpr uint16_t DSHOT_MIN    = 48;   // lowest throttle value (0 = stop)

// ---------- timeouts
constexpr uint32_t RC_TIMEOUT_MS        = 100;  // no PPM frame -> RC lost
constexpr uint32_t GUI_HEARTBEAT_MS     = 600;  // GUI-armed: no 'hb' -> failsafe
constexpr uint32_t IMU_TIMEOUT_MS       = 50;
constexpr float    ENCODER_TIMEOUT_S    = 0.02f;

// ---------- AS5047P
constexpr uint16_t ENC_ANGLE_CMD  = 0xFFFF;     // read ANGLECOM (with parity)
constexpr uint16_t ENC_ERRFL_CMD  = 0x4001;     // read ERRFL (clears it)
constexpr uint16_t ENC_REG_DIAAGC = 0x3FFC;
constexpr uint16_t ENC_REG_MAG    = 0x3FFD;
constexpr float    ENC_MAX_PLAUSIBLE_RPM = 12000.0f;

// ---------- MPU6050
constexpr uint8_t MPU_ADDR = 0x68;              // AD0 to GND
constexpr int16_t MPU_RAW_SATURATION = 32000;
