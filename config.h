#ifndef CONFIG_H
#define CONFIG_H

#include <Arduino.h>

// =====================================================================
//  BECS 43816 Biodigester - ONE ESP32 for all 3 units (Hijaz's wiring)
//  Index 0 = Unit 1, index 1 = Unit 2, index 2 = Unit 3
// =====================================================================

#define UNIT_COUNT 3

// ---------------- WiFi and Google Sheet ----------------
#include "secrets.h"

// ---------------- Pins (as wired by Hijaz) ----------------
// HC-SR04: ECHO is 5 V -> each ECHO needs its own 1k / 2k divider
const uint8_t TRIG_PINS[UNIT_COUNT] = {27, 26, 25};
const uint8_t ECHO_PINS[UNIT_COUNT] = {32, 33, 34};

// DS18B20: all 3 probes on one 1-Wire bus, one 4.7k pull-up to 3V3
#define DS18B20_PIN     4
#define TEMP_RESOLUTION 12

// BME280 (shared by all units)
#define BME_SDA       21
#define BME_SCL       22
#define BME_ADDRESS_1 0x76
#define BME_ADDRESS_2 0x77

// ---------------- DS18B20 probe -> unit ----------------
// The bus finds probes in address order, NOT in unit order.
// At boot the firmware prints each probe's address. Hold one probe in
// your hand, see which reading rises, and copy its address here.
// While all bytes are 0, probes are used in bus order (with a warning).
const uint8_t DS_ADDR[UNIT_COUNT][8] = {
    {0, 0, 0, 0, 0, 0, 0, 0},   // Unit 1 probe
    {0, 0, 0, 0, 0, 0, 0, 0},   // Unit 2 probe
    {0, 0, 0, 0, 0, 0, 0, 0},   // Unit 3 probe
};

// ---------------- Calibration (from Hijaz's measurements) ----------------
// Sensor -> plate distance at the start level (bucket just emptied), mm
const float ZERO_DIST_MM[UNIT_COUNT]   = {300.0f, 300.0f, 300.0f};
// Inside diameter of each bucket at the water level, cm
const float BUCKET_DIAM_CM[UNIT_COUNT] = {18.0f, 18.0f, 18.0f};

#define MIN_DIST_MM   50.0f    // HC-SR04 blind zone guard
#define MAX_DIST_MM   1000.0f  // further = bad echo
#define DEFAULT_AIR_C 30.0f    // used only if the BME280 fails

// ---------------- Timing ----------------
//#define LOG_INTERVAL_MS        (10UL * 60UL * 1000UL)  // 10 min (30000 for bench tests)
#define LOG_INTERVAL_MS        (1000UL)  // 10 min (30000 for bench tests)
#define PINGS                  7                       // pings per reading (median)
#define ULTRASONIC_TIMEOUT_US  30000UL
#define ULTRASONIC_INTERVAL_MS 60                      // gap between pings / sensors
#define WIFI_TIMEOUT_MS        15000UL
#define MAX_SEND_PER_CYCLE     30
#define TZ_OFFSET_SEC          (5L * 3600L + 30L * 60L) // Sri Lanka, UTC+05:30

#endif
