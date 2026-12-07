/*
 * =====================================================================
 *  BECS 43816 - Biodigester Optimised for University Canteen Use
 *  ESP32 firmware - ONE board for all 3 units (Hijaz's wiring)
 *  Firmware: Osada  |  Wiring: Hijaz  |  Data system: Yoosuf
 *
 *  Every LOG_INTERVAL_MS it reads, for each unit:
 *    - ultrasonic distance to the floating plate (median of 7 pings,
 *      speed of sound corrected with the BME280 air temperature)
 *    - slurry temperature (its own DS18B20, matched by address)
 *  plus air temperature / humidity / pressure (BME280, shared),
 *  and POSTs one row per unit to the Google Apps Script web app.
 *  If WiFi or the upload fails, readings wait in a RAM buffer
 *  (up to 2 days) and are sent oldest-first when the connection returns.
 *
 *  Libraries: OneWire, DallasTemperature,
 *             Adafruit BME280 Library, Adafruit Unified Sensor
 * =====================================================================
 */

#include <Arduino.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <Wire.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BME280.h>
#include <time.h>
#include <math.h>

#include "config.h"

// ---------------- Objects ----------------
OneWire oneWire(DS18B20_PIN);
DallasTemperature ds18b20(&oneWire);
Adafruit_BME280 bme;
bool bmeFound = false;

DeviceAddress unitProbe[UNIT_COUNT];
bool unitProbeFound[UNIT_COUNT] = {false, false, false};

float mlPerMm[UNIT_COUNT];   // mL of water per mm of level rise

// ---------------- Offline buffer ----------------
struct Record {
    uint32_t seq;                 // reading number since boot
    uint32_t ms;                  // millis() when taken
    float distMM[UNIT_COUNT];     // sensor -> plate
    float gasRawML[UNIT_COUNT];   // displaced volume since ZERO_DIST_MM (not STP)
    float slurryC[UNIT_COUNT];    // DS18B20
    float airC, rh, pHpa;         // BME280
};

const int BUF_SIZE = 288;         // 2 days at 10 min
Record buf[BUF_SIZE];
int bufHead = 0;                  // oldest record
int bufCount = 0;
uint32_t seqNo = 0;
uint32_t bootId = 0;              // random per boot: (boot, seq) is unique
uint32_t lastLog = 0;
bool firstRun = true;

void bufPush(const Record& r) {
    if (bufCount == BUF_SIZE) {   // full: drop the oldest
        bufHead = (bufHead + 1) % BUF_SIZE;
        bufCount--;
    }
    buf[(bufHead + bufCount) % BUF_SIZE] = r;
    bufCount++;
}

// ---------------- Helpers ----------------
String num(float v, int dp) { return isnan(v) ? String("null") : String(v, dp); }

String addrToString(const uint8_t* a) {
    String s = "{";
    for (int i = 0; i < 8; i++) {
        char h[6];
        snprintf(h, sizeof h, "0x%02X", a[i]);
        s += h;
        if (i < 7) s += ", ";
    }
    return s + "}";
}

bool addrIsZero(const uint8_t* a) {
    for (int i = 0; i < 8; i++) if (a[i] != 0) return false;
    return true;
}

// ---------------- DS18B20 ----------------
void initializeDS18B20() {
    ds18b20.begin();
    ds18b20.setResolution(TEMP_RESOLUTION);
    int n = ds18b20.getDeviceCount();
    Serial.printf("\nDS18B20 probes on the bus: %d\n", n);

    // Print every probe so its address can be copied into config.h
    DeviceAddress a;
    for (int i = 0; i < n; i++) {
        if (ds18b20.getAddress(a, i)) {
            ds18b20.requestTemperaturesByAddress(a);
            Serial.printf("  bus #%d  %s  %.2f C\n", i,
                          addrToString(a).c_str(), ds18b20.getTempC(a));
        }
    }

    bool mapped = !addrIsZero(DS_ADDR[0]) || !addrIsZero(DS_ADDR[1]) || !addrIsZero(DS_ADDR[2]);
    for (int u = 0; u < UNIT_COUNT; u++) {
        if (mapped) {
            memcpy(unitProbe[u], DS_ADDR[u], 8);
            unitProbeFound[u] = !addrIsZero(DS_ADDR[u]) && ds18b20.isConnected(unitProbe[u]);
        } else {
            unitProbeFound[u] = (u < n) && ds18b20.getAddress(unitProbe[u], u);
        }
        Serial.printf("  Unit %d probe: %s\n", u + 1, unitProbeFound[u] ? "OK" : "NOT FOUND");
    }
    if (!mapped) {
        Serial.println("  WARNING: DS_ADDR not set in config.h - probes used in bus order,");
        Serial.println("           which may not match the units. Set DS_ADDR before logging data.");
    }
}

void readSlurryTemps(float out[UNIT_COUNT]) {
    ds18b20.requestTemperatures();
    for (int u = 0; u < UNIT_COUNT; u++) {
        out[u] = NAN;
        if (!unitProbeFound[u]) continue;
        float t = ds18b20.getTempC(unitProbe[u]);
        if (t != DEVICE_DISCONNECTED_C && t != 85.0f && t > -55.0f && t < 125.0f) out[u] = t;
    }
}

// ---------------- BME280 ----------------
void initializeBME280() {
    Wire.begin(BME_SDA, BME_SCL);
    if (bme.begin(BME_ADDRESS_1, &Wire) || bme.begin(BME_ADDRESS_2, &Wire)) {
        bmeFound = true;
        bme.setSampling(Adafruit_BME280::MODE_NORMAL,
                        Adafruit_BME280::SAMPLING_X2,    // temperature
                        Adafruit_BME280::SAMPLING_X16,   // pressure
                        Adafruit_BME280::SAMPLING_X1,    // humidity
                        Adafruit_BME280::FILTER_X16,
                        Adafruit_BME280::STANDBY_MS_500);
        Serial.println("BME280: OK");
    } else {
        bmeFound = false;
        Serial.println("BME280: NOT FOUND (check wiring, or the chip may be a BMP280)");
    }
}

// ---------------- HC-SR04 ----------------
void initializeUltrasonic() {
    for (int u = 0; u < UNIT_COUNT; u++) {
        pinMode(TRIG_PINS[u], OUTPUT);
        pinMode(ECHO_PINS[u], INPUT);
        digitalWrite(TRIG_PINS[u], LOW);
        mlPerMm[u] = 3.14159265f * BUCKET_DIAM_CM[u] * BUCKET_DIAM_CM[u] / 4.0f * 0.1f;
    }
}

float pingOnceMM(int u, float airC) {
    digitalWrite(TRIG_PINS[u], LOW);
    delayMicroseconds(3);
    digitalWrite(TRIG_PINS[u], HIGH);
    delayMicroseconds(10);
    digitalWrite(TRIG_PINS[u], LOW);
    unsigned long us = pulseIn(ECHO_PINS[u], HIGH, ULTRASONIC_TIMEOUT_US);
    if (us == 0) return NAN;
    float c = 331.3f + 0.606f * airC;     // speed of sound, m/s (= mm/ms)
    return us * c * 0.001f / 2.0f;        // mm, out and back
}

float readDistanceMM(int u, float airC) {
    float v[PINGS];
    int n = 0;
    for (int i = 0; i < PINGS; i++) {
        float d = pingOnceMM(u, airC);
        if (!isnan(d) && d >= MIN_DIST_MM && d <= MAX_DIST_MM) v[n++] = d;
        delay(ULTRASONIC_INTERVAL_MS);
    }
    if (n < 3) return NAN;                // too few good pings
    for (int i = 1; i < n; i++) {         // sort, take the median
        float k = v[i];
        int j = i - 1;
        while (j >= 0 && v[j] > k) { v[j + 1] = v[j]; j--; }
        v[j + 1] = k;
    }
    return (n % 2) ? v[n / 2] : (v[n / 2 - 1] + v[n / 2]) / 2.0f;
}

// ---------------- Time ----------------
bool clockValid() { return time(nullptr) > 1700000000; }

String timeOf(const Record& r) {
    if (!clockValid()) return "";         // the Sheet then uses its own time
    time_t t = time(nullptr) - (time_t)((millis() - r.ms) / 1000UL);
    struct tm tmv;
    localtime_r(&t, &tmv);
    char s[24];
    strftime(s, sizeof s, "%Y-%m-%d %H:%M:%S", &tmv);
    return String(s);
}

// ---------------- Upload ----------------
String toJson(const Record& r) {
    String common = ",\"boot\":" + String((unsigned long)bootId) +
                    ",\"seq\":" + String((unsigned long)r.seq) +
                    ",\"device_time\":\"" + timeOf(r) + "\"" +
                    ",\"air_c\":" + num(r.airC, 2) +
                    ",\"rh\":" + num(r.rh, 1) +
                    ",\"p_hpa\":" + num(r.pHpa, 1) +
                    ",\"rssi\":" + String(WiFi.RSSI()) +
                    ",\"buffered\":" + String(bufCount);
    String s = "{\"rows\":[";
    for (int u = 0; u < UNIT_COUNT; u++) {
        if (u) s += ",";
        s += "{\"unit\":" + String(u + 1) +
             ",\"dist_mm\":" + num(r.distMM[u], 1) +
             ",\"gas_raw_ml\":" + num(r.gasRawML[u], 1) +
             ",\"slurry_c\":" + num(r.slurryC[u], 2) +
             common + "}";
    }
    return s + "]}";
}

bool ensureWiFi() {
    if (WiFi.status() == WL_CONNECTED) return true;
    WiFi.disconnect();
    WiFi.begin(WIFI_SSID, WIFI_PASS);
    uint32_t t0 = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - t0 < WIFI_TIMEOUT_MS) delay(250);
    if (WiFi.status() == WL_CONNECTED) {
        Serial.printf("WiFi OK  IP %s  RSSI %d dBm\n",
                      WiFi.localIP().toString().c_str(), WiFi.RSSI());
        return true;
    }
    Serial.println("WiFi failed - reading kept in buffer");
    return false;
}

bool postRecord(const Record& r) {
    WiFiClientSecure client;
    client.setInsecure();                                   // simple; data is not sensitive
    HTTPClient http;
    http.setFollowRedirects(HTTPC_FORCE_FOLLOW_REDIRECTS);  // Apps Script replies with a redirect
    http.setTimeout(15000);
    if (!http.begin(client, SCRIPT_URL)) return false;
    http.addHeader("Content-Type", "application/json");
    int code = http.POST(toJson(r));
    String resp = (code > 0) ? http.getString() : "";
    http.end();
    resp.trim();
    Serial.printf("  POST seq %lu -> %d %s\n", (unsigned long)r.seq, code,
                  resp.substring(0, 40).c_str());
    return (code == 200 && resp.startsWith("OK")) || code == 302;
}

void flushBuffer() {
    int sent = 0;
    while (bufCount > 0 && sent < MAX_SEND_PER_CYCLE) {
        if (!postRecord(buf[bufHead])) break;   // retry next cycle
        bufHead = (bufHead + 1) % BUF_SIZE;
        bufCount--;
        sent++;
    }
    Serial.printf("Uploaded %d, waiting %d\n", sent, bufCount);
}

// ---------------- Reading ----------------
void takeReading() {
    Record r;
    r.seq = ++seqNo;
    r.ms = millis();
    r.airC = NAN; r.rh = NAN; r.pHpa = NAN;

    if (bmeFound) {
        r.airC = bme.readTemperature();
        r.rh   = bme.readHumidity();
        r.pHpa = bme.readPressure() / 100.0f;
    }
    float sosC = isnan(r.airC) ? DEFAULT_AIR_C : r.airC;

    readSlurryTemps(r.slurryC);

    Serial.printf("\n[#%lu] air %s C | RH %s %% | P %s hPa\n", (unsigned long)r.seq,
                  num(r.airC, 2).c_str(), num(r.rh, 1).c_str(), num(r.pHpa, 1).c_str());

    for (int u = 0; u < UNIT_COUNT; u++) {
        r.distMM[u] = readDistanceMM(u, sosC);
        r.gasRawML[u] = isnan(r.distMM[u]) ? NAN : (ZERO_DIST_MM[u] - r.distMM[u]) * mlPerMm[u];
        Serial.printf("  Unit %d: dist %s mm | gas %s mL | slurry %s C\n", u + 1,
                      num(r.distMM[u], 1).c_str(), num(r.gasRawML[u], 1).c_str(),
                      num(r.slurryC[u], 2).c_str());
        delay(ULTRASONIC_INTERVAL_MS);    // let echoes settle before the next sensor
    }
    bufPush(r);
}

// ---------------- Main ----------------
void setup() {
    Serial.begin(115200);
    delay(1000);
    bootId = esp_random() % 100000UL;
    Serial.printf("\n=== Biodigester logger: 1 ESP32, 3 units (boot %lu) ===\n",
                  (unsigned long)bootId);

    initializeDS18B20();
    initializeBME280();
    initializeUltrasonic();

    WiFi.mode(WIFI_STA);
    WiFi.setAutoReconnect(true);
    configTime(TZ_OFFSET_SEC, 0, "pool.ntp.org", "time.google.com");
    ensureWiFi();
}

void loop() {
    if (firstRun || millis() - lastLog >= LOG_INTERVAL_MS) {
        firstRun = false;
        lastLog = millis();
        takeReading();
        if (ensureWiFi()) flushBuffer();
    }
    delay(200);
}
