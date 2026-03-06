// ============================================================
// ESP32-C6  –  DHT11 + HX711 → AWS IoT  (hardened version)
// ============================================================

#include <DHT11.h>
#include <Adafruit_NeoPixel.h>
#include "secrets.h"
#include <WiFiClientSecure.h>
#include <MQTTClient.h>
#include <ArduinoJson.h>
#include <WiFi.h>
#include <HX711_ADC.h>
#include <EEPROM.h>
#include <math.h>
#include <esp_task_wdt.h>

// ────────────────────────────────────────────────
// CONFIG
// ────────────────────────────────────────────────
#define AWS_IOT_PUBLISH_TOPIC   "esp32/esp32-to-aws"
#define AWS_IOT_SUBSCRIBE_TOPIC "esp32/aws-to-esp32"

#define PIXEL_PIN    8
#define DHT_PIN      1
#define NUMPIXELS    1

const int HX711_dout = 20;
const int HX711_sck  = 15;

// EEPROM layout (4 bytes each, no overlap)
const int EEPROM_CAL_FACTOR  = 0;   // float
const int EEPROM_TARE_OFFSET = 4;   // long
const int EEPROM_ITEM_WEIGHT = 8;   // float
const int EEPROM_SIZE        = 64;

// Timing (ms)
#define DHT_READ_INTERVAL     6000
#define PUBLISH_INTERVAL      15000
#define WEIGHT_PRINT_INTERVAL 250
#define WIFI_CONNECT_TIMEOUT  15000
#define MQTT_CONNECT_TIMEOUT  15000
#define HEAP_CHECK_INTERVAL   60000
#define RSSI_LOG_INTERVAL     30000
#define SENSOR_WATCHDOG_MS    180000UL

// Thresholds
#define WEIGHT_DEADBAND     2.0f
#define HEAP_LOW_THRESHOLD  120000
#define MAX_DHT_FAILS       5
#define HW_WDT_TIMEOUT_MS   30000u   // 30 seconds in milliseconds

// ────────────────────────────────────────────────
// Globals
// ────────────────────────────────────────────────
WiFiClientSecure  net;
MQTTClient        client(256);

Adafruit_NeoPixel pixels(NUMPIXELS, PIXEL_PIN, NEO_GRB + NEO_KHZ800);
DHT11             dht11(DHT_PIN);
HX711_ADC         LoadCell(HX711_dout, HX711_sck);

unsigned long lastPublishTime      = 0;
unsigned long lastDHTReadTime      = 0;
unsigned long lastGoodReadingMs    = 0;
unsigned long lastRSSITime         = 0;
unsigned long lastWeightPrintTime  = 0;
unsigned long lastHeapCheckTime    = 0;

int   consecutiveDHTFails  = 0;
bool  wasConnected         = false;
bool  newWeightDataReady   = false;

float lastPrintedWeight    = 0.0f;
float currentPublishWeight = 0.0f;
float item_weight          = 0.0f;

// ────────────────────────────────────────────────
// Forward declarations
// ────────────────────────────────────────────────
void publishMessage(int temp, int hum, float weight);
void calibrate();
void changeSavedCalFactor();
void handleSerialCommands();
bool ensureWiFi();
bool connectMQTT();
void setStatusLED(bool ok);
void indicateErrorPattern();
void checkHeapAndRestartIfLow(bool forceLog = false);

// ────────────────────────────────────────────────
// LED helpers
// ────────────────────────────────────────────────
void setStatusLED(bool ok) {
    pixels.setPixelColor(0, ok ? pixels.Color(0, 12, 0)
                               : pixels.Color(12, 0, 0));
    pixels.show();
}

void indicateErrorPattern() {
    for (int i = 0; i < 3; i++) {
        pixels.setPixelColor(0, pixels.Color(40, 0, 0));
        pixels.show();
        delay(150);
        pixels.clear();
        pixels.show();
        delay(150);
    }
}

// ────────────────────────────────────────────────
// Heap guard
// ────────────────────────────────────────────────
void checkHeapAndRestartIfLow(bool forceLog) {
    size_t freeHeap = ESP.getFreeHeap();
    size_t minHeap  = ESP.getMinFreeHeap();
    if (forceLog) {
        Serial.print(F("Free heap: "));
        Serial.print(freeHeap);
        Serial.print(F("  Min ever: "));
        Serial.println(minHeap);
    }
    if (freeHeap < HEAP_LOW_THRESHOLD) {
        Serial.println(F("Heap critical -> restart"));
        indicateErrorPattern();
        delay(500);
        ESP.restart();
    }
}

// ────────────────────────────────────────────────
// WiFi
// ────────────────────────────────────────────────
bool ensureWiFi() {
    if (WiFi.status() == WL_CONNECTED) return true;

    Serial.println(F("WiFi connecting..."));
    WiFi.mode(WIFI_STA);
    WiFi.setSleep(false);
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

    unsigned long t0 = millis();
    while (WiFi.status() != WL_CONNECTED) {
        esp_task_wdt_reset();
        if (millis() - t0 > WIFI_CONNECT_TIMEOUT) {
            Serial.println(F("\nWiFi timeout"));
            return false;
        }
        delay(200);
        Serial.print('.');
    }
    Serial.print(F("\nWiFi OK  IP:"));
    Serial.print(WiFi.localIP());
    Serial.print(F("  RSSI:"));
    Serial.print(WiFi.RSSI());
    Serial.println(F(" dBm"));
    return true;
}

// ────────────────────────────────────────────────
// MQTT
// ────────────────────────────────────────────────
bool connectMQTT() {
    if (!ensureWiFi()) return false;

    net.setCACert(AWS_CERT_CA);
    net.setCertificate(AWS_CERT_CRT);
    net.setPrivateKey(AWS_CERT_PRIVATE);

    client.begin(AWS_IOT_ENDPOINT, 8883, net);
    client.setOptions(60, true, 1000);

    Serial.print(F("MQTT connecting..."));
    unsigned long t0 = millis();
    while (!client.connect(THINGNAME)) {
        esp_task_wdt_reset();
        if (millis() - t0 > MQTT_CONNECT_TIMEOUT) {
            Serial.println(F(" failed"));
            return false;
        }
        delay(300);
        Serial.print('.');
    }
    Serial.println(F(" connected!"));
    client.subscribe(AWS_IOT_SUBSCRIBE_TOPIC);
    return true;
}

// ────────────────────────────────────────────────
// Publish
// ────────────────────────────────────────────────
void publishMessage(int temp, int hum, float weight) {
    StaticJsonDocument<256> doc;
    doc[F("temperature")] = temp;
    doc[F("humidity")]    = hum;
    doc[F("weight")]      = (int)round(weight);

    if (item_weight > 0.0f) {
        int items = max(0, (int)round(weight / item_weight));
        doc[F("items_left")] = items;
    }

    char json[256];
    size_t len = serializeJson(doc, json, sizeof(json));

    if (client.publish(AWS_IOT_PUBLISH_TOPIC, json, len)) {
        Serial.println(F("Published OK"));
    } else {
        Serial.println(F("Publish FAILED"));
    }
    client.loop();
}

// ────────────────────────────────────────────────
// Serial command handler
// ────────────────────────────────────────────────
void handleSerialCommands() {
    if (!Serial.available()) return;
    char cmd = Serial.read();
    switch (cmd) {
        case 't':
            LoadCell.tareNoDelay();
            Serial.println(F("Tare requested"));
            break;
        case 'r':
            calibrate();
            break;
        case 'c':
            changeSavedCalFactor();
            break;
        default:
            break;
    }
}

// ────────────────────────────────────────────────
// Setup
// ────────────────────────────────────────────────
void setup() {
    Serial.begin(115200);
    delay(500);

    // ── Hardware watchdog (ESP-IDF v5 / Arduino core 3.x) ──
    // The Arduino framework already starts the WDT before setup() runs,
    // so we RECONFIGURE it (not init) then subscribe the loop task.
    // Using esp_task_wdt_init() here would return ESP_ERR_INVALID_STATE.
    esp_task_wdt_config_t wdt_config = {
        .timeout_ms     = HW_WDT_TIMEOUT_MS,
        .idle_core_mask = 0,      // do not watch idle tasks
        .trigger_panic  = true    // hard reset on timeout
    };
    esp_task_wdt_reconfigure(&wdt_config);
    esp_task_wdt_add(NULL);       // subscribe the main/loop task

    pixels.begin();
    pixels.setBrightness(20);
    setStatusLED(false);

    Serial.println(F("\nESP32-C6  DHT11+HX711 -> AWS  (hardened)\n"));
    checkHeapAndRestartIfLow(true);

    EEPROM.begin(EEPROM_SIZE);

    // ── HX711 init ──
    LoadCell.begin();
    LoadCell.setSamplesInUse(64);
    LoadCell.start(2000, false);   // 2s stabilise, no auto-tare

    if (LoadCell.getTareTimeoutFlag() || LoadCell.getSignalTimeoutFlag()) {
        Serial.println(F("HX711 timeout - check wiring. Halting."));
        setStatusLED(false);
        while (true) { esp_task_wdt_reset(); delay(500); }
    }

    // ── Restore calibration from EEPROM ──
    float savedCalFactor;
    long  savedTareOffset;
    EEPROM.get(EEPROM_CAL_FACTOR,  savedCalFactor);
    EEPROM.get(EEPROM_TARE_OFFSET, savedTareOffset);
    EEPROM.get(EEPROM_ITEM_WEIGHT, item_weight);

    if (isnan(savedCalFactor) || savedCalFactor == 0.0f) savedCalFactor = 1.0f;
    if (isnan(item_weight)    || item_weight   <= 0.0f)  item_weight    = 0.0f;

    LoadCell.setCalFactor(savedCalFactor);
    // setTareOffset() requires HX711_ADC >= 1.2.9
    // If you get a compile error here, replace this line with: LoadCell.tare(20);
    LoadCell.setTareOffset(savedTareOffset);

    Serial.print(F("CalFactor:  ")); Serial.println(savedCalFactor);
    Serial.print(F("TareOffset: ")); Serial.println(savedTareOffset);
    Serial.print(F("ItemWeight: ")); Serial.println(item_weight);
    Serial.println(F("Commands: 't'=tare  'r'=recalibrate  'c'=change cal"));

    lastGoodReadingMs = millis();  // prevent false watchdog trip on first boot

    delay(1000);
    connectMQTT();
    esp_task_wdt_reset();
}

// ────────────────────────────────────────────────
// Loop
// ────────────────────────────────────────────────
void loop() {
    esp_task_wdt_reset();

    unsigned long now = millis();

    // ── MQTT keepalive ──
    if (!client.connected()) {
        setStatusLED(false);
        if (wasConnected) {
            Serial.println(F("MQTT dropped -> reconnect"));
            wasConnected = false;
        }
        connectMQTT();
    } else if (!wasConnected) {
        Serial.println(F("MQTT up"));
        wasConnected = true;
        setStatusLED(true);
    }
    client.loop();

    // ── Periodic RSSI log ──
    if (now - lastRSSITime > RSSI_LOG_INTERVAL) {
        lastRSSITime = now;
        if (WiFi.status() == WL_CONNECTED) {
            Serial.print(F("RSSI: "));
            Serial.print(WiFi.RSSI());
            Serial.println(F(" dBm"));
        }
    }

    // ── Periodic heap check ──
    if (now - lastHeapCheckTime > HEAP_CHECK_INTERVAL) {
        lastHeapCheckTime = now;
        checkHeapAndRestartIfLow(true);
    }

    // ── HX711 update ──
    if (LoadCell.update()) newWeightDataReady = true;

    // ── Process & log weight ──
    if (newWeightDataReady && (now - lastWeightPrintTime > WEIGHT_PRINT_INTERVAL)) {
        float w = LoadCell.getData();
        if (w < 0.0f) w = 0.0f;

        currentPublishWeight = w;

        if (fabsf(w - lastPrintedWeight) > WEIGHT_DEADBAND) {
            lastPrintedWeight = w;
            Serial.print(F("Weight: "));
            Serial.print(w, 1);
            Serial.print(F(" g"));
            if (item_weight > 0.0f) {
                Serial.print(F("  Items: "));
                Serial.print(max(0, (int)round(w / item_weight)));
            }
            Serial.println();
        }

        newWeightDataReady  = false;
        lastWeightPrintTime = now;
    }

    // ── DHT11 read ──
    if (now - lastDHTReadTime >= DHT_READ_INTERVAL) {
        lastDHTReadTime = now;

        int temp = 0, hum = 0;
        int chk = dht11.readTemperatureHumidity(temp, hum);

        if (chk == 0) {
            Serial.print(F("T="));
            Serial.print(temp);
            Serial.print(F("C  H="));
            Serial.print(hum);
            Serial.println(F("%"));

            lastGoodReadingMs   = now;
            consecutiveDHTFails = 0;

            if      (hum > 75) pixels.setPixelColor(0, pixels.Color(50, 0, 0));
            else if (hum > 63) pixels.setPixelColor(0, pixels.Color(30, 0, 0));
            else               pixels.setPixelColor(0, pixels.Color(0, 30, 0));
            pixels.show();

            if (client.connected() && (now - lastPublishTime >= PUBLISH_INTERVAL)) {
                checkHeapAndRestartIfLow();
                publishMessage(temp, hum, currentPublishWeight);
                lastPublishTime = now;
            }
        } else {
            Serial.print(F("DHT error: "));
            Serial.println(chk);
            indicateErrorPattern();
            if (++consecutiveDHTFails >= MAX_DHT_FAILS) {
                Serial.println(F("Too many DHT fails -> reboot"));
                delay(500);
                ESP.restart();
            }
        }
    }

    // ── Sensor watchdog ──
    if (now - lastGoodReadingMs > SENSOR_WATCHDOG_MS) {
        Serial.println(F("DHT watchdog -> reboot"));
        delay(500);
        ESP.restart();
    }

    // ── Save tare offset when tare completes ──
    if (LoadCell.getTareStatus()) {
        long newOffset = LoadCell.getTareOffset();
        EEPROM.put(EEPROM_TARE_OFFSET, newOffset);
        EEPROM.commit();
        Serial.println(F("Tare done - offset saved"));
    }

    handleSerialCommands();

    delay(5);
}

// ────────────────────────────────────────────────
// Calibration
// ────────────────────────────────────────────────
void calibrate() {
    Serial.println(F("=== CALIBRATION START ==="));
    Serial.println(F("Remove all weight. Send 't' to tare."));

    bool done = false;
    while (!done) {
        esp_task_wdt_reset();
        LoadCell.update();
        if (Serial.available()) {
            char c = Serial.read();
            if (c == 't') LoadCell.tareNoDelay();
        }
        if (LoadCell.getTareStatus()) {
            Serial.println(F("Tare complete."));
            done = true;
        }
    }

    long currentTareOffset = LoadCell.getTareOffset();

    Serial.println(F("Place known mass. Send weight in grams (e.g. 400.0):"));
    float known_mass = 0.0f;
    done = false;
    while (!done) {
        esp_task_wdt_reset();
        LoadCell.update();
        if (Serial.available()) {
            known_mass = Serial.parseFloat();
            if (known_mass > 0.0f) {
                Serial.print(F("Known mass: "));
                Serial.println(known_mass);
                item_weight = known_mass;
                done = true;
            }
        }
    }

    LoadCell.refreshDataSet();
    float newCalFactor = LoadCell.getNewCalibration(known_mass);

    Serial.print(F("New cal factor: "));
    Serial.println(newCalFactor);
    Serial.println(F("Save to EEPROM? (y/n)"));

    done = false;
    while (!done) {
        esp_task_wdt_reset();
        if (Serial.available()) {
            char c = Serial.read();
            if (c == 'y') {
                EEPROM.put(EEPROM_CAL_FACTOR,  newCalFactor);
                EEPROM.put(EEPROM_TARE_OFFSET, currentTareOffset);
                EEPROM.put(EEPROM_ITEM_WEIGHT, item_weight);
                EEPROM.commit();
                Serial.println(F("Saved to EEPROM."));
                done = true;
            } else if (c == 'n') {
                Serial.println(F("Not saved."));
                done = true;
            }
        }
    }
    Serial.println(F("=== CALIBRATION END ==="));
}

// ────────────────────────────────────────────────
// Change cal factor
// ────────────────────────────────────────────────
void changeSavedCalFactor() {
    Serial.print(F("Current cal factor: "));
    Serial.println(LoadCell.getCalFactor());
    Serial.println(F("Send new value (e.g. 696.0):"));

    float newVal = 0.0f;
    bool done = false;
    while (!done) {
        esp_task_wdt_reset();
        if (Serial.available()) {
            newVal = Serial.parseFloat();
            if (newVal != 0.0f) {
                LoadCell.setCalFactor(newVal);
                Serial.print(F("Set to: "));
                Serial.println(newVal);
                done = true;
            }
        }
    }

    Serial.println(F("Save to EEPROM? (y/n)"));
    done = false;
    while (!done) {
        esp_task_wdt_reset();
        if (Serial.available()) {
            char c = Serial.read();
            if (c == 'y') {
                EEPROM.put(EEPROM_CAL_FACTOR, newVal);
                EEPROM.commit();
                Serial.println(F("Saved."));
                done = true;
            } else if (c == 'n') {
                Serial.println(F("Not saved."));
                done = true;
            }
        }
    }
}
