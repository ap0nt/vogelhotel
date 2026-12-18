#include <Arduino.h>
#include <M5Unified.h>
#include <Wire.h>
#include <Adafruit_CCS811.h>
#include <Adafruit_NeoPixel.h>
#include <WiFi.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>

#if __has_include("secrets.h")
#include "secrets.h"
#else
#error "WiFi missing: copy include/secrets.example.h to include/secrets.h and fill it in"
#endif

// CCS811 (CJMCU-811 board) wiring, all on the top header:
//   VCC -> 3V3_L2 (pin 13)     3.3 V only, never 5 V
//   GND -> GND    (pin 1)
//   SDA -> G2     (pin 14)
//   SCL -> G3     (pin 16)
//   WAK -> G4     (pin 4)      held LOW by the code so the sensor stays awake
//   INT, RST, ADD: not connected (ADD unconnected = address 0x5A)
//
// NeoPixel strip (8x WS2812) wiring:
//   4-7VDC -> 5V   (5 V output is switched on in setup())
//   DIN    -> G5
//   GND    -> GND  (one of the two strip GND pins is enough, they are the same)
//
// Light modes (Button A switches to the next one):
//   Air      the air quality as a bar: more LEDs = more eCO2, coloured
//            green / yellow / red like the rating on screen.
//   Status   one LED per Haus 2 component, green = connected, red = not, off = unknown:
//              1 PIR  2 Klima  3 Luft (this stick)  4 Kompensation
//              5 Haussteuerung  6 Kamera 2  7 WiFi of this stick  8 MQTT of this stick
//            LEDs 1-6 come from Node-RED (flow "Pod 07 · Haus 2 · Status", topic
//            pod07-haus2-leds/status, every 5 s); if that stops for 15 s they all turn red.
//            Node-RED can't check Kamera 2, so it leaves that value out and LED 6 stays off.
//   Rainbow, Chase, Breathe, Solid: just effects, independent of the sensor.
// Button B (short press) steps through the strip brightness levels (last one is off).
// Button B (hold) resets the statistics.
constexpr uint8_t SDA_PIN = 2;
constexpr uint8_t SCL_PIN = 3;
constexpr uint8_t WAK_PIN = 4;
constexpr uint8_t CCS811_ADDR = 0x5A;     // try 0x5B if the sensor isn't found
constexpr uint32_t READ_INTERVAL_MS = 2000;

constexpr uint8_t STRIP_PIN = 5;
constexpr uint16_t NUM_LEDS = 8;
// 0..255, 0 = off. 8 LEDs at full white draw ~480 mA at 255: on battery the stick may reset.
constexpr uint8_t BRIGHTNESS_LEVELS[] = {40, 100, 180, 255, 0};
constexpr uint8_t NUM_LEVELS = sizeof(BRIGHTNESS_LEVELS);
constexpr uint16_t BAR_MIN_PPM = 400;   // 1 LED (clean outdoor air)
constexpr uint16_t BAR_MAX_PPM = 2000;  // all 8 LEDs
constexpr uint32_t FRAME_MS = 20;       // animation speed of the effect modes
constexpr uint32_t STATUS_REFRESH_MS = 500;

enum LightMode : uint8_t { AIR, HOUSE_STATUS, RAINBOW, CHASE, BREATHE, SOLID, MODE_COUNT };
const char* MODE_NAMES[] = {"Air", "Status", "Rainbow", "Chase", "Breathe", "Solid"};

// MQTT for the Node-RED dashboard "Vogelhäuser", Haus 2.
// Message format: see the function "Haus 2 · Daten prüfen" in flows.json.
constexpr const char* MQTT_HOST = "10.100.0.17";
constexpr uint16_t MQTT_PORT = 1883;
constexpr const char* MQTT_CLIENT_ID = "pod07-haus2-luft";
constexpr const char* TOPIC_AIR = "pod07-haus2-luft/messung";
constexpr const char* TOPIC_COMP = "pod07-haus2-luft/kompensation";
constexpr const char* TOPIC_LEDS = "pod07-haus2-leds/status";
constexpr uint32_t COMP_INTERVAL_MS = 10000;      // dashboard marks values older than 30 s as stale
constexpr uint32_t MQTT_RETRY_MS = 10000;         // a failed connect blocks ~3 s, so don't retry too often
constexpr uint32_t LED_STATUS_MAX_AGE_MS = 15000;
constexpr uint8_t NUM_COMPONENTS = 6;
const char* COMPONENT_KEYS[NUM_COMPONENTS] = {"pir", "klima", "luft", "komp", "steuerung", "kamera"};

// eCO2 rating thresholds (ppm)
constexpr uint16_t ECO2_FAIR = 800;
constexpr uint16_t ECO2_POOR = 1500;

Adafruit_CCS811 ccs;
Adafruit_NeoPixel strip(NUM_LEDS, STRIP_PIN, NEO_GRB + NEO_KHZ800);
uint8_t level = 0;  // index into BRIGHTNESS_LEVELS, starts at 40
uint8_t mode = HOUSE_STATUS;  // start by showing the Haus 2 connections
uint32_t lastFrame = 0;
uint16_t frame = 0;

WiFiClient wifiClient;
PubSubClient mqtt(wifiClient);
uint32_t mqttSeq = 0;  // counts published air messages, Node-RED drops repeats
uint32_t lastMqttTry = 0, lastComp = 0;
int8_t componentState[NUM_COMPONENTS] = {};  // 1 connected, 0 not, -1 not reported (LED off)
bool ledStatusReceived = false;
uint32_t ledStatusAt = 0;
bool sensorFound = false;
uint16_t eco2 = 0, tvoc = 0;
bool haveData = false;
uint32_t lastRead = 0;
uint32_t lastGoodRead = 0;  // last plausible reading; used to notice a lost sensor
constexpr uint32_t SENSOR_TIMEOUT_MS = 10000;  // no plausible reading for this long = sensor lost
uint32_t errorCount = 0;

// Statistics since start (or since Button B was last held).
uint16_t eco2Min = 0, eco2Max = 0, tvocMin = 0, tvocMax = 0;
uint32_t eco2Sum = 0, statCount = 0;

void resetStats() {
  statCount = 0;
  eco2Sum = 0;
}

void addToStats() {
  if (statCount == 0) {
    eco2Min = eco2Max = eco2;
    tvocMin = tvocMax = tvoc;
  }
  eco2Min = min(eco2Min, eco2);  eco2Max = max(eco2Max, eco2);
  tvocMin = min(tvocMin, tvoc);  tvocMax = max(tvocMax, tvoc);
  eco2Sum += eco2;
  statCount++;
}

void drawScreen() {
  M5.Display.startWrite();
  M5.Display.fillScreen(TFT_BLACK);

  M5.Display.setTextSize(2);
  M5.Display.setTextColor(TFT_GREEN);
  M5.Display.setCursor(10, 8);
  M5.Display.print("Air quality");

  M5.Display.setTextSize(1);
  M5.Display.setCursor(M5.Display.width() - 70, 12);
  M5.Display.setTextColor(WiFi.status() == WL_CONNECTED ? TFT_GREEN : TFT_RED);
  M5.Display.print("WiFi ");
  M5.Display.setTextColor(mqtt.connected() ? TFT_GREEN : TFT_RED);
  M5.Display.print("MQTT");
  M5.Display.setTextSize(2);

  if (!sensorFound) {
    M5.Display.setTextColor(TFT_RED);
    M5.Display.setCursor(10, 50);
    M5.Display.print("No CCS811");
    M5.Display.setTextSize(1);
    M5.Display.setCursor(10, 80);
    M5.Display.printf("Check SDA G%d, SCL G%d, WAK G%d", SDA_PIN, SCL_PIN, WAK_PIN);
  } else if (!haveData) {
    M5.Display.setTextColor(TFT_LIGHTGREY);
    M5.Display.setCursor(10, 50);
    M5.Display.print("Waiting...");
  } else {
    uint16_t color = eco2 >= ECO2_POOR ? TFT_RED : eco2 >= ECO2_FAIR ? TFT_YELLOW : TFT_GREEN;
    const char* label = eco2 >= ECO2_POOR ? "poor" : eco2 >= ECO2_FAIR ? "fair" : "good";

    // current values
    M5.Display.setTextSize(3);
    M5.Display.setTextColor(color);
    M5.Display.setCursor(10, 32);
    M5.Display.printf("%u", eco2);
    M5.Display.setTextSize(2);
    M5.Display.printf(" ppm %s", label);

    M5.Display.setTextColor(TFT_CYAN);
    M5.Display.setCursor(10, 62);
    M5.Display.printf("TVOC %u ppb", tvoc);

    // statistics
    M5.Display.setTextSize(1);
    M5.Display.setTextColor(TFT_LIGHTGREY);
    if (statCount == 0) {
      M5.Display.setCursor(10, 90);
      M5.Display.print("stats: no readings yet");
    } else {
      M5.Display.setCursor(10, 90);
      M5.Display.printf("eCO2 min %u  max %u  avg %lu", eco2Min, eco2Max,
                        (unsigned long)(eco2Sum / statCount));
      M5.Display.setCursor(10, 102);
      M5.Display.printf("TVOC min %u  max %u", tvocMin, tvocMax);
    }
  }

  M5.Display.setTextSize(1);
  M5.Display.setTextColor(TFT_DARKGREY);
  M5.Display.setCursor(10, M5.Display.height() - 22);
  if (BRIGHTNESS_LEVELS[level] == 0) M5.Display.printf("LED %s off  A:mode B:light", MODE_NAMES[mode]);
  else M5.Display.printf("LED %s %d%%  A:mode B:light", MODE_NAMES[mode],
                         (BRIGHTNESS_LEVELS[level] * 100 + 127) / 255);
  M5.Display.setCursor(10, M5.Display.height() - 12);
  uint32_t upMin = millis() / 60000;
  M5.Display.printf("Bat %d%% up %luh%02lum err %lu  hold B:reset", (int)M5.Power.getBatteryLevel(),
                    (unsigned long)(upMin / 60), (unsigned long)(upMin % 60), (unsigned long)errorCount);
  M5.Display.endWrite();
}

// Light up the first `count` LEDs in `color`, the rest off.
void stripBar(uint16_t count, uint32_t color) {
  strip.clear();
  for (uint16_t i = 0; i < count && i < NUM_LEDS; i++) strip.setPixelColor(i, color);
  strip.show();
}

// One frame of the effect modes; called every FRAME_MS from loop().
void renderEffect() {
  switch (mode) {
    case RAINBOW:
      for (uint16_t i = 0; i < NUM_LEDS; i++) {
        uint16_t hue = frame * 256 + i * (65536 / NUM_LEDS);
        strip.setPixelColor(i, strip.gamma32(strip.ColorHSV(hue)));
      }
      break;
    case CHASE: {
      strip.clear();
      uint16_t pos = (frame / 4) % NUM_LEDS;
      strip.setPixelColor(pos, strip.Color(0, 120, 255));
      strip.setPixelColor((pos + NUM_LEDS - 1) % NUM_LEDS, strip.Color(0, 20, 60));
      break;
    }
    case BREATHE: {
      uint8_t v = strip.sine8(frame * 2);
      strip.fill(strip.Color(v, v / 3, 0));
      break;
    }
    case SOLID:
      strip.fill(strip.Color(255, 255, 255));
      break;
    default:
      break;
  }
  strip.show();
}

// Status mode: one LED per component, green = connected, red = not.
void renderStatus() {
  const uint32_t green = strip.Color(0, 255, 0), red = strip.Color(255, 0, 0);
  bool fresh = ledStatusReceived && millis() - ledStatusAt < LED_STATUS_MAX_AGE_MS;
  for (uint8_t i = 0; i < NUM_COMPONENTS; i++) {
    if (!fresh) strip.setPixelColor(i, red);
    else if (componentState[i] < 0) strip.setPixelColor(i, 0);
    else strip.setPixelColor(i, componentState[i] ? green : red);
  }
  strip.setPixelColor(6, WiFi.status() == WL_CONNECTED ? green : red);
  strip.setPixelColor(7, mqtt.connected() ? green : red);
  strip.show();
}

void updateStrip() {
  if (BRIGHTNESS_LEVELS[level] == 0) {
    stripBar(0, 0);
  } else if (mode == HOUSE_STATUS) {
    renderStatus();
  } else if (mode != AIR) {
    renderEffect();
  } else if (!sensorFound) {
    stripBar(1, strip.Color(255, 0, 0));  // one red LED: sensor missing
  } else if (!haveData) {
    stripBar(0, 0);
  } else {
    uint32_t color = eco2 >= ECO2_POOR   ? strip.Color(255, 0, 0)
                     : eco2 >= ECO2_FAIR ? strip.Color(255, 160, 0)
                                         : strip.Color(0, 255, 0);
    uint16_t ppm = constrain(eco2, BAR_MIN_PPM, BAR_MAX_PPM);
    stripBar(1 + (uint32_t)(ppm - BAR_MIN_PPM) * (NUM_LEDS - 1) / (BAR_MAX_PPM - BAR_MIN_PPM), color);
  }
}

// Redraw the screen and the strip after anything changed.
void showState() {
  drawScreen();
  updateStrip();
}

// ---- MQTT ------------------------------------------------------------------

void publishJson(const char* topic, const JsonDocument& doc) {
  char buf[200];
  size_t n = serializeJson(doc, buf, sizeof(buf));
  mqtt.publish(topic, (const uint8_t*)buf, n, false);  // never retained: Node-RED ignores retained values
}

// One air reading for the "Luftqualität" panel. ok=false shows "Sensorfehler".
void publishAir(bool ok) {
  if (!mqtt.connected()) return;
  JsonDocument doc;
  doc["ok"] = ok;
  doc["seq"] = ++mqttSeq;
  doc["err"] = errorCount;
  if (ok) {
    doc["eco2_ppm"] = eco2;
    doc["tvoc_ppb"] = tvoc;
    doc["warmup_s"] = 0;  // no warm-up phase; Node-RED requires the field
  }
  publishJson(TOPIC_AIR, doc);
}

// "Klimakompensation" panel: this stick doesn't pass temperature/humidity to the CCS811,
// so it reports the sensor's built-in defaults (25 °C / 50 %).
void publishCompensation() {
  lastComp = millis();
  if (!mqtt.connected()) return;
  JsonDocument doc;
  doc["aktiv"] = false;
  doc["status"] = sensorFound && haveData ? "standard" : "kein_sensor";  // only after a plausible reading
  publishJson(TOPIC_COMP, doc);
}

// LED states from Node-RED, e.g. {"pir":true,"klima":false,...}
void onMqttMessage(char* topic, byte* payload, unsigned int len) {
  if (strcmp(topic, TOPIC_LEDS) != 0) return;
  JsonDocument doc;
  if (deserializeJson(doc, payload, len)) return;
  for (uint8_t i = 0; i < NUM_COMPONENTS; i++) {
    JsonVariant v = doc[COMPONENT_KEYS[i]];
    componentState[i] = v.is<bool>() ? (v.as<bool>() ? 1 : 0) : -1;
  }
  ledStatusReceived = true;
  ledStatusAt = millis();
  if (mode == HOUSE_STATUS) updateStrip();
}

void serviceMqtt() {
  if (WiFi.status() != WL_CONNECTED) return;  // WiFi reconnects by itself
  if (!mqtt.connected()) {
    if (lastMqttTry != 0 && millis() - lastMqttTry < MQTT_RETRY_MS) return;
    lastMqttTry = millis();
    if (mqtt.connect(MQTT_CLIENT_ID)) {
      Serial.println("MQTT connected");
      mqtt.subscribe(TOPIC_LEDS);
      publishCompensation();
    } else {
      Serial.printf("MQTT connect failed, state %d\n", mqtt.state());
    }
    return;
  }
  mqtt.loop();
  if (millis() - lastComp >= COMP_INTERVAL_MS) publishCompensation();
}

// Treat the sensor as gone: screen shows "No CCS811", dashboard "Sensorfehler",
// and loop() keeps trying to start it again every 5 s.
void sensorLost(const char* why) {
  errorCount++;
  Serial.printf("CCS811 lost: %s\n", why);
  sensorFound = false;
  haveData = false;
  publishAir(false);
  publishCompensation();
  showState();
}

void readSensor() {
  if (!ccs.available()) {
    if (millis() - lastGoodRead > SENSOR_TIMEOUT_MS) sensorLost("no new reading");
    return;
  }
  if (ccs.readData() != 0) {
    errorCount++;
    Serial.println("CCS811 read failed");
    publishAir(false);
    if (millis() - lastGoodRead > SENSOR_TIMEOUT_MS) sensorLost("read errors");
    else showState();
    return;
  }
  uint16_t newEco2 = ccs.geteCO2(), newTvoc = ccs.getTVOC();
  // 32768 ppm / 29206 ppb are the sensor's maximum values. It reports them when it isn't
  // powered properly, e.g. GND loose and the chip running over the signal wires.
  if (newEco2 >= 32768 || newTvoc >= 29206) {
    sensorLost("maximum values, check GND/VIN");
    return;
  }
  lastGoodRead = millis();
  if (newEco2 < 400) return;  // the first reads after power-up are 0: not a real value yet
  eco2 = newEco2;
  tvoc = newTvoc;
  haveData = true;
  addToStats();
  Serial.printf("eCO2=%u ppm  TVOC=%u ppb\n", eco2, tvoc);
  publishAir(true);
  showState();
}

void setup() {
  auto cfg = M5.config();
  M5.begin(cfg);
  Serial.begin(115200);
  M5.Power.setExtOutput(true);  // turn on 5V on the header to power the strip
  M5.Display.setRotation(1);  // landscape
  strip.begin();
  strip.setBrightness(BRIGHTNESS_LEVELS[level]);
  strip.clear();
  strip.show();
  M5.Display.setBrightness(128);

  // Draw something before touching the sensor, so a hanging I2C bus
  // can't leave the screen black.
  M5.Display.fillScreen(TFT_BLACK);
  M5.Display.setTextSize(2);
  M5.Display.setTextColor(TFT_GREEN);
  M5.Display.setCursor(10, 8);
  M5.Display.print("Air quality");
  M5.Display.setTextColor(TFT_LIGHTGREY);
  M5.Display.setCursor(10, 50);
  M5.Display.print("Starting sensor...");
  Serial.println("display ok, starting CCS811");

  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);  // connects in the background
  mqtt.setServer(MQTT_HOST, MQTT_PORT);
  mqtt.setCallback(onMqttMessage);
  mqtt.setSocketTimeout(2);

  pinMode(WAK_PIN, OUTPUT);
  digitalWrite(WAK_PIN, LOW);  // wake the sensor
  delay(50);

  Wire.begin(SDA_PIN, SCL_PIN, 100000);  // CCS811 stretches the clock; keep I2C slow
  sensorFound = ccs.begin(CCS811_ADDR, &Wire);
  lastGoodRead = millis();
  Serial.println(sensorFound ? "CCS811 found" : "CCS811 not found");
  showState();
}

void loop() {
  M5.update();
  serviceMqtt();

  // Button A switches to the next light mode
  if (M5.BtnA.wasPressed()) {
    mode = (mode + 1) % MODE_COUNT;
    Serial.printf("light mode %s\n", MODE_NAMES[mode]);
    showState();
  }

  // Button B: short press steps through the brightness levels, hold resets the statistics.
  // wasClicked() only fires on release after a short press, so a hold doesn't also change brightness.
  if (M5.BtnB.wasClicked()) {
    level = (level + 1) % NUM_LEVELS;
    strip.setBrightness(BRIGHTNESS_LEVELS[level]);
    Serial.printf("strip brightness %u/255\n", BRIGHTNESS_LEVELS[level]);
    showState();
  }
  if (M5.BtnB.wasHold()) {
    resetStats();
    Serial.println("stats reset");
    showState();
  }

  // status mode: refresh often, WiFi/MQTT and the 15 s timeout change without a message
  if (mode == HOUSE_STATUS && BRIGHTNESS_LEVELS[level] > 0 && millis() - lastFrame >= STATUS_REFRESH_MS) {
    lastFrame = millis();
    renderStatus();
  }

  // animate the effect modes
  if (mode != AIR && mode != HOUSE_STATUS && BRIGHTNESS_LEVELS[level] > 0 && millis() - lastFrame >= FRAME_MS) {
    lastFrame = millis();
    frame++;
    renderEffect();
  }

  if (!sensorFound && millis() - lastRead >= 5000) {  // keep retrying if it wasn't found
    lastRead = millis();
    sensorFound = ccs.begin(CCS811_ADDR, &Wire);
    lastGoodRead = millis();
    if (sensorFound) Serial.println("CCS811 found");
    else publishAir(false);  // dashboard shows "Sensorfehler" instead of "veraltet"
    showState();
  } else if (sensorFound && millis() - lastRead >= READ_INTERVAL_MS) {
    lastRead = millis();
    readSensor();
  }

  static uint32_t lastStatus = 0;  // status line on USB serial every 2 s, for debugging
  if (millis() - lastStatus >= 2000) {
    lastStatus = millis();
    Serial.printf("[status] up %lus  sensor %s  data %s  err %lu  wifi %s  mqtt %s\n",
                  (unsigned long)(millis() / 1000), sensorFound ? "found" : "NOT found", haveData ? "yes" : "no",
                  (unsigned long)errorCount, WiFi.status() == WL_CONNECTED ? "ok" : "no",
                  mqtt.connected() ? "ok" : "no");
  }

  delay(10);
}
