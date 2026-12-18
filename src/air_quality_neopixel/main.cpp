#include <Arduino.h>
#include <M5Unified.h>
#include <Wire.h>
#include <Adafruit_CCS811.h>
#include <Adafruit_NeoPixel.h>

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
//            green / yellow / red like the rating on screen. While warming up
//            it fills in blue as the warm-up progresses.
//   Rainbow, Chase, Breathe, Solid: just effects, independent of the sensor.
// Button B (short press) steps through the strip brightness levels (last one is off).
// Button B (hold) resets the statistics.
constexpr uint8_t SDA_PIN = 2;
constexpr uint8_t SCL_PIN = 3;
constexpr uint8_t WAK_PIN = 4;
constexpr uint8_t CCS811_ADDR = 0x5A;     // try 0x5B if the sensor isn't found
constexpr uint32_t WARMUP_MS = 20UL * 60 * 1000;  // values are unreliable for ~20 min after power-up
constexpr uint32_t READ_INTERVAL_MS = 2000;

constexpr uint8_t STRIP_PIN = 5;
constexpr uint16_t NUM_LEDS = 8;
// 0..255, 0 = off. 8 LEDs at full white draw ~480 mA at 255: on battery the stick may reset.
constexpr uint8_t BRIGHTNESS_LEVELS[] = {40, 100, 180, 255, 0};
constexpr uint8_t NUM_LEVELS = sizeof(BRIGHTNESS_LEVELS);
constexpr uint16_t BAR_MIN_PPM = 400;   // 1 LED (clean outdoor air)
constexpr uint16_t BAR_MAX_PPM = 2000;  // all 8 LEDs
constexpr uint32_t FRAME_MS = 20;       // animation speed of the effect modes

enum LightMode : uint8_t { AIR, RAINBOW, CHASE, BREATHE, SOLID, MODE_COUNT };
const char* MODE_NAMES[] = {"Air", "Rainbow", "Chase", "Breathe", "Solid"};

// eCO2 rating thresholds (ppm)
constexpr uint16_t ECO2_FAIR = 800;
constexpr uint16_t ECO2_POOR = 1500;

Adafruit_CCS811 ccs;
Adafruit_NeoPixel strip(NUM_LEDS, STRIP_PIN, NEO_GRB + NEO_KHZ800);
uint8_t level = 0;  // index into BRIGHTNESS_LEVELS, starts at 40
uint8_t mode = AIR;
uint32_t lastFrame = 0;
uint16_t frame = 0;
bool sensorFound = false;
uint16_t eco2 = 0, tvoc = 0;
bool haveData = false;
uint32_t lastRead = 0;
uint32_t errorCount = 0;

// Statistics since start (or since Button B was last held).
// Readings during the warm-up are skipped, they are not meaningful.
uint16_t eco2Min = 0, eco2Max = 0, tvocMin = 0, tvocMax = 0;
uint32_t eco2Sum = 0, statCount = 0;

void resetStats() {
  statCount = 0;
  eco2Sum = 0;
}

void addToStats() {
  if (millis() < WARMUP_MS) return;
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
    if (millis() < WARMUP_MS) {
      M5.Display.setTextColor(TFT_ORANGE);
      M5.Display.setCursor(10, 90);
      M5.Display.printf("warming up, %lu min left", (unsigned long)((WARMUP_MS - millis()) / 60000 + 1));
      M5.Display.setCursor(10, 102);
      M5.Display.print("stats start after warm-up");
    } else if (statCount == 0) {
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

void updateStrip() {
  if (BRIGHTNESS_LEVELS[level] == 0) {
    stripBar(0, 0);
  } else if (mode != AIR) {
    renderEffect();
  } else if (!sensorFound) {
    stripBar(1, strip.Color(255, 0, 0));  // one red LED: sensor missing
  } else if (!haveData) {
    stripBar(0, 0);
  } else if (millis() < WARMUP_MS) {
    stripBar(1 + (uint32_t)millis() * (NUM_LEDS - 1) / WARMUP_MS, strip.Color(0, 60, 255));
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

void readSensor() {
  if (!ccs.available()) return;
  if (ccs.readData() == 0) {
    eco2 = ccs.geteCO2();
    tvoc = ccs.getTVOC();
    haveData = true;
    addToStats();
    Serial.printf("eCO2=%u ppm  TVOC=%u ppb\n", eco2, tvoc);
  } else {
    errorCount++;
    Serial.println("CCS811 read failed");
  }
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

  pinMode(WAK_PIN, OUTPUT);
  digitalWrite(WAK_PIN, LOW);  // wake the sensor
  delay(50);

  Wire.begin(SDA_PIN, SCL_PIN, 100000);  // CCS811 stretches the clock; keep I2C slow
  sensorFound = ccs.begin(CCS811_ADDR, &Wire);
  Serial.println(sensorFound ? "CCS811 found" : "CCS811 not found");
  showState();
}

void loop() {
  M5.update();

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

  // animate the effect modes
  if (mode != AIR && BRIGHTNESS_LEVELS[level] > 0 && millis() - lastFrame >= FRAME_MS) {
    lastFrame = millis();
    frame++;
    renderEffect();
  }

  if (!sensorFound && millis() - lastRead >= 5000) {  // keep retrying if it wasn't found
    lastRead = millis();
    sensorFound = ccs.begin(CCS811_ADDR, &Wire);
    if (sensorFound) Serial.println("CCS811 found");
    showState();
  } else if (sensorFound && millis() - lastRead >= READ_INTERVAL_MS) {
    lastRead = millis();
    readSensor();
  }

  static uint32_t lastStatus = 0;  // status line on USB serial every 2 s, for debugging
  if (millis() - lastStatus >= 2000) {
    lastStatus = millis();
    Serial.printf("[status] up %lus  sensor %s  data %s  err %lu\n", (unsigned long)(millis() / 1000),
                  sensorFound ? "found" : "NOT found", haveData ? "yes" : "no", (unsigned long)errorCount);
  }

  delay(10);
}
