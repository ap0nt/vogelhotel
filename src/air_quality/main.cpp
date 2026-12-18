#include <Arduino.h>
#include <M5Unified.h>
#include <Wire.h>
#include <Adafruit_CCS811.h>

// CCS811 (CJMCU-811 board) wiring, all on the top header:
//   VCC -> 3V3_L2 (pin 13)     3.3 V only, never 5 V
//   GND -> GND    (pin 1)
//   SDA -> G2     (pin 14)
//   SCL -> G3     (pin 16)
//   WAK -> G4     (pin 4)      held LOW by the code so the sensor stays awake
//   INT, RST, ADD: not connected (ADD unconnected = address 0x5A)
constexpr uint8_t SDA_PIN = 2;
constexpr uint8_t SCL_PIN = 3;
constexpr uint8_t WAK_PIN = 4;
constexpr uint8_t CCS811_ADDR = 0x5A;     // try 0x5B if the sensor isn't found
constexpr uint32_t WARMUP_MS = 20UL * 60 * 1000;  // values are unreliable for ~20 min after power-up
constexpr uint32_t READ_INTERVAL_MS = 2000;

// eCO2 rating thresholds (ppm)
constexpr uint16_t ECO2_FAIR = 800;
constexpr uint16_t ECO2_POOR = 1500;

Adafruit_CCS811 ccs;
bool sensorFound = false;
uint16_t eco2 = 0, tvoc = 0;
bool haveData = false;
uint32_t lastRead = 0;
uint32_t errorCount = 0;

// Statistics since start (or since the last Button B press).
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
  M5.Display.setCursor(10, M5.Display.height() - 12);
  uint32_t upMin = millis() / 60000;
  M5.Display.printf("Bat %d%%  up %luh%02lum  err %lu  B:reset", (int)M5.Power.getBatteryLevel(),
                    (unsigned long)(upMin / 60), (unsigned long)(upMin % 60), (unsigned long)errorCount);
  M5.Display.endWrite();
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
  drawScreen();
}

void setup() {
  auto cfg = M5.config();
  M5.begin(cfg);
  Serial.begin(115200);
  M5.Display.setRotation(1);  // landscape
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
  drawScreen();
}

void loop() {
  M5.update();

  // Button B resets the statistics
  if (M5.BtnB.wasPressed()) {
    resetStats();
    Serial.println("stats reset");
    drawScreen();
  }

  if (!sensorFound && millis() - lastRead >= 5000) {  // keep retrying if it wasn't found
    lastRead = millis();
    sensorFound = ccs.begin(CCS811_ADDR, &Wire);
    if (sensorFound) Serial.println("CCS811 found");
    drawScreen();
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
