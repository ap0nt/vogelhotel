#include <Arduino.h>
#include <M5Unified.h>
#include <DHT.h>

// AM2302 / DHT22 wiring:
//   +   -> 3V3
//   -   -> GND
//   out -> G5 (data)
constexpr uint8_t DHT_PIN = 5;
constexpr uint32_t READ_INTERVAL_MS = 2500;  // DHT22 needs >= 2 s between reads

DHT dht(DHT_PIN, DHT22);

float temperature = NAN;
float humidity = NAN;
float minTemp = NAN, maxTemp = NAN;
uint32_t lastRead = 0;
uint32_t lastGoodRead = 0;
uint32_t errorCount = 0;

void drawScreen(bool readOk) {
  M5.Display.startWrite();
  M5.Display.fillScreen(TFT_BLACK);

  M5.Display.setTextSize(2);
  M5.Display.setTextColor(TFT_GREEN);
  M5.Display.setCursor(10, 8);
  M5.Display.print("Vogelhotel");

  if (isnan(temperature) || isnan(humidity)) {
    M5.Display.setTextColor(TFT_RED);
    M5.Display.setCursor(10, 50);
    M5.Display.print("No sensor data");
    M5.Display.setTextSize(1);
    M5.Display.setCursor(10, 80);
    M5.Display.printf("Check wiring: data on G%d", DHT_PIN);
  } else {
    M5.Display.setTextSize(3);
    M5.Display.setTextColor(TFT_ORANGE);
    M5.Display.setCursor(10, 40);
    M5.Display.printf("%.1f C", temperature);

    M5.Display.setTextColor(TFT_CYAN);
    M5.Display.setCursor(10, 75);
    M5.Display.printf("%.1f %%", humidity);

    M5.Display.setTextSize(1);
    M5.Display.setTextColor(TFT_LIGHTGREY);
    M5.Display.setCursor(10, 108);
    M5.Display.printf("min %.1f  max %.1f C", minTemp, maxTemp);
  }

  M5.Display.setTextSize(1);
  M5.Display.setTextColor(readOk ? TFT_DARKGREY : TFT_RED);
  M5.Display.setCursor(10, M5.Display.height() - 12);
  M5.Display.printf("Bat %d%%  err %lu%s", (int)M5.Power.getBatteryLevel(),
                    (unsigned long)errorCount, readOk ? "" : "  (read failed)");
  M5.Display.endWrite();
}

void readSensor() {
  float h = dht.readHumidity();
  float t = dht.readTemperature();  // Celsius

  bool ok = !isnan(h) && !isnan(t);
  if (ok) {
    humidity = h;
    temperature = t;
    lastGoodRead = millis();
    if (isnan(minTemp) || t < minTemp) minTemp = t;
    if (isnan(maxTemp) || t > maxTemp) maxTemp = t;
    Serial.printf("T=%.1f C  RH=%.1f %%\n", t, h);
  } else {
    errorCount++;
    Serial.println("DHT22 read failed");
  }
  drawScreen(ok);
}

void setup() {
  auto cfg = M5.config();
  M5.begin(cfg);
  Serial.begin(115200);

  M5.Display.setRotation(1);  // landscape
  dht.begin();

  drawScreen(true);
  delay(2000);  // let the sensor settle after power-up
  readSensor();
  lastRead = millis();
}

void loop() {
  M5.update();

  // Button B resets min/max
  if (M5.BtnB.wasPressed()) {
    minTemp = maxTemp = temperature;
    Serial.println("min/max reset");
    drawScreen(true);
  }

  if (millis() - lastRead >= READ_INTERVAL_MS) {
    lastRead = millis();
    readSensor();
  }

  delay(10);
}
