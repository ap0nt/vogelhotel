#include <Arduino.h>
#include <M5Unified.h>
#include <DHT.h>

// AM2302 / DHT22 wiring:
//   +   -> 3V3
//   -   -> GND
//   out -> G5 (data)
constexpr uint8_t DHT_PIN = 5;
constexpr uint32_t READ_INTERVAL_MS = 2500;  // DHT22 needs >= 2 s between reads

// RGB LED (common ground) wiring:
//   R+  -> G6      G+  -> G7      B+  -> G1      GND -> GND
// Bare LED without a board: put a ~220 ohm resistor in each of R+, G+, B+.
//
// Colour shows the humidity:
//   green  = OK            (HUMIDITY_LOW .. HUMIDITY_HIGH)
//   blue   = too humid     (> HUMIDITY_HIGH)
//   yellow = too dry       (< HUMIDITY_LOW)
//   red    = sensor error
// Button A (front) switches the LED on/off.
constexpr uint8_t LED_R_PIN = 6;
constexpr uint8_t LED_G_PIN = 7;
constexpr uint8_t LED_B_PIN = 1;
constexpr uint8_t LED_BRIGHTNESS = 40;  // 0..255; low saves battery and doesn't dazzle
constexpr float HUMIDITY_LOW = 40.0;
constexpr float HUMIDITY_HIGH = 70.0;

DHT dht(DHT_PIN, DHT22);

float temperature = NAN;
float humidity = NAN;
float minTemp = NAN, maxTemp = NAN;
uint32_t lastRead = 0;
uint32_t lastGoodRead = 0;
uint32_t errorCount = 0;
bool ledEnabled = true;

// Fixed PWM channels for the LED. Don't use analogWrite(): it grabs channel 7,
// which M5GFX uses for the display backlight, and the screen goes dark.
constexpr uint8_t LED_R_CH = 0, LED_G_CH = 1, LED_B_CH = 2;

void setupLed() {
  for (auto [pin, ch] : {std::pair<uint8_t, uint8_t>{LED_R_PIN, LED_R_CH},
                         {LED_G_PIN, LED_G_CH},
                         {LED_B_PIN, LED_B_CH}}) {
    ledcSetup(ch, 5000, 8);  // 5 kHz, 8-bit
    ledcAttachPin(pin, ch);
    ledcWrite(ch, 0);
  }
}

// r, g, b: 0 or 1 per colour, scaled by LED_BRIGHTNESS
void setLed(bool r, bool g, bool b) {
  ledcWrite(LED_R_CH, r ? LED_BRIGHTNESS : 0);
  ledcWrite(LED_G_CH, g ? LED_BRIGHTNESS : 0);
  ledcWrite(LED_B_CH, b ? LED_BRIGHTNESS : 0);
}

void updateLed(bool readOk) {
  if (!ledEnabled)                           setLed(0, 0, 0);
  else if (!readOk || isnan(humidity))       setLed(1, 0, 0);  // red: sensor error
  else if (humidity > HUMIDITY_HIGH)         setLed(0, 0, 1);  // blue: too humid
  else if (humidity < HUMIDITY_LOW)          setLed(1, 1, 0);  // yellow: too dry
  else                                       setLed(0, 1, 0);  // green: OK
}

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
  updateLed(ok);
}

void setup() {
  auto cfg = M5.config();
  M5.begin(cfg);
  Serial.begin(115200);

  M5.Display.setRotation(1);  // landscape
  dht.begin();
  setupLed();

  drawScreen(true);
  delay(2000);  // let the sensor settle after power-up
  readSensor();
  lastRead = millis();
}

void loop() {
  M5.update();

  // Button A switches the LED on/off
  if (M5.BtnA.wasPressed()) {
    ledEnabled = !ledEnabled;
    Serial.printf("LED %s\n", ledEnabled ? "on" : "off");
    updateLed(!isnan(humidity));
  }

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
