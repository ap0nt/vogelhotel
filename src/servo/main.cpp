#include <Arduino.h>
#include <M5Unified.h>
#include <ESP32Servo.h>
#include <Preferences.h>

// TowerPro SG90 micro servo wiring:
//   brown  -> GND
//   red    -> 5V   (5 V output is switched on in setup())
//   orange -> G9   (signal; G2 on the NanoC6, set via -DSERVO_GPIO in platformio.ini)
//
// Button A (front) switches between MIN_ANGLE and MAX_ANGLE. Button B does nothing.
#ifndef SERVO_GPIO
#define SERVO_GPIO 9
#endif
constexpr uint8_t SERVO_PIN = SERVO_GPIO;
constexpr int MIN_ANGLE = 0;
constexpr int MAX_ANGLE = 90;
constexpr int MIN_PULSE_US = 600;    // SG90 range; narrow this if it buzzes or the stick
constexpr int MAX_PULSE_US = 2300;   // resets near 0/180 (servo stalls at its end stop)
constexpr bool HOLD_POSITION = false;     // true: keep driving the servo so it holds against a load
                                          // false: release it IDLE_DETACH_MS after a move (saves battery)
constexpr uint32_t IDLE_DETACH_MS = 800;
constexpr uint32_t SMOOTH_STEP_MS = 15;   // move 1 degree every 15 ms: slower, but far smaller current spikes

Servo servo;
int angle = 90;         // where the servo is now
int targetAngle = 90;   // where it should go
uint32_t lastMove = 0;
uint32_t lastStep = 0;
int savedAngle = -1;    // last angle written to flash (survives restarts)
Preferences prefs;
const char* resetReason = "";  // shown on screen if the last restart was not a normal power-on

const char* resetReasonText(esp_reset_reason_t r) {
  switch (r) {
    case ESP_RST_BROWNOUT: return "BROWNOUT (power dip)";
    case ESP_RST_PANIC:    return "crash";
    case ESP_RST_INT_WDT:
    case ESP_RST_TASK_WDT:
    case ESP_RST_WDT:      return "watchdog";
    default:               return "";
  }
}

void drawScreen() {
  M5.Display.startWrite();
  M5.Display.fillScreen(TFT_BLACK);

  M5.Display.setTextSize(2);
  M5.Display.setTextColor(TFT_GREEN);
  M5.Display.setCursor(10, 8);
  M5.Display.print("Servo");

  M5.Display.setTextSize(4);
  M5.Display.setTextColor(TFT_ORANGE);
  M5.Display.setCursor(10, 45);
  M5.Display.printf("%3d deg", targetAngle);

  // angle bar
  int w = M5.Display.width() - 20;
  M5.Display.drawRect(10, 95, w, 10, TFT_DARKGREY);
  M5.Display.fillRect(10, 95, w * targetAngle / 180, 10, TFT_ORANGE);

  M5.Display.setTextSize(1);
  if (resetReason[0]) {
    M5.Display.setTextColor(TFT_RED);
    M5.Display.setCursor(10, 112);
    M5.Display.printf("Last reset: %s", resetReason);
  }
  M5.Display.setTextColor(TFT_DARKGREY);
  M5.Display.setCursor(10, M5.Display.height() - 12);
  M5.Display.printf("Bat %d%%  A: switch %d/%d deg", (int)M5.Power.getBatteryLevel(), MIN_ANGLE, MAX_ANGLE);
  M5.Display.endWrite();
}

// Set a new target; loop() walks the servo there 1 degree at a time.
void moveTo(int target) {
  targetAngle = constrain(target, 0, 180);
  lastMove = millis();
  Serial.printf("target=%d\n", targetAngle);
  drawScreen();
}

void stepTowardsTarget() {
  if (angle == targetAngle || millis() - lastStep < SMOOTH_STEP_MS) return;
  lastStep = millis();
  angle += (targetAngle > angle) ? 1 : -1;
  if (!servo.attached()) servo.attach(SERVO_PIN, MIN_PULSE_US, MAX_PULSE_US);
  servo.write(angle);
  lastMove = millis();
}

// Remember the angle in flash once the servo has settled, so a restart
// continues from there instead of jumping to 90. Only written when it changed.
void saveAngleWhenSettled() {
  if (angle != targetAngle || angle == savedAngle || millis() - lastMove < 500) return;
  prefs.putInt("angle", angle);
  savedAngle = angle;
  Serial.printf("saved angle=%d\n", angle);
}

void setup() {
  auto cfg = M5.config();
  M5.begin(cfg);
  Serial.begin(115200);

  esp_reset_reason_t rr = esp_reset_reason();
  resetReason = resetReasonText(rr);
  Serial.printf("reset reason: %d %s\n", (int)rr, resetReason);

  M5.Power.setExtOutput(true);  // turn on 5V on the header to power the servo
  M5.Display.setRotation(1);    // landscape

  ESP32PWM::allocateTimer(0);
  servo.setPeriodHertz(50);     // standard 50 Hz servo signal

  prefs.begin("servo", false);
  savedAngle = constrain(prefs.getInt("angle", MIN_ANGLE), MIN_ANGLE, MAX_ANGLE);
  angle = targetAngle = savedAngle;
  Serial.printf("restored angle=%d\n", angle);

  delay(200);
  servo.attach(SERVO_PIN, MIN_PULSE_US, MAX_PULSE_US);
  servo.write(angle);
  lastMove = millis();
  drawScreen();
}

void loop() {
  M5.update();

  if (M5.BtnA.wasPressed()) {
    // go to whichever end the servo is further away from
    bool nearMax = targetAngle > (MIN_ANGLE + MAX_ANGLE) / 2;
    moveTo(nearMax ? MIN_ANGLE : MAX_ANGLE);
  }

  stepTowardsTarget();
  saveAngleWhenSettled();

  if (!HOLD_POSITION && servo.attached() && angle == targetAngle && millis() - lastMove > IDLE_DETACH_MS) {
    servo.detach();
  }

  delay(2);
}
