#include <ESP32Servo.h>

// Tools > Pin Numbering > "By GPIO number (legacy)"
// Link Shield OUTPUT switch -> RAW
const int SENSOR_PIN = A3;
const int SERVO_PIN  = D5;

// ===== Servo on/off =====
const bool ENABLE_SERVO = true;    // false = servo stays still (angles still calculated & printed)

// ===== Which signal drives the servo (when enabled) =====
const bool USE_FILTER = true;      // false = baseline (rectified only), true = filtered

// ===== Servo response tuning =====
const float START_PCT = 0.15;  // servo starts moving at 15% of the way from rest to flex
const float FULL_PCT  = 0.60;  // servo hits 180 at 60% (lower = less effort for full range)
const float CURVE     = 1;   // 1.0 = linear, <1 = boosts small flexes, >1 = suppresses them

Servo servo;
float offset = 1900;     // resting midpoint, measured at startup
float restLevel = 0;     // rectified level at rest
float flexLevel = 1000;  // rectified level during flex

// ---------- YOUR FILTER GOES HERE ----------
// Placeholder: exponential moving average (low-pass) of the rectified signal.
// At 1000 samples/s, ALPHA = 0.02 is about a 50 ms smoothing time.
float env = 0;
const float ALPHA = 0.02;
float filterStep(float rect) {
  env += ALPHA * (rect - env);
  return env;
}
// --------------------------------------------

void waitForUser(const char* prompt) {
  while (Serial.available()) Serial.read();          // clear any old input
  Serial.println(prompt);
  Serial.println("# Type any letter and press Enter when ready...");
  while (!Serial.available()) { delay(10); }        // wait for input
  while (Serial.available()) Serial.read();          // clear it
  for (int i = 3; i > 0; i--) {                      // short countdown
    Serial.printf("# %d...\n", i);
    delay(1000);
  }
}

float measureRawMean(unsigned long ms) {
  double sum = 0; long n = 0;
  unsigned long start = millis(); 
  while (millis() - start < ms) { sum += analogRead(SENSOR_PIN); n++; delay(1); }
  return sum / n;
}

float measureRectMean(unsigned long ms) {
  double sum = 0; long n = 0;
  unsigned long start = millis();
  while (millis() - start < ms) { sum += fabs(analogRead(SENSOR_PIN) - offset); n++; delay(1); }
  return sum / n;
}

int toAngle(float signal) {
  float lo = restLevel + (flexLevel - restLevel) * START_PCT;
  float hi = restLevel + (flexLevel - restLevel) * FULL_PCT;
  float x = (signal - lo) / (hi - lo);   // 0 = rest, 1 = "full" flex
  x = constrain(x, 0.0, 1.0);
  return (int)(180.0 * pow(x, CURVE));
}

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 5000) { }
  analogSetAttenuation(ADC_11db);

  if (ENABLE_SERVO) {
    servo.setPeriodHertz(50);
    servo.attach(SERVO_PIN, 500, 2400);
    servo.write(0);
  }

  Serial.println("# ===== MyoWare RAW calibration =====");

  // ---- Calibration ----
  waitForUser("# STEP 1: Get ready to RELAX your arm completely.");
  Serial.println("# Relax... measuring (4 s)");
  offset = measureRawMean(2000);
  restLevel = measureRectMean(2000);
  Serial.printf("# Offset (midpoint): %.0f   Rest level: %.1f\n", offset, restLevel);

  waitForUser("# STEP 2: Get ready to FLEX HARD and hold.");
  Serial.println("# FLEX NOW and hold... measuring (3 s)");
  flexLevel = measureRectMean(3000);
  Serial.printf("# Flex level: %.1f\n", flexLevel);
  Serial.println("# Done! You can relax.");

  if (flexLevel - restLevel < 20)
    Serial.println("# WARNING: flex barely above rest - check OUTPUT switch is on RAW and electrodes.");

  env = restLevel;
  Serial.printf("# Servo: %s\n", ENABLE_SERVO ? (USE_FILTER ? "ON, follows FILTERED" : "ON, follows BASELINE") : "OFF (angles printed only)");
  Serial.println("rectified,filtered,angleBaseline,angleFiltered");
}

// Runs forever. Three jobs on three schedules:
//   1. Every 1 ms:   read the sensor and update the filter.
//   2. Every 20 ms:  move the servo.
//   3. Every 100 ms: print the numbers (only if there's room, so it never blocks).
void loop() {
  static unsigned long nextSample = micros();
  static unsigned long lastServo = 0, lastPrint = 0, lastBlink = 0;
  static float rect = 0, f = 0;

  // Job 1: sample at 1000 Hz
  if ((long)(micros() - nextSample) >= 0) {
    nextSample += 1000;
    int raw = analogRead(SENSOR_PIN);
    rect = fabs(raw - offset);
    f = filterStep(rect);
  }

  // Job 2: update the servo every 20 ms
  if (millis() - lastServo >= 20) {
    lastServo = millis();
    int angle = USE_FILTER ? toAngle(f) : toAngle(rect);
    if (ENABLE_SERVO) servo.write(angle);
  }

  // Job 3: print every 100 ms (10 lines per second instead of 50)
  if (millis() - lastPrint >= 100) {
    lastPrint = millis();
    char line[48];
    int len = snprintf(line, sizeof(line), "%.0f,%.0f,%d,%d\n",
                       rect, f, toAngle(rect), toAngle(f));
    if (Serial.availableForWrite() >= len) {
      Serial.write(line, len);   // skip this line if the buffer is full, instead of waiting
    }
  }

}