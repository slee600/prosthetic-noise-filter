// =====================================================================
//  MyoWare 2.0 EMG -> Servo  (Butterworth low-pass version)
//
//  Reads the RAW muscle signal from a MyoWare 2.0 sensor, turns it into
//  a "how hard is the muscle working" number, and uses that number to
//  move a servo between 0 and 180 degrees.
//
//  At startup it calibrates: you relax, then flex, so the code learns
//  what "resting" and "flexing" look like for you and your electrodes.
//
//  Filter: Butterworth low-pass (6 Hz cutoff, 2nd or 4th order).
//  The standard "linear envelope" from biomechanics research. Blocks
//  fast noise more sharply than an EMA does.
// =====================================================================

#include <ESP32Servo.h>   // Servo library made for ESP32 boards

// Tools > Pin Numbering > "By GPIO number (legacy)"
// Set the MyoWare Link Shield's OUTPUT switch to RAW
const int SENSOR_PIN = A3;   // analog pin the EMG signal comes in on
const int SERVO_PIN  = D5;   // pin that sends position commands to the servo

// ===== Servo on/off =====
// Handy for testing: turn the servo off and just watch the numbers.
const bool ENABLE_SERVO = true;    // false = servo stays still (angles still calculated & printed)

// ===== Which signal drives the servo (when enabled) =====
// Lets you compare the raw (jumpy) signal against the smoothed one.
const bool USE_FILTER = true;      // false = baseline (rectified only), true = filtered

// ===== Servo response tuning =====
// These control how muscle effort maps to servo angle.
const float START_PCT = 0.15;  // servo starts moving at 15% of the way from rest to flex
const float FULL_PCT  = 0.60;  // servo hits 180 at 60% (lower = less effort for full range)
const float CURVE     = 1;     // 1.0 = linear, <1 = boosts small flexes, >1 = suppresses them

Servo servo;

// Calibration values. These are just starting guesses;
// they get replaced with real measurements in setup().
float offset = 1900;     // the signal's "center line" when nothing is happening
float restLevel = 0;     // typical signal strength when relaxed
float flexLevel = 1000;  // typical signal strength when flexing hard

// ---------- YOUR FILTER GOES HERE ----------
// Butterworth low-pass filter (the classic "linear envelope").
//
// Like the EMA, it lets slow changes through (your muscle effort) and
// blocks fast wiggles (the noise). The difference is how sharply:
//   - the EMA is a "1st order" filter: gentle, lets a fair bit of
//     fast wiggle leak through.
//   - a 2nd order Butterworth blocks fast wiggles much more strongly,
//     and a 4th order even more, at the cost of more delay.
//
// CUTOFF is the speed limit: changes slower than ~6 Hz pass, faster
// ones get blocked. 6 Hz is a common choice in EMG research.
//
// The filter is built from "biquad" sections. Each section remembers
// two numbers from the past (z1, z2) and mixes them with the new
// reading using fixed coefficients. 2nd order = 1 section,
// 4th order = 2 sections chained one after the other.
//
// The coefficients were calculated in Python for a 1000 Hz sample rate
// and 6 Hz cutoff, with:  scipy.signal.butter(ORDER, 6, fs=1000, output='sos')
// (scaled so each section passes steady signals through unchanged).
// If you change the sample rate or cutoff, recalculate them.

const int ORDER = 2;   // 2 or 4 (4 = smoother, but more delay)

// One biquad section: its coefficients and its memory.
struct Biquad {
  float b0, b1, b2;    // how much of the current and past INPUTS to use
  float a1, a2;        // how much of the past OUTPUTS to feed back
  float z1, z2;        // the section's memory
};

// 2nd order, 6 Hz cutoff, 1000 Hz sampling (one section)
Biquad order2[1] = {
  { 0.00034604134f, 0.00069208270f, 0.00034604134f, -1.9466976f, 0.94808173f, 0, 0 }
};

// 4th order, 6 Hz cutoff, 1000 Hz sampling (two sections)
Biquad order4[2] = {
  { 0.00034330925f, 0.00068661850f, 0.00034330925f, -1.9313278f, 0.93270105f, 0, 0 },
  { 0.00035021242f, 0.00070042483f, 0.00035021242f, -1.9701625f, 0.97156334f, 0, 0 }
};

// Points at whichever set we're using, based on ORDER.
Biquad* sections = (ORDER == 4) ? order4 : order2;
const int NUM_SECTIONS = (ORDER == 4) ? 2 : 1;

// Runs one reading through one section and returns its output.
// (This is the standard "Direct Form II Transposed" way of computing it.)
float runSection(Biquad &s, float x) {
  float y = s.b0 * x + s.z1;
  s.z1 = s.b1 * x - s.a1 * y + s.z2;
  s.z2 = s.b2 * x - s.a2 * y;
  return y;
}

// Sets each section's memory as if it had been reading "level" forever,
// so the filter starts at rest instead of at zero and climbing up.
void presetFilter(float level) {
  for (int i = 0; i < NUM_SECTIONS; i++) {
    sections[i].z1 = (1 - sections[i].b0) * level;
    sections[i].z2 = (sections[i].b2 - sections[i].a2) * level;
  }
}

// Takes one rectified sample, returns the updated smoothed value.
// The reading passes through each section in turn.
float filterStep(float rect) {
  float x = rect;
  for (int i = 0; i < NUM_SECTIONS; i++) x = runSection(sections[i], x);
  if (x < 0) x = 0;   // tiny undershoot can happen after a sharp drop; effort can't be negative
  return x;
}
// --------------------------------------------

// Pauses the program until you type something in the Serial Monitor,
// then counts down 3 seconds so you have time to get into position.
void waitForUser(const char* prompt) {
  while (Serial.available()) Serial.read();          // throw away any old typing
  Serial.println(prompt);
  Serial.println("# Type any letter and press Enter when ready...");
  while (!Serial.available()) { delay(10); }        // wait until something is typed
  while (Serial.available()) Serial.read();          // throw that typing away too
  for (int i = 3; i > 0; i--) {                      // 3... 2... 1...
    Serial.printf("# %d...\n", i);
    delay(1000);
  }
}

// Reads the sensor over and over for "ms" milliseconds and returns
// the average reading. Used while relaxed to find the signal's
// center line (the offset), since EMG wiggles above and below it.
float measureRawMean(unsigned long ms) {
  double sum = 0; long n = 0;
  unsigned long start = millis();
  while (millis() - start < ms) { sum += analogRead(SENSOR_PIN); n++; delay(1); }
  return sum / n;
}

// Like measureRawMean, but averages how far each reading is from the
// center line (ignoring whether it's above or below). That distance
// is the signal's strength. Used to measure rest and flex levels.
float measureRectMean(unsigned long ms) {
  double sum = 0; long n = 0;
  unsigned long start = millis();
  while (millis() - start < ms) { sum += fabs(analogRead(SENSOR_PIN) - offset); n++; delay(1); }
  return sum / n;
}

// Converts a signal strength into a servo angle (0 to 180).
//
// Below the START_PCT point the servo stays at 0 (ignores small noise).
// Above the FULL_PCT point it stays at 180. In between, it moves
// smoothly, shaped by CURVE.
int toAngle(float signal) {
  float lo = restLevel + (flexLevel - restLevel) * START_PCT;   // where movement starts
  float hi = restLevel + (flexLevel - restLevel) * FULL_PCT;    // where it maxes out
  float x = (signal - lo) / (hi - lo);   // 0 = rest, 1 = "full" flex
  x = constrain(x, 0.0, 1.0);            // keep it between 0 and 1
  return (int)(180.0 * pow(x, CURVE));
}

// Runs once at power-up: sets up the hardware, then walks you
// through calibration.
void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 5000) { }   // wait up to 5 s for the Serial Monitor
  analogSetAttenuation(ADC_11db);          // let the ESP32 read the full 0-3.3 V range

  if (ENABLE_SERVO) {
    servo.setPeriodHertz(50);              // standard servo update rate
    servo.attach(SERVO_PIN, 500, 2400);    // pulse widths (in µs) for 0° and 180°
    servo.write(0);                        // start at 0°
  }

  Serial.println("# ===== MyoWare RAW calibration =====");

  // ---- Calibration ----
  // Step 1: relaxed. Find the center line, then how much the signal
  // naturally wiggles when you're not doing anything.
  waitForUser("# STEP 1: Get ready to RELAX your arm completely.");
  Serial.println("# Relax... measuring (4 s)");
  offset = measureRawMean(2000);
  restLevel = measureRectMean(2000);
  Serial.printf("# Offset (midpoint): %.0f   Rest level: %.1f\n", offset, restLevel);

  // Step 2: flexing. Find how strong the signal gets at hard effort.
  waitForUser("# STEP 2: Get ready to FLEX HARD and hold.");
  Serial.println("# FLEX NOW and hold... measuring (3 s)");
  flexLevel = measureRectMean(3000);
  Serial.printf("# Flex level: %.1f\n", flexLevel);
  Serial.println("# Done! You can relax.");

  // If flexing barely changed anything, something's probably wrong
  // with the setup rather than the code.
  if (flexLevel - restLevel < 20)
    Serial.println("# WARNING: flex barely above rest - check OUTPUT switch is on RAW and electrodes.");

  // Start the filter at the resting level so it doesn't have to "catch up".
  presetFilter(restLevel);

  Serial.printf("# Servo: %s\n", ENABLE_SERVO ? (USE_FILTER ? "ON, follows FILTERED" : "ON, follows BASELINE") : "OFF (angles printed only)");

  // Column names for the Serial Plotter / a CSV file
  Serial.println("rectified,filtered,angleBaseline,angleFiltered");
}

// Runs forever. Three jobs on three schedules:
//   1. Every 1 ms:  read the sensor and update the filter.
//   2. Every 20 ms: move the servo.
//   3. Every 50 ms: print the numbers (skipped if the USB buffer is full,
//                   so a slow Serial Monitor can never freeze the sketch).
// Using timers instead of delay() keeps the sampling evenly spaced.
void loop() {
  static unsigned long nextSample = micros();   // when the next reading is due
  static unsigned long lastServo = 0, lastPrint = 0;
  static float rect = 0, f = 0;                 // latest unfiltered and filtered values

  // Job 1: sample at 1000 Hz (once every 1000 microseconds)
  if ((long)(micros() - nextSample) >= 0) {
    nextSample += 1000;
    int raw = analogRead(SENSOR_PIN);
    rect = fabs(raw - offset);    // distance from the center line = signal strength (no smoothing yet)
    f = filterStep(rect);         // smoothed version
  }

  // Job 2: update the servo every 20 ms
  if (millis() - lastServo >= 20) {
    lastServo = millis();
    if (ENABLE_SERVO) servo.write(USE_FILTER ? toAngle(f) : toAngle(rect));
  }

  // Job 3: print every 50 ms, only if there's room in the buffer
  if (millis() - lastPrint >= 50) {
    lastPrint = millis();
    char line[48];
    int len = snprintf(line, sizeof(line), "%.0f,%.0f,%d,%d\n",
                       rect, f, toAngle(rect), toAngle(f));
    if (Serial.availableForWrite() >= len) {
      Serial.write(line, len);
    }
  }
}
