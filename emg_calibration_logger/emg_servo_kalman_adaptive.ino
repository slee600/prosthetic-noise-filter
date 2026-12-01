// =====================================================================
//  MyoWare 2.0 EMG -> Servo  (adaptive Kalman filter version)
//
//  Reads the RAW muscle signal from a MyoWare 2.0 sensor, turns it into
//  a "how hard is the muscle working" number, and uses that number to
//  move a servo between 0 and 180 degrees.
//
//  At startup it calibrates: you relax, then flex, so the code learns
//  what "resting" and "flexing" look like for you and your electrodes.
//
//  What makes this filter "advanced" compared with a basic Kalman/EMA:
//    1. It knows EMG noise grows with the signal (multiplicative noise),
//       so it expects bigger wiggles when you flex harder.
//    2. It learns how noisy YOUR signal is during calibration, instead
//       of using guessed numbers.
//    3. It watches for sudden changes (starting or stopping a flex) and
//       temporarily speeds up, then goes back to smooth while you hold.
//       Result: smooth during steady holds, fast on onsets and releases.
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
// Adaptive 1D Kalman filter.
//
// The basic idea is the same as before: each step it PREDICTS that
// muscle effort hasn't changed much, then UPDATES toward the new
// reading. How far it moves toward the reading is the "gain" K:
//   small K = trust the estimate (smooth), big K = trust the reading (fast).
//
// What's different from the simple version:
//
//   R (how noisy a reading is) is no longer a constant. EMG noise gets
//   bigger as the signal gets bigger, so:
//        R = R_floor + R_rel2 * estimate^2
//   R_floor = noise when relaxed (electronics, mains hum, etc.)
//   R_rel2  = how much extra noise comes with muscle activity
//   Both are measured during calibration.
//
//   Q (how fast real effort can change) is tied to R so that during a
//   steady hold the gain sits at K_BASE, at any effort level.
//
//   A "change detector" watches the innovation: how far each reading
//   lands from the prediction, scaled by how far it SHOULD land. In a
//   steady hold these are random and average out to about zero. When
//   you suddenly flex or relax, they all point the same way, so their
//   running average drifts away from zero. When that happens, Q gets
//   multiplied by BOOST, so the filter catches up quickly.

// --- Tuning knobs ---
const float K_BASE       = 0.02;  // gain during steady holds (0.02 at 1 kHz ≈ 50 ms smoothing)
const float BOOST        = 25.0;  // how much faster it reacts during a sudden change (25 ≈ 5x faster)
const float INNOV_ALPHA  = 0.05;  // how quickly the change detector reacts (bigger = twitchier)
const float INNOV_THRESH = 0.6;   // how far from zero counts as "sudden change"
                                  //   (lower = triggers more easily, too low = false triggers at rest)

// --- Values learned during calibration ---
float R_floor = 25.0;    // noise variance at rest
float R_rel2  = 0.5;     // extra noise per unit of signal (squared)

// --- Filter state (changes every sample) ---
float env = 0;           // the filter's estimate of muscle effort (the "envelope")
float P = 1;             // how unsure the filter is about that estimate
float innovAvg = 0;      // running average of the scaled innovation (the change detector)
bool  boosting = false;  // true while a sudden change is detected
float lastGain = 0;      // most recent gain K, saved so we can print it

// Q is set relative to R using this factor. It comes from the
// steady-state Kalman math: if Q/R = K^2 / (1 - K), the gain settles at K.
const float K_FACTOR = K_BASE * K_BASE / (1.0 - K_BASE);

// Takes one rectified sample, returns the updated smoothed value.
float filterStep(float rect) {
  // How noisy we expect this reading to be, given the current effort level
  float R = R_floor + R_rel2 * env * env;

  // How much we let the estimate drift, extra if a sudden change is happening
  float Q = R * K_FACTOR * (boosting ? BOOST : 1.0);

  // 1. Predict: effort probably didn't change, but we're a little less sure
  P += Q;

  // 2. Check the new reading against the prediction
  float S = P + R;                 // total expected spread of the reading
  float innov = rect - env;        // how far off the prediction was
  float scaled = innov / sqrt(S);  // same thing, in "expected spreads" (about ±1 normally)

  // Change detector: average the scaled misses. Random noise averages
  // out near zero; a real change pushes the average one way.
  innovAvg += INNOV_ALPHA * (scaled - innovAvg);
  boosting = fabs(innovAvg) > INNOV_THRESH;   // used on the next sample

  // 3. Update: move toward the reading by the Kalman gain
  float K = P / S;                 // 0 = ignore reading, 1 = jump straight to it
  env += K * innov;
  if (env < 0) env = 0;            // muscle effort can't be negative
  P *= (1 - K);                    // we just learned something, so we're more sure now

  lastGain = K;
  return env;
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

// Reads the sensor for "ms" milliseconds and measures two things about
// the signal strength (distance from the center line):
//   mean = its typical size
//   var  = how much it jumps around (variance)
// The filter uses both to learn how noisy your signal is.
void measureRectStats(unsigned long ms, float &mean, float &var) {
  double sum = 0, sumSq = 0; long n = 0;
  unsigned long start = millis();
  while (millis() - start < ms) {
    float r = fabs(analogRead(SENSOR_PIN) - offset);
    sum += r; sumSq += (double)r * r; n++;
    delay(1);
  }
  mean = sum / n;
  var = sumSq / n - (double)mean * mean;   // average of squares minus square of average
  if (var < 0) var = 0;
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
  // Step 1: relaxed. Find the center line, then how big and how jumpy
  // the signal is when you're not doing anything.
  waitForUser("# STEP 1: Get ready to RELAX your arm completely.");
  Serial.println("# Relax... measuring (4 s)");
  offset = measureRawMean(2000);
  float restVar;
  measureRectStats(2000, restLevel, restVar);
  Serial.printf("# Offset (midpoint): %.0f   Rest level: %.1f   Rest variance: %.1f\n",
                offset, restLevel, restVar);

  // Step 2: flexing. Find how big and how jumpy the signal gets at hard effort.
  waitForUser("# STEP 2: Get ready to FLEX HARD and hold.");
  Serial.println("# FLEX NOW and hold... measuring (3 s)");
  float flexVar;
  measureRectStats(3000, flexLevel, flexVar);
  Serial.printf("# Flex level: %.1f   Flex variance: %.1f\n", flexLevel, flexVar);
  Serial.println("# Done! You can relax.");

  // If flexing barely changed anything, something's probably wrong
  // with the setup rather than the code.
  if (flexLevel - restLevel < 20)
    Serial.println("# WARNING: flex barely above rest - check OUTPUT switch is on RAW and electrodes.");

  // ---- Teach the filter about your noise ----
  // Rest noise becomes the noise floor (never below 1, to keep the math safe).
  R_floor = max(restVar, 1.0f);
  // The extra noise during the flex, compared with the flex size, tells us
  // how much noise grows with effort. Theory says about 0.5 for clean EMG;
  // we keep it in a sensible range in case calibration was messy.
  if (flexLevel > 1) {
    R_rel2 = (flexVar - restVar) / (flexLevel * flexLevel);
  }
  R_rel2 = constrain(R_rel2, 0.1, 2.0);
  Serial.printf("# Filter noise model: R_floor = %.1f   R_rel2 = %.2f\n", R_floor, R_rel2);

  // Start the filter at the resting level so it doesn't have to "catch up".
  env = restLevel;
  P = R_floor;
  innovAvg = 0;
  boosting = false;

  Serial.printf("# Servo: %s\n", ENABLE_SERVO ? (USE_FILTER ? "ON, follows FILTERED" : "ON, follows BASELINE") : "OFF (angles printed only)");

  // Column names for the Serial Plotter / a CSV file.
  // gainX1000 is the filter's gain times 1000: about 20 during steady holds,
  // and it jumps up when the filter detects a sudden change.
  Serial.println("rectified,filtered,angleBaseline,angleFiltered,gainX1000");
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
    char line[64];
    int len = snprintf(line, sizeof(line), "%.0f,%.0f,%d,%d,%.0f\n",
                       rect, f, toAngle(rect), toAngle(f), lastGain * 1000);
    if (Serial.availableForWrite() >= len) {
      Serial.write(line, len);
    }
  }
}
