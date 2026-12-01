// =====================================================================
//  MyoWare 2.0 EMG -> Servo  (Bayesian filter version)
//
//  Reads the RAW muscle signal from a MyoWare 2.0 sensor, turns it into
//  a "how hard is the muscle working" number, and uses that number to
//  move a servo between 0 and 180 degrees.
//
//  At startup it calibrates: you relax, then flex, so the code learns
//  what "resting" and "flexing" look like for you and your electrodes.
//
//  Filter: Bayesian (Sanger, 2007). Tracks the probability of every
//  possible effort level instead of a single guess. Very smooth during
//  holds and very fast on sudden flexes; the heaviest filter to run.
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
// Bayesian filter (based on Sanger, 2007, J. Neurophysiology).
//
// Every other filter keeps ONE guess of the muscle effort. This one
// keeps a whole list of possible effort levels (the "bins") and a
// probability for each: "20% chance it's level 40, 15% chance it's 42..."
//
// Every sample, two things happen:
//
//   1. PREDICT: effort can change between samples, so the probabilities
//      spread out a little (each bin leaks a bit into its neighbours,
//      controlled by DRIFT). There's also a tiny chance of a sudden jump
//      to ANY level (JUMP). This is what lets it react to a fast flex.
//
//   2. UPDATE: for each possible effort level, ask "if the effort really
//      were this, how likely is the reading we just got?" Bins that
//      explain the reading well get more probable, others less.
//      For EMG, the reading's spread grows with the effort level, so a
//      big reading is very unlikely at low effort, while a small reading
//      is fairly possible at any level. That's the multiplicative noise
//      built right into the filter.
//
// The output is the most probable bin. During a steady hold the
// probabilities pile up in one spot, so it's very smooth. When you
// suddenly flex, the jump chance lets a new spot win within a few
// milliseconds, so it's also very fast.
//
// Bins are spaced on a log scale (closer together at low levels), so
// small efforts get as much detail as big ones.
//
// The catch: it does work on every bin every sample (128 bins x 1000
// samples/s). The ESP32-S3 handles this; setup() prints how long one
// step takes so you can check it stays well under 1000 µs.

// --- Tuning knobs ---
const int   NUM_BINS = 128;     // more bins = finer detail, but more work per sample
const float DRIFT    = 0.01;    // how fast effort can drift (bigger = follows slow changes faster, but jumpier)
const float JUMP     = 1e-6;    // chance of a sudden jump each sample (bigger = snaps to big changes more readily,
                                //   but more likely to jump on a single noisy reading)

// --- Set up after calibration ---
float binLevel[NUM_BINS];       // the effort level each bin stands for
float binInvTwoVar[NUM_BINS];   // 1 / (2 * spread^2) for each bin (precomputed to save time)
float binScale[NUM_BINS];       // 1 / spread for each bin (precomputed to save time)

// --- Filter state ---
float prob[NUM_BINS];           // probability of each bin (adds up to 1)
float tmp[NUM_BINS];            // scratch space for the predict step

// For EMG, a rectified reading's spread is about 1.25x its average.
// This links "effort level" (average rectified value) to "spread".
const float SPREAD_PER_LEVEL = 1.2533;   // = sqrt(pi / 2)

// Builds the bins from the calibration, and starts every bin
// equally likely. Called at the end of setup().
void setupBins() {
  float lo = max(restLevel * 0.5f, 0.5f);   // lowest level: half the rest level
  float hi = max(flexLevel * 1.5f, lo * 10); // highest level: 1.5x your calibrated flex
  for (int i = 0; i < NUM_BINS; i++) {
    // log spacing: each bin is the same PERCENTAGE bigger than the last
    binLevel[i] = lo * pow(hi / lo, (float)i / (NUM_BINS - 1));
    float spread = SPREAD_PER_LEVEL * binLevel[i];
    binInvTwoVar[i] = 1.0f / (2.0f * spread * spread);
    binScale[i] = 1.0f / spread;
    prob[i] = 1.0f / NUM_BINS;
  }
}

// Takes one rectified sample, returns the updated smoothed value.
float filterStep(float rect) {
  // 1. PREDICT: leak a little probability into each neighbouring bin...
  tmp[0] = (1 - DRIFT) * prob[0] + DRIFT * prob[1];
  for (int i = 1; i < NUM_BINS - 1; i++)
    tmp[i] = DRIFT * prob[i - 1] + (1 - 2 * DRIFT) * prob[i] + DRIFT * prob[i + 1];
  tmp[NUM_BINS - 1] = DRIFT * prob[NUM_BINS - 2] + (1 - DRIFT) * prob[NUM_BINS - 1];
  // ...and give every bin a tiny chance (a sudden jump could land anywhere)
  for (int i = 0; i < NUM_BINS; i++) tmp[i] += JUMP;

  // 2. UPDATE: how likely is this reading at each effort level?
  // (half-normal likelihood: scale * e^(-reading^2 / (2 * spread^2)))
  // The top bin (widest spread) always has the biggest exponent, so we
  // subtract it from all of them. Same final answer, but it stops the
  // numbers rounding down to zero on a huge reading like a motion artifact.
  float r2 = rect * rect;
  float topExp = -r2 * binInvTwoVar[NUM_BINS - 1];
  float total = 0;
  for (int i = 0; i < NUM_BINS; i++) {
    float likelihood = binScale[i] * expf(-r2 * binInvTwoVar[i] - topExp);
    prob[i] = tmp[i] * likelihood;
    total += prob[i];
  }

  // Rescale so the probabilities add up to 1 again, and find the most likely bin
  int best = 0;
  for (int i = 0; i < NUM_BINS; i++) {
    prob[i] /= total;
    if (prob[i] > prob[best]) best = i;
  }
  return binLevel[best];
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

  // Build the bins from your calibration.
  setupBins();

  // Check how long one filter step takes. It has to finish well inside
  // the 1000 µs between samples, or the sampling will fall behind.
  unsigned long t0 = micros();
  for (int i = 0; i < 100; i++) filterStep(restLevel);
  float perStep = (micros() - t0) / 100.0;
  Serial.printf("# Bayesian filter: %d bins, %.0f us per step\n", NUM_BINS, perStep);
  if (perStep > 600)
    Serial.println("# WARNING: filter is slow - lower NUM_BINS (e.g. 64).");

  // Start again from "every level equally likely"; it settles within a few ms.
  setupBins();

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
