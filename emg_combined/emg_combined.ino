// =====================================================================
//  MyoWare 2.0 EMG -> Servo  (combined: all six filters at once)
//
//  Reads the RAW muscle signal from a MyoWare 2.0 sensor at 1000 Hz and
//  runs SIX filters on every sample, side by side:
//      EMA, basic Kalman, adaptive Kalman, moving RMS, Butterworth, Bayesian
//  Because they all see exactly the same samples, any difference between
//  them comes from the filter, not from how you happened to flex.
//
//  All six are streamed over USB to the "EMG Prosthetic Filter Viewer"
//  web page, which plots them and drives a hand-drawn prosthetic hand.
//  One filter (DRIVE, below) controls the hand (and the servo, if enabled);
//  the page also runs the can grip test and scores every filter.
//
//  Extra prosthetic-style features:
//    - Electrode fault detection: if an electrode lifts off, the signal
//      flat-lines, or a huge spike hits (motion artifact), the hand (and
//      servo) FREEZE where they are instead of twitching or clenching.
//    - Servo deadband: the servo only moves when the target changes by
//      more than a few degrees, so small noise doesn't wear it out.
//    - Timing: measures how many microseconds each filter costs per sample.
//
//  At startup it calibrates: you relax, then flex. Answer the prompts by
//  typing a letter in the Serial Monitor, or with the viewer's Send box.
// =====================================================================

#include <ESP32Servo.h>   // Servo library made for ESP32 boards

// Tools > Pin Numbering > "By GPIO number (legacy)"
// Set the MyoWare Link Shield's OUTPUT switch to RAW
const int SENSOR_PIN = A3;   // analog pin the EMG signal comes in on (ADC1, safe with Wi-Fi)
const int SERVO_PIN  = D5;   // pin that sends position commands to the servo

// ===== Which filter controls the hand (and servo) =====
// 0 = EMA, 1 = Kalman, 2 = Adaptive Kalman, 3 = Moving RMS, 4 = Butterworth, 5 = Bayesian
const int DRIVE = 2;

// The on-screen hand in the viewer is the actuator for the demo, so the
// physical servo is switched off. Set to true to drive a servo on D5 as well.
const bool ENABLE_SERVO = false;

// ===== Servo response tuning =====
const float START_PCT   = 0.15;  // servo starts moving at 15% of the way from rest to flex
const float FULL_PCT    = 0.60;  // servo hits 180 at 60%
const float CURVE       = 1;     // 1.0 = linear, <1 = boosts small flexes, >1 = suppresses them
const int   DEADBAND_DEG = 3;    // ignore target changes smaller than this (less jitter, less wear)

// ===== Output =====
const unsigned long PRINT_EVERY_MS = 10;   // one CSV line every 10 ms (100 lines/s)

// ===== Electrode fault detection =====
const bool ENABLE_FAULT_DETECT = true;   // false = never flag faults (hand always follows the signal)
const int   SAT_LOW        = 30;     // ADC readings this close to 0...
const int   SAT_HIGH       = 4065;   // ...or to 4095 mean the signal is clipping
const int   SAT_SAMPLES    = 20;     // clipping for this many samples in a row (20 ms) = fault
const int   FLAT_WINDOW    = 100;    // look at the last 100 samples (100 ms)...
const int   FLAT_RANGE     = 3;      // ...if they barely move (max - min below this), the electrode is probably off
const float SPIKE_X_FLEX   = 5.0;    // the ~20 ms average going over 5x your calibrated flex = motion artifact
                                     // (single samples aren't used: normal EMG samples often jump to 3-4x the average)
const unsigned long FAULT_HOLD_MS = 300;   // stay frozen until the signal has been normal this long

Servo servo;

// Calibration values (replaced with real measurements in setup())
float offset = 1900;     // the signal's "center line"
float restLevel = 0;     // typical signal strength when relaxed
float flexLevel = 1000;  // typical signal strength when flexing hard
float restVar = 25;      // how much the signal jumps around when relaxed
float flexVar = 0;       // how much it jumps around when flexing

// =====================================================================
//  THE SIX FILTERS
//  Each one has an init function (start at the resting level) and a step
//  function (take one rectified sample, return the new smoothed value).
// =====================================================================

// ---------- 0. EMA (exponential moving average) ----------
// Each new reading nudges the running average a small step toward it.
// ALPHA = 0.02 at 1 kHz is about 50 ms of smoothing.
const float EMA_ALPHA = 0.02;
float emaVal = 0;
void emaInit(float level) { emaVal = level; }
float emaStep(float rect) {
  emaVal += EMA_ALPHA * (rect - emaVal);
  return emaVal;
}

// ---------- 1. Basic Kalman ----------
// Predict "effort stays the same, but I'm a bit less sure" (Q), then move
// toward the reading by a gain K that depends on how noisy readings are (R).
// With constant Q and R the gain settles to a fixed value, so in practice
// this ends up behaving like an EMA (a nice result to point out).
const float KF_Q = 0.04, KF_R = 100.0;
float kfVal = 0, kfP = 1;
void kfInit(float level) { kfVal = level; kfP = 1; }
float kfStep(float rect) {
  kfP += KF_Q;                       // predict: a little less sure
  float K = kfP / (kfP + KF_R);      // how much to trust the new reading
  kfVal += K * (rect - kfVal);       // update toward it
  kfP *= (1 - K);                    // now more sure
  return kfVal;
}

// ---------- 2. Adaptive Kalman ----------
// Two upgrades over the basic one:
//   - Noise grows with the signal (EMG is "multiplicative" noise), so the
//     expected noise R = R_floor + R_rel2 * estimate^2, learned at calibration.
//   - A change detector: if readings keep landing on the same side of the
//     prediction, a real change is happening, so it temporarily speeds up.
const float AKF_K_BASE = 0.02;   // gain during steady holds (~50 ms smoothing)
const float AKF_BOOST  = 25.0;   // how much faster it reacts during a sudden change
const float AKF_ALPHA  = 0.05;   // how quickly the change detector reacts
const float AKF_THRESH = 0.6;    // how far from zero counts as "sudden change"
const float AKF_KFACTOR = AKF_K_BASE * AKF_K_BASE / (1.0 - AKF_K_BASE);
float akfVal = 0, akfP = 1, akfInnovAvg = 0, akfRfloor = 25, akfRrel2 = 0.5;
bool  akfBoosting = false;
void akfInit(float level) {
  akfRfloor = max(restVar, 1.0f);
  akfRrel2 = (flexLevel > 1) ? (flexVar - restVar) / (flexLevel * flexLevel) : 0.5;
  akfRrel2 = constrain(akfRrel2, 0.1, 2.0);
  akfVal = level; akfP = akfRfloor; akfInnovAvg = 0; akfBoosting = false;
}
float akfStep(float rect) {
  float R = akfRfloor + akfRrel2 * akfVal * akfVal;             // expected noise right now
  float Q = R * AKF_KFACTOR * (akfBoosting ? AKF_BOOST : 1.0);  // allowed drift
  akfP += Q;
  float S = akfP + R;
  float innov = rect - akfVal;                                  // how far off the prediction was
  akfInnovAvg += AKF_ALPHA * (innov / sqrtf(S) - akfInnovAvg);  // running average of the misses
  akfBoosting = fabsf(akfInnovAvg) > AKF_THRESH;
  float K = akfP / S;
  akfVal += K * innov;
  if (akfVal < 0) akfVal = 0;
  akfP *= (1 - K);
  return akfVal;
}

// ---------- 3. Moving RMS ----------
// Average of the squared readings over the last 100 ms, then square root.
// Scaled by sqrt(2/pi) so it's on the same scale as the other filters.
const int   RMS_WINDOW = 100;
const float RMS_TO_RECT = 0.7979;
float rmsBuf[RMS_WINDOW];
int rmsPos = 0;
double rmsSum = 0;
void rmsInit(float level) {
  float sq = (level / RMS_TO_RECT) * (level / RMS_TO_RECT);
  rmsSum = 0;
  for (int i = 0; i < RMS_WINDOW; i++) { rmsBuf[i] = sq; rmsSum += sq; }
  rmsPos = 0;
}
float rmsStep(float rect) {
  float sq = rect * rect;
  rmsSum += sq - rmsBuf[rmsPos];        // add newest, remove oldest
  rmsBuf[rmsPos] = sq;
  rmsPos = (rmsPos + 1) % RMS_WINDOW;
  if (rmsSum < 0) rmsSum = 0;
  return sqrtf(rmsSum / RMS_WINDOW) * RMS_TO_RECT;
}

// ---------- 4. Butterworth low-pass (2nd order, 6 Hz) ----------
// Blocks fast wiggles more sharply than an EMA. Coefficients from
// scipy.signal.butter(2, 6, fs=1000, output='sos'), for 1000 Hz sampling.
const float BW_B0 = 0.00034604134f, BW_B1 = 0.00069208270f, BW_B2 = 0.00034604134f;
const float BW_A1 = -1.9466976f,    BW_A2 = 0.94808173f;
float bwZ1 = 0, bwZ2 = 0;
void bwInit(float level) {              // as if it had been reading "level" forever
  bwZ1 = (1 - BW_B0) * level;
  bwZ2 = (BW_B2 - BW_A2) * level;
}
float bwStep(float rect) {
  float y = BW_B0 * rect + bwZ1;
  bwZ1 = BW_B1 * rect - BW_A1 * y + bwZ2;
  bwZ2 = BW_B2 * rect - BW_A2 * y;
  return y < 0 ? 0 : y;
}

// ---------- 5. Bayesian (Sanger, 2007) ----------
// Keeps a probability for each of 128 possible effort levels. Each sample:
// spread the probabilities a little (drift) plus a tiny chance of a sudden
// jump, then reweight each level by how likely the reading is at that level.
// Output = the most likely level. Smooth on holds, fast on sudden flexes,
// but the most work per sample.
const int   BAY_BINS  = 128;
const float BAY_DRIFT = 0.01;
const float BAY_JUMP  = 1e-6;
const float SPREAD_PER_LEVEL = 1.2533;   // rectified EMG spreads ~1.25x its average
float bayLevel[BAY_BINS], bayInv2Var[BAY_BINS], bayScale[BAY_BINS], bayProb[BAY_BINS], bayTmp[BAY_BINS];
void bayInit(float level) {
  float lo = max(restLevel * 0.5f, 0.5f);
  float hi = max(flexLevel * 1.5f, lo * 10);
  for (int i = 0; i < BAY_BINS; i++) {
    bayLevel[i] = lo * powf(hi / lo, (float)i / (BAY_BINS - 1));   // log-spaced levels
    float spread = SPREAD_PER_LEVEL * bayLevel[i];
    bayInv2Var[i] = 1.0f / (2.0f * spread * spread);
    bayScale[i] = 1.0f / spread;
    bayProb[i] = 1.0f / BAY_BINS;
  }
}
float bayStep(float rect) {
  // predict: leak a little probability to the neighbours, plus a tiny jump chance everywhere
  bayTmp[0] = (1 - BAY_DRIFT) * bayProb[0] + BAY_DRIFT * bayProb[1];
  for (int i = 1; i < BAY_BINS - 1; i++)
    bayTmp[i] = BAY_DRIFT * bayProb[i - 1] + (1 - 2 * BAY_DRIFT) * bayProb[i] + BAY_DRIFT * bayProb[i + 1];
  bayTmp[BAY_BINS - 1] = BAY_DRIFT * bayProb[BAY_BINS - 2] + (1 - BAY_DRIFT) * bayProb[BAY_BINS - 1];
  // update: how likely is this reading at each level? (shifted so huge readings can't underflow)
  float r2 = rect * rect, topExp = -r2 * bayInv2Var[BAY_BINS - 1], total = 0;
  for (int i = 0; i < BAY_BINS; i++) {
    bayProb[i] = (bayTmp[i] + BAY_JUMP) * bayScale[i] * expf(-r2 * bayInv2Var[i] - topExp);
    total += bayProb[i];
  }
  int best = 0;
  for (int i = 0; i < BAY_BINS; i++) { bayProb[i] /= total; if (bayProb[i] > bayProb[best]) best = i; }
  return bayLevel[best];
}

// ---------- All six together ----------
const int NUM_FILTERS = 6;
const char* FILTER_NAMES[NUM_FILTERS] = { "EMA", "Kalman", "Adaptive Kalman", "Moving RMS", "Butterworth", "Bayesian" };
float out[NUM_FILTERS];                 // latest output of each filter
uint64_t cycles[NUM_FILTERS];           // CPU cycles spent in each filter since the last print

void initFilters(float level) {
  emaInit(level); kfInit(level); akfInit(level); rmsInit(level); bwInit(level); bayInit(level);
}

// Runs every filter on one sample and times each one with the CPU's cycle counter.
void runFilters(float rect) {
  uint32_t c0, c1;
  c0 = ESP.getCycleCount(); out[0] = emaStep(rect); c1 = ESP.getCycleCount(); cycles[0] += c1 - c0;
  c0 = ESP.getCycleCount(); out[1] = kfStep(rect);  c1 = ESP.getCycleCount(); cycles[1] += c1 - c0;
  c0 = ESP.getCycleCount(); out[2] = akfStep(rect); c1 = ESP.getCycleCount(); cycles[2] += c1 - c0;
  c0 = ESP.getCycleCount(); out[3] = rmsStep(rect); c1 = ESP.getCycleCount(); cycles[3] += c1 - c0;
  c0 = ESP.getCycleCount(); out[4] = bwStep(rect);  c1 = ESP.getCycleCount(); cycles[4] += c1 - c0;
  c0 = ESP.getCycleCount(); out[5] = bayStep(rect); c1 = ESP.getCycleCount(); cycles[5] += c1 - c0;
}

// =====================================================================
//  ELECTRODE FAULT DETECTION
// =====================================================================
int satCount = 0;                       // how many clipped samples in a row
int flatBuf[FLAT_WINDOW]; int flatPos = 0; bool flatFull = false;
unsigned long lastBadMs = 0;            // when we last saw something wrong
bool fault = false;
float spikeAvg = 0;                     // fast (~20 ms) average of the signal, for the spike check

// Call once per sample. Returns true while the signal can't be trusted.
bool checkFault(int raw, float rect) {
  bool bad = false;

  // 1. clipping at the top or bottom of the ADC range
  if (raw < SAT_LOW || raw > SAT_HIGH) { if (++satCount >= SAT_SAMPLES) bad = true; }
  else satCount = 0;

  // 2. flat line: an electrode that's off often gives an almost constant reading
  flatBuf[flatPos] = raw; flatPos = (flatPos + 1) % FLAT_WINDOW; if (flatPos == 0) flatFull = true;
  if (flatFull && flatPos == 0) {                      // check once per window (every 100 ms)
    int lo = 4095, hi = 0;
    for (int i = 0; i < FLAT_WINDOW; i++) { lo = min(lo, flatBuf[i]); hi = max(hi, flatBuf[i]); }
    if (hi - lo < FLAT_RANGE) bad = true;
  }

  // 3. a huge jump, far above anything you produced during calibration.
  //    Uses a ~20 ms average, so normal spiky EMG during a firm grip can't trip it.
  spikeAvg += 0.05f * (rect - spikeAvg);
  if (spikeAvg > SPIKE_X_FLEX * flexLevel) bad = true;

  if (!ENABLE_FAULT_DETECT) bad = false;

  unsigned long now = millis();
  if (bad) lastBadMs = now;
  fault = (now - lastBadMs) < FAULT_HOLD_MS;          // stay frozen until it's been fine for a while
  return fault;
}

// =====================================================================
//  OUTPUT QUEUE
//  Lines go into a buffer and are sent a piece at a time, only as fast as
//  USB can take them. If the computer falls behind, whole lines are
//  dropped instead of the sketch freezing (which is what used to happen).
// =====================================================================
const int OUTQ = 4096;
char outq[OUTQ];
int qHead = 0, qLen = 0;

void enqueue(const char* s, int n) {
  if (n > OUTQ - qLen) return;                         // no room: drop this line
  for (int i = 0; i < n; i++) outq[(qHead + qLen + i) % OUTQ] = s[i];
  qLen += n;
}
void pumpSerial() {
  if (qLen == 0) return;
  int room = Serial.availableForWrite();
  if (room <= 0) return;
  int chunk = min(room, qLen);
  chunk = min(chunk, OUTQ - qHead);                    // don't run past the end of the buffer
  Serial.write((const uint8_t*)(outq + qHead), chunk);
  qHead = (qHead + chunk) % OUTQ;
  qLen -= chunk;
}

// =====================================================================
//  CALIBRATION HELPERS (same as the single-filter sketches)
// =====================================================================

// Pauses until you type something (Serial Monitor or the viewer's Send box),
// then counts down 3 seconds so you have time to get into position.
// The prompt repeats every 3 seconds, so if the viewer connects late it
// still sees what the board is waiting for.
void waitForUser(const char* prompt) {
  while (Serial.available()) Serial.read();
  unsigned long lastPrompt = 0;
  while (!Serial.available()) {
    if (lastPrompt == 0 || millis() - lastPrompt >= 3000) {
      lastPrompt = millis();
      Serial.println(prompt);
      Serial.println("# Type any letter and press Enter (or click Send) when ready...");
    }
    delay(10);
  }
  while (Serial.available()) Serial.read();
  for (int i = 3; i > 0; i--) { Serial.printf("# %d...\n", i); delay(1000); }
}

// Average raw reading over "ms" milliseconds (finds the center line).
float measureRawMean(unsigned long ms) {
  double sum = 0; long n = 0;
  unsigned long start = millis();
  while (millis() - start < ms) { sum += analogRead(SENSOR_PIN); n++; delay(1); }
  return sum / n;
}

// Average and variance of the signal strength over "ms" milliseconds.
void measureRectStats(unsigned long ms, float &mean, float &var) {
  double sum = 0, sumSq = 0; long n = 0;
  unsigned long start = millis();
  while (millis() - start < ms) {
    float r = fabs(analogRead(SENSOR_PIN) - offset);
    sum += r; sumSq += (double)r * r; n++;
    delay(1);
  }
  mean = sum / n;
  var = sumSq / n - (double)mean * mean;
  if (var < 0) var = 0;
}

// Signal strength -> servo angle (0 to 180), same mapping as before.
int toAngle(float signal) {
  float lo = restLevel + (flexLevel - restLevel) * START_PCT;
  float hi = restLevel + (flexLevel - restLevel) * FULL_PCT;
  float x = constrain((signal - lo) / (hi - lo), 0.0, 1.0);
  return (int)(180.0 * pow(x, CURVE));
}

// =====================================================================
//  SETUP: hardware, then calibration
// =====================================================================
void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 5000) { }
  analogSetAttenuation(ADC_11db);          // full 0-3.3 V range

  if (ENABLE_SERVO) {
    servo.setPeriodHertz(50);
    // 600-2300 us instead of 500-2400 keeps the servo just inside its physical
    // end stops, so it doesn't push against them (that buzzes and drains batteries).
    servo.attach(SERVO_PIN, 600, 2300);
    servo.write(0);
  }

  Serial.println("# ===== MyoWare RAW calibration (combined filters) =====");

  // Step 1: relaxed -> center line, rest level, rest noise
  waitForUser("# STEP 1: Get ready to RELAX your arm completely.");
  Serial.println("# Relax... measuring (4 s)");
  offset = measureRawMean(2000);
  measureRectStats(2000, restLevel, restVar);
  Serial.printf("# Offset (midpoint): %.0f   Rest level: %.1f   Rest variance: %.1f\n", offset, restLevel, restVar);

  // Step 2: flexing -> flex level, flex noise
  waitForUser("# STEP 2: Get ready to FLEX HARD and hold.");
  Serial.println("# FLEX NOW and hold... measuring (3 s)");
  measureRectStats(3000, flexLevel, flexVar);
  Serial.printf("# Flex level: %.1f   Flex variance: %.1f\n", flexLevel, flexVar);
  Serial.println("# Done! You can relax.");

  if (flexLevel - restLevel < 20)
    Serial.println("# WARNING: flex barely above rest - check OUTPUT switch is on RAW and electrodes.");

  initFilters(restLevel);
  Serial.printf("# Servo follows: %s%s\n", FILTER_NAMES[DRIVE], ENABLE_SERVO ? "" : " (servo disabled)");

  // Column names. The viewer matches these names, so keep them as they are.
  Serial.println("t_ms,rect,rect_avg,ema,kf,akf,rms,bw,bay,ema_us,kf_us,akf_us,rms_us,bw_us,bay_us,fault,drive");
}

// =====================================================================
//  LOOP
//    Every 1 ms : read the sensor, check for faults, run all six filters.
//    Every 20 ms: move the servo (frozen during a fault, deadband applied).
//    Every 10 ms: queue one CSV line.
//    Always     : send whatever part of the queue USB can take right now.
// =====================================================================
void loop() {
  static unsigned long nextSample = micros();
  static unsigned long sampleCount = 0;     // = time in ms since streaming started (1 sample per ms)
  static unsigned long lastServo = 0, lastPrint = 0;
  static float rect = 0, rectSum = 0;
  static int rectN = 0;
  static int servoAngle = 0;

  // ---- 1 kHz sampling ----
  if ((long)(micros() - nextSample) >= 0) {
    nextSample += 1000;
    if ((long)(micros() - nextSample) > 5000) nextSample = micros() + 1000;   // fell far behind: resync

    int raw = analogRead(SENSOR_PIN);
    rect = fabs(raw - offset);
    checkFault(raw, rect);
    runFilters(rect);
    rectSum += rect; rectN++;
    sampleCount++;
  }

  // ---- servo, every 20 ms ----
  if (millis() - lastServo >= 20) {
    lastServo = millis();
    if (ENABLE_SERVO && !fault) {                       // during a fault the servo just holds still
      int target = toAngle(out[DRIVE]);
      if (abs(target - servoAngle) > DEADBAND_DEG) {    // ignore tiny changes
        servoAngle = target;
        servo.write(servoAngle);
      }
    }
  }

  // ---- one CSV line every 10 ms ----
  if (millis() - lastPrint >= PRINT_EVERY_MS && rectN > 0) {
    lastPrint = millis();
    float mhz = getCpuFrequencyMhz();
    float us[NUM_FILTERS];
    for (int i = 0; i < NUM_FILTERS; i++) { us[i] = cycles[i] / mhz / rectN; cycles[i] = 0; }   // avg µs per sample
    char line[200];
    int len = snprintf(line, sizeof(line),
      "%lu,%.1f,%.1f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%d,%d\n",
      sampleCount, rect, rectSum / rectN,
      out[0], out[1], out[2], out[3], out[4], out[5],
      us[0], us[1], us[2], us[3], us[4], us[5],
      fault ? 1 : 0, DRIVE);
    rectSum = 0; rectN = 0;
    if (len > 0 && len < (int)sizeof(line)) enqueue(line, len);
  }

  // ---- every 5 s, repeat the calibration values ----
  // so the viewer still gets them if it connected after calibration finished
  static unsigned long lastCalibMsg = 0;
  if (millis() - lastCalibMsg >= 5000) {
    lastCalibMsg = millis();
    char msg[96];
    int len = snprintf(msg, sizeof(msg), "# Rest level: %.1f   Flex level: %.1f\n", restLevel, flexLevel);
    if (len > 0 && len < (int)sizeof(msg)) enqueue(msg, len);
  }

  pumpSerial();
}
