// clench.cpp: three MyoWare 2 sensors stream, and the two flexors detect a fist.
//
// D0 and D1 sit on the finger flexors (palm side), D3 on the extensors (back of
// the forearm). Samples each ENV pin 500 times a second, averages 5 samples into
// each output line (100 lines a second) and scales each to 0..1 against its own
// calibrated rest and max. "clench" turns on and off with hysteresis on the higher
// of the two flexor levels; the extensor is streamed for tools/pinch.py but does
// not count towards a clench. The onboard LED shows the result. Every line uses
// the same "name:value" format as test_emg, so tools/plot.py can draw it:
//
//   emg1:0.071,emg2:0.120,emg3:0.090,level1:0.00,level2:0.01,level3:0.00,clench:0,top:3.10
//
// Lines starting with # are status messages, for example "# clench ON t=10234".
//
// Calibration runs once at power-up and again whenever the board receives the
// letter c (press c in the plot.py window): relax for 3 s, then clench hard for 3 s.
//
// Later, the same pieces scale up: add D8 to ENV_PINS, the
// Detector reused for each gesture rule, and onSample() as the place to send
// 500 Hz binary frames. Serial also works unchanged under TinyUSB (USB_MODE=0).

#include <Arduino.h>
#include <Wire.h>
#include <Preferences.h>
#include <algorithm>
#include <stdarg.h>

// ---- Detection thresholds (tune these; tools/clench_stats.py can suggest values)
static const float ON_LEVEL = 0.40f;       // clench turns ON above this level...
static const float OFF_LEVEL = 0.25f;      // ...and OFF again below this one
static const uint32_t HOLD_MS = 80;        // level must stay above ON_LEVEL this long first

// ---- Pins
// MyoWare 1, 2 (flexors) and 3 (extensor) ENV: GPIO1, GPIO2, GPIO4, all on ADC1
static const uint8_t ENV_PINS[] = {D0, D1, D3};
static const int NCH = sizeof ENV_PINS / sizeof ENV_PINS[0];
static const int FLEXORS = 2;              // the first two decide "clench"
static const uint8_t LED_PIN = LED_BUILTIN;  // GPIO21, the user LED, lit when driven LOW

// ---- Timing
static const uint32_t SAMPLE_US = 2000;    // one ADC sample every 2 ms = 500 Hz
static const int SAMPLES_PER_LINE = 5;     // 500 Hz / 5 = 100 lines a second
static const uint32_t MAX_LAG_US = 20000;  // further behind than this: skip ahead, no burst

// ---- Calibration
static const int CAL_LINES = 300;          // 3 s at 100 lines a second, per phase
static const float MIN_SPAN_V = 0.5f;      // a hard clench must rise at least this far
static const float TOP_V = 3.10f;          // highest voltage the ADC can read
static const float DEFAULT_REST_V = 0.0f;  // used until the first good calibration
static const float DEFAULT_MAX_V = 2.48f;  // where the gain knob should put a hard clench

// One MyoWare.
struct Channel {
  uint32_t sumMv = 0;                      // running sum of this line's samples
  float rest = DEFAULT_REST_V;             // relaxed level, volts
  float max = DEFAULT_MAX_V;               // hard clench level, volts

  // (v - rest) / (max - rest), clamped to 0..1
  float scale(float volts) const {
    float level = (volts - rest) / (max - rest);
    return level < 0 ? 0 : (level > 1 ? 1 : level);
  }
};

// Hysteresis plus a hold time. ON needs the level above ON_LEVEL for HOLD_MS in
// a row (a dip restarts the timer); OFF happens as soon as it drops below
// OFF_LEVEL. The gap between the two stops flicker near a single threshold.
// Later each gesture rule (fist, pinch, open) gets its own Detector.
struct Detector {
  float onLevel = ON_LEVEL;
  float offLevel = OFF_LEVEL;
  uint32_t holdMs = HOLD_MS;
  bool on = false;
  bool pending = false;                    // above onLevel, waiting out holdMs
  uint32_t sinceMs = 0;

  void reset() { on = pending = false; }

  // Returns true when the state changes.
  bool update(float level, uint32_t nowMs) {
    if (on) {
      if (level >= offLevel) return false;
      on = false;
      return true;
    }
    if (level <= onLevel) {
      pending = false;
      return false;
    }
    if (!pending) {
      pending = true;
      sinceMs = nowMs;
    }
    if (nowMs - sinceMs < holdMs) return false;
    on = true;
    pending = false;
    return true;
  }
};

// ---- Motion sensors: two MPU-6050 (GY-521) on I2C, SDA D4 and SCL D5 --------
//
// "shake" means the hand shakes while the upper arm stays still. Each sensor
// gets a shake score: its acceleration (in g) and turn rate (200 deg/s counts
// as 1 g) with gravity and slow movement removed, as a running RMS over about
// 0.2 s. Then
//
//   relative = hand - bicepK * bicep
//
// When the whole arm shakes, the hand still moves a bit more than the bicep,
// so bicepK (about 2) makes arm shaking cancel out and only a shaking hand is
// left. The relative score goes through a Detector like the clench does.
// The shake calibration (send s) measures bicepK and the ON/OFF thresholds for
// your arm and keeps them in flash; the values below are used until then.
static void say(const char* fmt, ...) __attribute__((format(printf, 1, 2)));   // defined below

static const int SDA_PIN = D4;             // GPIO5
static const int SCL_PIN = D5;             // GPIO6
static const uint32_t I2C_HZ = 100000;     // slow and safe for the long bicep cable (about 3 ms per line)
static const uint8_t HAND_ADDR = 0x68;     // AD0 unconnected (swap these two if
static const uint8_t BICEP_ADDR = 0x69;    // AD0 bridged to VCC  the plot shows it backwards)
static const float SHAKE_ON = 0.50f;       // relative score to turn shake ON...
static const float SHAKE_OFF = 0.30f;      // ...and OFF again (both until calibrated)
static const uint32_t SHAKE_HOLD_MS = 150; // must shake this long first
static const float BICEP_K = 2.0f;         // until calibrated
static const float GYRO_PER_G = 200.0f;    // deg/s that count as much as 1 g
static const float SLOW = 0.02f;           // high-pass: removes movement slower than about 0.3 Hz
static const float FAST = 0.05f;           // RMS smoothing, about 0.2 s
static const float GRAV = 0.15f;           // gravity smoothing, about 70 ms

struct Imu {
  const char* name;
  uint8_t addr;
  bool ok = false;
  uint32_t retryMs = 0;
  bool primed = false;
  float slow[6] = {0, 0, 0, 0, 0, 0};      // slow average of each axis
  float energy = 0;                        // running mean square of the fast part
  float grav[3] = {0, 0, 0};               // smoothed accelerometer: which way is down

  float shake() const { return sqrtf(energy); }

  static void writeReg(uint8_t addr, uint8_t reg, uint8_t val) {
    Wire.beginTransmission(addr);
    Wire.write(reg);
    Wire.write(val);
    Wire.endTransmission();
  }

  bool start() {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() != 0) return false;
    writeReg(addr, 0x6B, 0x01);            // wake up, clock from the gyro
    writeReg(addr, 0x1A, 0x03);            // low-pass filter, about 44 Hz
    writeReg(addr, 0x1B, 0x08);            // gyro +-500 deg/s (65.5 counts per deg/s)
    writeReg(addr, 0x1C, 0x08);            // accelerometer +-4 g (8192 counts per g)
    primed = false;
    energy = 0;
    return true;
  }

  // Accel x, y, z in g and gyro x, y, z in deg/s, in one burst.
  bool read(float out[6]) {
    Wire.beginTransmission(addr);
    Wire.write(0x3B);                      // ACCEL_XOUT_H; temperature sits in the middle
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom(addr, (uint8_t)14) != 14) return false;
    int16_t raw[7];
    for (int i = 0; i < 7; i++) {
      uint8_t hi = Wire.read();
      uint8_t lo = Wire.read();
      raw[i] = (int16_t)((hi << 8) | lo);
    }
    for (int i = 0; i < 3; i++) out[i] = raw[i] / 8192.0f;
    for (int i = 0; i < 3; i++) out[3 + i] = raw[4 + i] / 65.5f;
    return true;
  }

  // Runs 100 times a second. Reconnects every 2 s if the sensor is missing.
  void update(uint32_t nowMs) {
    if (!ok) {
      if ((int32_t)(nowMs - retryMs) < 0) return;
      retryMs = nowMs + 2000;
      ok = start();
      if (ok) say("# %s IMU (0x%02X): found", name, addr);
      return;
    }
    float v[6];
    if (!read(v)) {
      ok = false;
      energy = 0;
      retryMs = nowMs + 2000;
      say("# %s IMU (0x%02X): lost, check its wires", name, addr);
      return;
    }
    // Gravity direction in g (accelerometer smoothed over about 70 ms): tools/arm.py
    // turns it into arm angles.
    for (int i = 0; i < 3; i++) grav[i] += primed ? GRAV * (v[i] - grav[i]) : v[i] - grav[i];
    float sum = 0;
    for (int i = 0; i < 6; i++) {
      float x = i < 3 ? v[i] : v[i] / GYRO_PER_G;
      if (!primed) slow[i] = x;
      slow[i] += SLOW * (x - slow[i]);
      float fast = x - slow[i];
      sum += fast * fast;
    }
    primed = true;
    energy += FAST * (sum - energy);
  }
};

static Imu hand = {"hand", HAND_ADDR};
static Imu bicep = {"bicep", BICEP_ADDR};
static Detector shake = {SHAKE_ON, SHAKE_OFF, SHAKE_HOLD_MS};
static float bicepK = BICEP_K;

enum Phase { RUN, RELAX, CLENCH };

static Channel ch[NCH];
static Detector clench;
static Phase phase = RUN;
static float calBuf[NCH][CAL_LINES];       // one phase of 100 Hz readings per channel, volts
static int calCount = 0;
static float calRest[NCH];                 // result of the relax phase
static uint32_t nextUs = 0;                // when the next sample is due
static int samples = 0;                    // samples summed into the current line

// Sends one whole line, or drops it if the USB buffer is full. A plain
// Serial.print can block for up to 2 s when nothing on the laptop is reading
// the port, which would stall sampling.
static void sendLine(const char* buf, int len) {
  if (len <= 0) return;
  if (Serial.availableForWrite() >= len) Serial.write((const uint8_t*)buf, (size_t)len);
}

// printf-style status line; adds the newline.
static void say(const char* fmt, ...) __attribute__((format(printf, 1, 2)));
static void say(const char* fmt, ...) {
  char buf[128];
  va_list args;
  va_start(args, fmt);
  int n = vsnprintf(buf, sizeof buf - 1, fmt, args);
  va_end(args);
  if (n < 0) return;
  if (n > (int)sizeof buf - 2) n = (int)sizeof buf - 2;   // keep room for "\n"
  buf[n++] = '\n';
  sendLine(buf, n);
}

static void setLed(bool lit) {
  digitalWrite(LED_PIN, lit ? LOW : HIGH);   // active low
}

// The value below which a fraction p of the buffer lies (reorders the buffer).
// The median (p = 0.5) and 95th percentile ignore a stray spike, unlike min/max.
static float percentile(float* buf, int n, float p) {
  int k = (int)(p * (n - 1) + 0.5f);
  std::nth_element(buf, buf + k, buf + n);
  return buf[k];
}

static void startCalibration() {
  phase = RELAX;
  calCount = 0;
  clench.reset();                          // forget any clench in progress
  say("# relax...");
}

// Feeds one 100 Hz reading per channel into the calibration in progress.
static void calibrateStep(const float* volts) {
  for (int i = 0; i < NCH; i++) calBuf[i][calCount] = volts[i];
  if (++calCount < CAL_LINES) {
    if (calCount % 100 == 0) say("# %d s left", (CAL_LINES - calCount) / 100);
    return;
  }
  calCount = 0;
  if (phase == RELAX) {
    for (int i = 0; i < NCH; i++) calRest[i] = percentile(calBuf[i], CAL_LINES, 0.5f);
    phase = CLENCH;
    say("# clench hard...");
    return;
  }
  phase = RUN;
  // Each channel passes or fails on its own; a failed one keeps its old values.
  for (int i = 0; i < NCH; i++) {
    // The clench phase starts while the user is still reacting, so take the
    // 95th percentile rather than the average: only the top 5% must be a real clench.
    float calMax = percentile(calBuf[i], CAL_LINES, 0.95f);
    if (calMax - calRest[i] < MIN_SPAN_V) {
      say("# emg%d calibration failed: clench only %.2f V above rest. Check pads and gain, then press c",
          i + 1, calMax - calRest[i]);
      continue;
    }
    ch[i].rest = calRest[i];
    ch[i].max = calMax;
    say("# emg%d calibrated: rest %.3f V, max %.3f V", i + 1, calRest[i], calMax);
    if (calMax >= TOP_V - 0.05f)
      say("# emg%d max is at the top of the range: turn its gain knob down a little, then press c", i + 1);
  }
}

// ---- Shake calibration (send s): 4 s still, 4 s hand only, 4 s whole arm.
// It never fails: with poor data it still picks values, leaning towards not
// triggering, and says how well they separate hand shaking from the rest.
static const int SCAL_LINES = 400;         // 4 s per step
static const int SCAL_SKIP = 50;           // ignore the first 0.5 s of each step
static const int SCAL_N = SCAL_LINES - SCAL_SKIP;
enum ShakeStep { SC_OFF, SC_STILL, SC_HAND, SC_ARM };
static ShakeStep scal = SC_OFF;
static int scalCount = 0;
static bool scalMissing = false;           // an IMU dropped out during calibration
static float scalHand[3][SCAL_N];
static float scalBicep[3][SCAL_N];
static int scalN[3];                       // good readings stored per step
static float scalTmp[3 * SCAL_N];
static Preferences prefs;

static void loadShake() {
  prefs.begin("shake", true);
  bicepK = prefs.getFloat("k", BICEP_K);
  shake.onLevel = prefs.getFloat("on", SHAKE_ON);
  shake.offLevel = prefs.getFloat("off", SHAKE_OFF);
  bool saved = prefs.isKey("k");
  prefs.end();
  say("# shake settings (%s): bicepK %.1f, on %.2f, off %.2f. Press s to calibrate.",
      saved ? "calibrated" : "defaults", bicepK, shake.onLevel, shake.offLevel);
}

static void startShakeCal() {
  scal = SC_STILL;
  scalCount = 0;
  scalMissing = false;
  scalN[0] = scalN[1] = scalN[2] = 0;
  shake.reset();
  say("# shake calibration: keep your whole arm STILL...");
}

// Fraction of the n relative scores in buf that are above level.
static float fractionAbove(const float* buf, int n, float level) {
  int k = 0;
  for (int i = 0; i < n; i++) k += buf[i] > level;
  return (float)k / n;
}

static void finishShakeCal() {
  scal = SC_OFF;
  const int ENOUGH = 50;                   // 0.5 s of good readings per step
  int ns = scalN[0], nh = scalN[1], na = scalN[2];
  if (nh < ENOUGH) {
    say("# shake calibration: the hand step had no readings with both IMUs connected. Settings unchanged; check the wires and press s");
    return;
  }

  // bicepK: try 0.5 to 8 and keep the one that catches the most hand shaking
  // while ignoring 95% of keeping still and of whole-arm shaking.
  static float sorted[SCAL_N];             // percentile() reorders, so work on a copy
  float k = BICEP_K;
  float bestCaught = -1;
  for (float tryK = 0.5f; tryK <= 8.01f; tryK += 0.5f) {
    float lowK = 0.05f;
    for (int st = 0; st < 3; st += 2) {    // still (0) and whole arm (2)
      if (scalN[st] < ENOUGH) continue;
      for (int i = 0; i < scalN[st]; i++) sorted[i] = scalHand[st][i] - tryK * scalBicep[st][i];
      float p = percentile(sorted, scalN[st], 0.95f);
      if (p > lowK) lowK = p;
    }
    int above = 0;
    for (int i = 0; i < nh; i++) above += scalHand[1][i] - tryK * scalBicep[1][i] > lowK;
    float caught = (float)above / nh;
    if (caught > bestCaught + 0.02f) {     // prefer the smaller K unless clearly better
      bestCaught = caught;
      k = tryK;
    }
  }

  // Relative scores per step: still, hand only, whole arm.
  float* rs = scalTmp;
  float* rh = scalTmp + SCAL_N;
  float* ra = scalTmp + 2 * SCAL_N;
  for (int i = 0; i < ns; i++) rs[i] = scalHand[0][i] - k * scalBicep[0][i];
  for (int i = 0; i < nh; i++) rh[i] = scalHand[1][i] - k * scalBicep[1][i];
  for (int i = 0; i < na; i++) ra[i] = scalHand[2][i] - k * scalBicep[2][i];
  float low = 0.05f;                       // the highest "not shaking" level seen
  if (ns >= ENOUGH) {
    memcpy(sorted, rs, ns * sizeof(float));
    low = percentile(sorted, ns, 0.95f);
  }
  if (na >= ENOUGH) {
    memcpy(sorted, ra, na * sizeof(float));
    float lowArm = percentile(sorted, na, 0.95f);
    if (lowArm > low) low = lowArm;
  }
  memcpy(sorted, rh, nh * sizeof(float));
  float high = percentile(sorted, nh, 0.3f);   // most hand shaking is above this
  float mid = percentile(sorted, nh, 0.5f);

  float on, off;
  if (high - low >= 0.1f) {                // clear gap: aim between the two
    on = low + 0.5f * (high - low);
    off = low + 0.25f * (high - low);
  } else if (mid > low) {                  // overlap: still catch the stronger half
    on = 0.5f * (low + mid);
    off = low;
  } else {                                 // poor: just above the still/arm level
    on = low + 0.05f;
    off = low + 0.02f;
  }
  if (on < 0.10f) on = 0.10f;              // never trigger on sensor noise
  if (off > 0.7f * on) off = 0.7f * on;
  if (off < 0.05f) off = 0.05f;

  bicepK = k;
  shake.onLevel = on;
  shake.offLevel = off;
  prefs.begin("shake", false);
  prefs.putFloat("k", k);
  prefs.putFloat("on", on);
  prefs.putFloat("off", off);
  prefs.end();

  int caught = (int)(100 * fractionAbove(rh, nh, on) + 0.5f);
  int armOk = na ? (int)(100 * (1 - fractionAbove(ra, na, on)) + 0.5f) : 0;
  int stillOk = ns ? (int)(100 * (1 - fractionAbove(rs, ns, on)) + 0.5f) : 0;
  int worst = caught < armOk ? caught : armOk;
  if (stillOk < worst) worst = stillOk;
  const char* rating = worst >= 85 ? "good" : worst >= 60 ? "fair" : "poor, press s to try again";
  say("# shake calibrated (%s): catches %d%% of hand shaking, ignores %d%% of arm shaking and %d%% of keeping still",
      rating, caught, armOk, stillOk);
  say("# shake settings saved: bicepK %.1f, on %.2f, off %.2f", k, on, off);
  if (scalMissing) say("# an IMU dropped out during calibration: those moments were left out. Check the wires");
}

// Feeds one 100 Hz pair of shake scores into the shake calibration.
static void shakeCalStep(float h, float b) {
  if (!hand.ok || !bicep.ok) scalMissing = true;
  int step = scal - SC_STILL;
  // Only moments with both IMUs connected count: a missing sensor reads 0, which
  // would look like a perfectly still arm.
  if (scalCount >= SCAL_SKIP && hand.ok && bicep.ok) {
    scalHand[step][scalN[step]] = h;
    scalBicep[step][scalN[step]] = b;
    scalN[step]++;
  }
  if (++scalCount < SCAL_LINES) {
    if (scalCount % 100 == 0) say("# %d s left", (SCAL_LINES - scalCount) / 100);
    return;
  }
  scalCount = 0;
  if (scal == SC_STILL) {
    scal = SC_HAND;
    say("# shake only your HAND (loose wrist), keep the upper arm still...");
  } else if (scal == SC_HAND) {
    scal = SC_ARM;
    say("# now shake your WHOLE ARM from the shoulder...");
  } else {
    finishShakeCal();
  }
}

// Runs 100 times a second with the averaged reading of each channel.
static void onLine(const float* volts) {
  uint32_t nowMs = millis();
  float levels[NCH];
  float level = 0;                         // a fist uses both flexors: take the stronger one
  for (int i = 0; i < NCH; i++) {
    levels[i] = ch[i].scale(volts[i]);
    if (i < FLEXORS && levels[i] > level) level = levels[i];
  }
  bool changed = false;

  if (phase == RUN) {
    changed = clench.update(level, nowMs);
    setLed(clench.on);
  } else {
    calibrateStep(volts);
    setLed(phase == CLENCH && (calCount / 25) % 2 == 0);   // 2 Hz blink: clench now
  }

  // Motion: hand-only shaking, relative to the bicep.
  hand.update(nowMs);
  bicep.update(nowMs);
  float relative = hand.shake() - bicepK * bicep.shake();
  // Without the bicep we can't tell hand shaking from arm shaking, so no shake.
  bool both = hand.ok && bicep.ok && scal == SC_OFF;
  bool shakeChanged = both && shake.update(relative, nowMs);
  if (scal != SC_OFF) {
    shakeCalStep(hand.shake(), bicep.shake());
    if (scal != SC_STILL) setLed((scalCount / 12) % 2 == 0);   // fast blink: shake now
  }
  if (!both && shake.on) {
    shake.reset();
    shakeChanged = true;
  }

  // emg1..N, level1..N, then the motion scores, gravity directions (hg = hand,
  // bg = bicep), clench, shake and top. Each piece is under 20 bytes.
  char buf[200 + NCH * 40];
  int n = 0;
  for (int i = 0; i < NCH; i++) n += snprintf(buf + n, sizeof buf - n, "emg%d:%.3f,", i + 1, volts[i]);
  for (int i = 0; i < NCH; i++) n += snprintf(buf + n, sizeof buf - n, "level%d:%.2f,", i + 1, levels[i]);
  n += snprintf(buf + n, sizeof buf - n, "hand:%.2f,bicep:%.2f,", hand.shake(), bicep.shake());
  n += snprintf(buf + n, sizeof buf - n, "hgx:%.2f,hgy:%.2f,hgz:%.2f,bgx:%.2f,bgy:%.2f,bgz:%.2f,",
                hand.grav[0], hand.grav[1], hand.grav[2], bicep.grav[0], bicep.grav[1], bicep.grav[2]);
  n += snprintf(buf + n, sizeof buf - n, "clench:%d,shake:%d,top:%.2f\n",
                clench.on ? 1 : 0, shake.on ? 1 : 0, TOP_V);
  if (n > (int)sizeof buf - 1) n = (int)sizeof buf - 1;
  sendLine(buf, n);
  if (changed) say("# clench %s t=%lu", clench.on ? "ON" : "OFF", (unsigned long)nowMs);
  if (shakeChanged) say("# shake %s t=%lu", shake.on ? "ON" : "OFF", (unsigned long)nowMs);
}

// Runs 500 times a second with one raw sample per channel. Later: send the binary frame here.
static void onSample(const int32_t* mv) {
  for (int i = 0; i < NCH; i++) ch[i].sumMv += (uint32_t)(mv[i] > 0 ? mv[i] : 0);
  if (++samples < SAMPLES_PER_LINE) return;
  float volts[NCH];
  for (int i = 0; i < NCH; i++) {
    volts[i] = ch[i].sumMv / (SAMPLES_PER_LINE * 1000.0f);
    ch[i].sumMv = 0;
  }
  samples = 0;
  onLine(volts);
}

// Commands: c recalibrates the clench, s calibrates shaking.
static void readCommands() {
  while (Serial.available() > 0) {
    int c = Serial.read();
    if (c == 'c' || c == 'C') startCalibration();
    if (c == 's' || c == 'S') startShakeCal();
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(LED_PIN, OUTPUT);
  setLed(false);
  Wire.begin(SDA_PIN, SCL_PIN, I2C_HZ);
  Wire.setTimeOut(5);                      // a missing sensor must not stall sampling
  say("# clench detector (%d sensors). Press c in the plot window to calibrate.", NCH);
  loadShake();
  startCalibration();                      // also runs on a power bank, with no laptop
  nextUs = micros();
}

void loop() {
  readCommands();

  uint32_t now = micros();
  // Signed difference: still right when micros() wraps around after 71 minutes.
  if ((int32_t)(now - nextUs) < 0) return;   // next sample not due yet
  if (now - nextUs > MAX_LAG_US) nextUs = now;  // fell far behind: restart the schedule
  nextUs += SAMPLE_US;

  int32_t mv[NCH];
  for (int i = 0; i < NCH; i++) mv[i] = analogReadMilliVolts(ENV_PINS[i]);   // calibrated millivolts
  onSample(mv);
}
