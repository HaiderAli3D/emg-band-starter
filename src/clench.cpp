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

  // emg1..N, then level1..N, then clench and top. Each piece is under 20 bytes.
  char buf[32 + NCH * 40];
  int n = 0;
  for (int i = 0; i < NCH; i++) n += snprintf(buf + n, sizeof buf - n, "emg%d:%.3f,", i + 1, volts[i]);
  for (int i = 0; i < NCH; i++) n += snprintf(buf + n, sizeof buf - n, "level%d:%.2f,", i + 1, levels[i]);
  n += snprintf(buf + n, sizeof buf - n, "clench:%d,top:%.2f\n", clench.on ? 1 : 0, TOP_V);
  if (n > (int)sizeof buf - 1) n = (int)sizeof buf - 1;
  sendLine(buf, n);
  if (changed) say("# clench %s t=%lu", clench.on ? "ON" : "OFF", (unsigned long)nowMs);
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

// The only command so far: c (or C) restarts calibration.
static void readCommands() {
  while (Serial.available() > 0) {
    int c = Serial.read();
    if (c == 'c' || c == 'C') startCalibration();
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(LED_PIN, OUTPUT);
  setLed(false);
  say("# clench detector (%d sensors). Press c in the plot window to calibrate.", NCH);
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
