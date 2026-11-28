// test_emg.cpp: first test for the four MyoWare 2.0 sensors.
//
// Reads each sensor's ENV output and prints all four as voltages, 100 lines a
// second, in the "name:value" format that tools/plot.py and the Arduino IDE's
// Serial Plotter both understand:
//
//   MyoWare1:0.084,MyoWare2:0.112,MyoWare3:0.061,MyoWare4:0.075,target:2.48,top:3.10
//
// "top" is the highest voltage the board can measure. "target" is where a hard
// squeeze should peak once the gain knob is set.

#include <Arduino.h>

#if defined(ARDUINO_ARCH_ESP32)
// XIAO ESP32S3: MyoWare 1 to 4 on D0, D1, D3 and D8 (GPIO 1, 2, 4 and 7).
// D2 is skipped on purpose: the chip checks it when it starts up.
static const uint8_t ENV_PIN[4] = {D0, D1, D3, D8};
static const float TOP_V = 3.10f;        // the ADC reads up to about 3.1 V
#else
// Arduino Uno: MyoWares powered from 5V, ENV on A0 to A3.
static const uint8_t ENV_PIN[4] = {A0, A1, A2, A3};
static const float TOP_V = 5.00f;
#endif

static const float TARGET_V = 0.8f * TOP_V;   // hard squeezes should peak here
static const uint32_t PERIOD_MS = 10;          // 100 lines a second
static const int AVERAGE = 4;                  // readings averaged per line

static float readVolts(uint8_t pin) {
  uint32_t sum = 0;
  for (int k = 0; k < AVERAGE; k++) {
#if defined(ARDUINO_ARCH_ESP32)
    sum += analogReadMilliVolts(pin);          // calibrated, in millivolts
#else
    sum += (uint32_t)analogRead(pin) * 5000UL / 1023UL;
#endif
  }
  return sum / (AVERAGE * 1000.0f);
}

void setup() {
  Serial.begin(115200);
}

void loop() {
  static uint32_t last = 0;
  uint32_t now = millis();
  if (now - last < PERIOD_MS) return;
  last = now;

  for (int i = 0; i < 4; i++) {
    Serial.print("MyoWare");
    Serial.print(i + 1);
    Serial.print(':');
    Serial.print(readVolts(ENV_PIN[i]), 3);
    Serial.print(',');
  }
  Serial.print("target:");
  Serial.print(TARGET_V, 2);
  Serial.print(",top:");
  Serial.println(TOP_V, 2);
}
