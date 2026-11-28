// test_imu.cpp: checks the GY-521 (MPU-6050) motion sensors.
//
// Every 5 seconds it scans the I2C bus and prints a status line starting with #,
// for example:
//
//   # I2C bus: 0x68 0x69 | wrist (0x68): found, chip ID 0x68 | back (0x69): found, chip ID 0x70
//
// In between, it prints each sensor's turn rate in degrees per second, 50 lines
// a second, in the same "name:value" format as test_emg:
//
//   wrist_x:0.4,wrist_y:-1.2,wrist_z:0.1,back_x:0.0,back_y:0.3,back_z:-0.2
//
// Hold a sensor still and its numbers sit near 0. Turn it and one of them jumps.
// A missing sensor reads 0.

#include <Arduino.h>
#include <Wire.h>

static const int SDA_PIN = D4;                 // GPIO5
static const int SCL_PIN = D5;                 // GPIO6
static const uint32_t I2C_HZ = 100000;         // slow and safe for the long back cable
static const uint8_t WRIST = 0x68;             // AD0 left unconnected
static const uint8_t BACK = 0x69;              // AD0 bridged to VCC
static const float LSB_PER_DPS = 65.5f;        // gyro counts per degree/s at ±500 °/s

static bool haveWrist = false;
static bool haveBack = false;

static void writeReg(uint8_t addr, uint8_t reg, uint8_t val) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

// Returns the chip ID, or -1 if nothing answered. A genuine MPU-6050 says 0x68.
// Many GY-521 boards carry a look-alike that says 0x70, 0x72 or 0x98: it works the same.
static int chipId(uint8_t addr) {
  Wire.beginTransmission(addr);
  Wire.write(0x75);                            // WHO_AM_I
  if (Wire.endTransmission(false) != 0) return -1;
  if (Wire.requestFrom(addr, (uint8_t)1) != 1) return -1;
  return Wire.read();
}

// Same settings as the main firmware.
static void setUp(uint8_t addr) {
  writeReg(addr, 0x6B, 0x01);                  // wake up, clock from the gyro
  writeReg(addr, 0x1A, 0x03);                  // low-pass filter, about 44 Hz
  writeReg(addr, 0x19, 9);                     // 1 kHz / (1 + 9) = 100 Hz
  writeReg(addr, 0x1B, 0x08);                  // gyro ±500 °/s
  writeReg(addr, 0x1C, 0x08);                  // accelerometer ±4 g
}

static bool readGyro(uint8_t addr, float dps[3]) {
  Wire.beginTransmission(addr);
  Wire.write(0x43);                            // GYRO_XOUT_H
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(addr, (uint8_t)6) != 6) return false;
  for (int i = 0; i < 3; i++) {
    uint8_t hi = Wire.read();                  // two separate reads: the order matters
    uint8_t lo = Wire.read();
    dps[i] = (int16_t)((hi << 8) | lo) / LSB_PER_DPS;
  }
  return true;
}

// Scan the bus, (re)start whichever sensors answer, and print one status line.
static void checkBus() {
  String line = "# I2C bus:";
  int found = 0;
  for (uint8_t a = 1; a < 127; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) {
      char buf[8];
      snprintf(buf, sizeof buf, " 0x%02X", a);
      line += buf;
      found++;
    }
  }
  if (found == 0) line += " nothing answered, check VCC, GND, SDA (D4) and SCL (D5)";

  const uint8_t addr[2] = {WRIST, BACK};
  const char* name[2] = {"wrist", "back"};
  bool* have[2] = {&haveWrist, &haveBack};
  for (int s = 0; s < 2; s++) {
    int id = chipId(addr[s]);
    char buf[64];
    if (id < 0) {
      snprintf(buf, sizeof buf, " | %s (0x%02X): not found", name[s], addr[s]);
    } else {
      setUp(addr[s]);
      snprintf(buf, sizeof buf, " | %s (0x%02X): found, chip ID 0x%02X", name[s], addr[s], id);
    }
    *have[s] = id >= 0;
    line += buf;
  }
  Serial.println(line);
}

void setup() {
  Serial.begin(115200);
  Wire.begin(SDA_PIN, SCL_PIN, I2C_HZ);
  delay(500);
  checkBus();
}

void loop() {
  static uint32_t lastLine = 0;
  static uint32_t lastScan = 0;
  uint32_t now = millis();

  if (now - lastScan >= 5000) {                // sensors can be plugged in while it runs
    lastScan = now;
    checkBus();
  }
  if (now - lastLine < 20) return;             // 50 lines a second
  lastLine = now;

  float w[3] = {0, 0, 0};
  float b[3] = {0, 0, 0};
  if (haveWrist && !readGyro(WRIST, w)) haveWrist = false;
  if (haveBack && !readGyro(BACK, b)) haveBack = false;
  Serial.printf("wrist_x:%.1f,wrist_y:%.1f,wrist_z:%.1f,back_x:%.1f,back_y:%.1f,back_z:%.1f\n",
                w[0], w[1], w[2], b[0], b[1], b[2]);
}
