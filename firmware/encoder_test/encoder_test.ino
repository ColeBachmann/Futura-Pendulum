// Stepper + AS5600 magnetic encoder test (ESP32)
// Serial Monitor at 115200 baud. Prints the pendulum angle 10 times a second.
//
//   l  -> arm 10 deg left          r  -> arm 10 deg right
//   h  -> let the pendulum hang still, then press h: sets "hanging" as the reference,
//         after that alpha = 0 deg when the pendulum points straight UP
//   p  -> pause / resume printing
//
// AS5600 wiring:  VCC -> 3V3,  GND -> GND,  SDA -> GPIO22,  SCL -> GPIO21
//                 DIR pin on the AS5600 -> GND (sets which way counts up)
// No extra libraries needed.

#include <Wire.h>

// ---------------- stepper (same as stepper_lr) ----------------
const int STEP_PIN = 18;
const int DIR_PIN  = 19;
const int EN_PIN   = 23;                                 // LOW = driver on
const int STEPS_10_DEG = 200 * 16 * 10 / 360;            // 88 steps

// ---------------- AS5600 ----------------
const int SDA_PIN = 22;
const int SCL_PIN = 21;
const uint8_t AS5600_ADDR = 0x36;
const uint8_t REG_STATUS  = 0x0B;   // bit5 MD magnet detected, bit4 ML too weak, bit3 MH too strong
const uint8_t REG_RAW     = 0x0C;   // 12-bit raw angle, 0..4095
const uint8_t REG_AGC     = 0x1A;   // gain: ~128 ideal (3.3 V), near 0 = magnet too close, near 255 = too far

float hangDeg = NAN;        // encoder angle when hanging still (set with 'h')
bool  printing = true;

int readReg16(uint8_t reg) {
  Wire.beginTransmission(AS5600_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return -1;
  if (Wire.requestFrom(AS5600_ADDR, (uint8_t)2) != 2) return -1;
  int hi = Wire.read(), lo = Wire.read();
  return ((hi << 8) | lo) & 0x0FFF;
}

int readReg8(uint8_t reg) {
  Wire.beginTransmission(AS5600_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return -1;
  if (Wire.requestFrom(AS5600_ADDR, (uint8_t)1) != 1) return -1;
  return Wire.read();
}

float wrapDeg(float a) {            // -> (-180, 180]
  while (a > 180) a -= 360;
  while (a <= -180) a += 360;
  return a;
}

void turn(int steps) {
  for (int i = 0; i < steps; i++) {
    digitalWrite(STEP_PIN, HIGH);
    delayMicroseconds(5);
    digitalWrite(STEP_PIN, LOW);
    delayMicroseconds(1000);
  }
}

void printMagnetStatus() {
  int st = readReg8(REG_STATUS), agc = readReg8(REG_AGC);
  if (st < 0) { Serial.println("AS5600 NOT FOUND - check SDA/SCL wiring, 3V3 and GND"); return; }
  Serial.printf("magnet: %s%s%s  (AGC %d, ideal ~128)\n",
                (st & 0x20) ? "detected" : "NOT detected",
                (st & 0x10) ? ", too WEAK/far" : "",
                (st & 0x08) ? ", too STRONG/close" : "", agc);
}

void setup() {
  Serial.begin(115200);
  pinMode(STEP_PIN, OUTPUT);
  pinMode(DIR_PIN, OUTPUT);
  pinMode(EN_PIN, OUTPUT);
  digitalWrite(EN_PIN, LOW);

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);           // fast mode: one angle read takes ~0.1 ms
  delay(100);

  Serial.println("\nStepper + AS5600 test.  l / r = arm 10 deg,  h = set hanging reference,  p = pause");
  printMagnetStatus();
}

void loop() {
  if (Serial.available()) {
    char c = Serial.read();
    if (c == 'l')      { digitalWrite(DIR_PIN, LOW);  turn(STEPS_10_DEG); Serial.println("arm left 10 deg"); }
    else if (c == 'r') { digitalWrite(DIR_PIN, HIGH); turn(STEPS_10_DEG); Serial.println("arm right 10 deg"); }
    else if (c == 'p') { printing = !printing; }
    else if (c == 'h') {
      int raw = readReg16(REG_RAW);
      if (raw >= 0) {
        hangDeg = raw * 360.0f / 4096.0f;
        Serial.printf("hanging reference set at %.2f deg - alpha is now 0 when straight up\n", hangDeg);
      }
    }
  }

  static uint32_t lastPrint = 0, lastStatus = 0;
  static float lastDeg = NAN;
  static long  turns = 0;

  if (millis() - lastPrint >= 100) {           // 10 Hz
    lastPrint = millis();
    int raw = readReg16(REG_RAW);
    if (raw < 0) {
      if (printing) Serial.println("encoder read failed (I2C) - check wiring");
      return;
    }
    float deg = raw * 360.0f / 4096.0f;
    if (!isnan(lastDeg)) {                     // count full turns so the angle doesn't jump at 360 -> 0
      if (deg - lastDeg > 180) turns--;
      else if (lastDeg - deg > 180) turns++;
    }
    float speed = isnan(lastDeg) ? 0 : wrapDeg(deg - lastDeg) / 0.1f;   // deg/s (rough, 10 Hz)
    lastDeg = deg;

    if (printing) {
      Serial.printf("raw %4d  angle %6.2f deg  turns %ld  speed %7.1f deg/s", raw, deg, turns, speed);
      if (!isnan(hangDeg))
        Serial.printf("  alpha %7.2f deg (0 = up)", wrapDeg(deg - hangDeg - 180.0f));
      Serial.println();
    }
  }

  if (millis() - lastStatus >= 5000) {         // re-check the magnet every 5 s
    lastStatus = millis();
    int st = readReg8(REG_STATUS);
    if (st >= 0 && (!(st & 0x20) || (st & 0x18))) printMagnetStatus();
  }
}
