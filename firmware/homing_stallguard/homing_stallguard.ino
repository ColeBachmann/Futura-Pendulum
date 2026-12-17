// Futura pendulum - startup homing with TMC2209 StallGuard
// ========================================================
// There is ONE nub. At startup the arm runs left into one face of it, then all the way round
// to the right into its other face. The driver's load reading (SG_RESULT) shows each stall.
// The midpoint - directly opposite the nub - becomes 0 (negative = left, positive = right).
// Expect a range of roughly 360 deg minus the nub's width. Much less than ~300 deg means something
// else (e.g. the encoder cable) is stopping the arm.
// The working range is then +/-(half the range - MARGIN_DEG), and moves outside it are refused.
//
// Libraries (Arduino IDE -> Tools -> Manage Libraries):
//   TMCStepper       by teemuatlut
//   FastAccelStepper by gin66        (step pulses generated in hardware, with exact position count)
//
// Wiring: STEP 18, DIR 19, EN 23, driver RX/PDN pin -> GPIO16, and -> 1k -> GPIO17.
//
// Pendulum encoder (AS5600, SDA 22 / SCL 21): after homing the sketch waits for the pendulum to hang
// still and records that angle, so from then on alpha = 0 deg means straight UP (+/-180 = hanging).
// Signs (same as the simulation): arm positive = counterclockwise seen from above ('r');
// pendulum positive = tipping to your LEFT when you stand outside looking along the arm at the motor.
//
// Serial Monitor 115200, "Newline":
//   l / r  jog 10 deg       L / R  jog 1 deg       0  back to centre
//   h      home again       p      print status     d  toggle printing of the load readings
//   e      start / stop streaming arm + pendulum angles (10 per second)
//   z      re-zero the pendulum: let it hang still, then press z
//
// Why a small overshoot doesn't matter: the arm presses a few degrees "into" each nub before the
// stall is detected. It does that equally at both ends, so the MIDPOINT is still correct - only
// the measured range comes out a few degrees long, which the margin covers.

#include <TMCStepper.h>
#include <FastAccelStepper.h>
#include <Preferences.h>
#include <Wire.h>

// ---------------- pins ----------------
const int STEP_PIN = 18;
const int DIR_PIN  = 19;
const int EN_PIN   = 23;      // LOW = driver on
const int UART_RX  = 16;
const int UART_TX  = 17;
const int SDA_PIN  = 22;      // AS5600 pendulum encoder
const int SCL_PIN  = 21;
const bool DIR_HIGH_IS_RIGHT = true;   // set false if "r" moves the arm left

// ---------------- driver / motor ----------------
const float R_SENSE    = 0.11f;     // BigTreeTech TMC2209
const int   CURRENT_MA = 600;
const int   MICROSTEPS = 16;
const float STEPS_PER_DEG = 200.0f * MICROSTEPS / 360.0f;

// ---------------- homing settings (from your test: free ~96, stalled 0-84) ----------------
const float HOME_SPEED_DPS  = 141;   // the speed your readings were taken at
const float HOME_ACCEL_DPS2 = 2000;  // reaches speed in ~5 deg
const uint32_t IGNORE_MS    = 80;    // ignore readings while speeding up
const int   SG_HARD         = 30;    // TUNED ON THE RIG - any single reading at or below this = stall
const int   SG_AVG          = 50;    // TUNED ON THE RIG - ...or the average of the last 4 readings below this
const float MAX_SEEK_DEG    = 400;   // give up if no nub within this travel
const float PREMOVE_DEG     = 20;    // first move right, so a start right at the left nub isn't missed
const float BACKOFF_DEG     = 10;
const float MARGIN_DEG      = 10;    // working range stops this far inside each nub
const float MOVE_SPEED_DPS  = 180;
const float MOVE_ACCEL_DPS2 = 1000;

// ---------------- state ----------------
TMC2209Stepper* drv = nullptr;
FastAccelStepperEngine engine;
FastAccelStepper* st = nullptr;
Preferences prefs;
bool homed = false;
bool showSG = false;
long limitSteps = 0;
bool encOk = false;           // AS5600 answering
bool pendZeroed = false;      // hanging reference recorded
float hangDeg = 0;            // encoder angle when hanging still
bool streaming = false;

long degToSteps(float d) { return lroundf(d * STEPS_PER_DEG); }
float stepsToDeg(long s) { return s / STEPS_PER_DEG; }

// ================= AS5600 pendulum encoder =================
int encRaw() {                       // 0..4095, or -1 on I2C error
  Wire.beginTransmission(0x36);
  Wire.write(0x0C);
  if (Wire.endTransmission(false) != 0) return -1;
  if (Wire.requestFrom((uint8_t)0x36, (uint8_t)2) != 2) return -1;
  int hi = Wire.read(), lo = Wire.read();
  return ((hi << 8) | lo) & 0x0FFF;
}

float wrapDeg(float a) { while (a > 180) a -= 360; while (a <= -180) a += 360; return a; }

float encDeg() { int r = encRaw(); return r < 0 ? NAN : r * 360.0f / 4096.0f; }

// Pendulum angle: 0 = straight up, +/-180 = hanging. NAN if the encoder can't be read.
// Sign matches the simulation: standing outside looking along the arm toward the motor,
// tipping the pendulum to your LEFT is positive. (Arm: 'r' = counterclockwise from above = positive.)
const float ALPHA_SIGN = -1.0f;      // AS5600 counts the other way round on this rig
float alphaDeg() {
  float d = encDeg();
  return isnan(d) ? NAN : wrapDeg(ALPHA_SIGN * wrapDeg(d - hangDeg - 180.0f));
}

void checkMagnet() {
  Wire.beginTransmission(0x36); Wire.write(0x0B);
  if (Wire.endTransmission(false) != 0 || Wire.requestFrom((uint8_t)0x36, (uint8_t)1) != 1) {
    Serial.println("encoder: AS5600 NOT FOUND - check SDA 22 / SCL 21, 3V3, GND");
    encOk = false; return;
  }
  int st = Wire.read();
  encOk = true;
  Serial.printf("encoder: AS5600 found, magnet %s%s%s\n", (st & 0x20) ? "detected" : "NOT detected",
                (st & 0x10) ? " (too weak/far)" : "", (st & 0x08) ? " (too strong/close)" : "");
}

// Wait until the pendulum hangs still (spread < 0.5 deg over 0.5 s), then record it as the
// hanging reference. Returns false if it never settles.
bool zeroPendulum(uint32_t timeoutMs = 60000) {
  if (!encOk) return false;
  uint32_t t0 = millis();
  bool told = false;
  while (millis() - t0 < timeoutMs) {
    float first = encDeg();
    if (isnan(first)) { Serial.println("encoder read failed"); return false; }
    float lo = 0, hi = 0, sum = 0;
    const int N = 50;
    for (int i = 0; i < N; i++) {            // 50 samples x 10 ms
      float d = wrapDeg(encDeg() - first);
      lo = min(lo, d); hi = max(hi, d); sum += d;
      delay(10);
    }
    if (hi - lo < 0.5f) {
      hangDeg = wrapDeg(first + sum / N);
      if (hangDeg < 0) hangDeg += 360;
      pendZeroed = true;
      Serial.printf("pendulum zeroed: hanging = %.2f deg on the encoder -> alpha now reads %.2f (should be about +/-180)\n",
                    hangDeg, alphaDeg());
      return true;
    }
    if (!told) { Serial.println("waiting for the pendulum to hang still (touch it lightly to calm it)..."); told = true; }
  }
  Serial.println("pendulum never settled - press z to try again");
  return false;
}

bool findDriver() {
  for (uint8_t addr = 0; addr < 4; addr++) {
    TMC2209Stepper* d = new TMC2209Stepper(&Serial2, R_SENSE, addr);
    d->begin();
    if (d->test_connection() == 0) { drv = d; return true; }
    delete d;
  }
  return false;
}

void configureDriver() {
  drv->pdn_disable(true);
  drv->I_scale_analog(false);
  drv->mstep_reg_select(true);
  drv->microsteps(MICROSTEPS);
  drv->rms_current(CURRENT_MA, 0.5f);
  drv->toff(4);
  drv->blank_time(24);
  drv->en_spreadCycle(false);     // StealthChop - needed for StallGuard on the TMC2209
  drv->pwm_autoscale(true);
  drv->TCOOLTHRS(0xFFFFF);
  drv->SGTHRS(0);
  drv->VACTUAL(0);                // use the STEP/DIR pins, not the internal step generator
}

void waitIdle() { while (st->isRunning()) delay(1); }

void moveToSteps(long target, float speedDps, float accelDps2) {
  st->setSpeedInHz((uint32_t)(speedDps * STEPS_PER_DEG));
  st->setAcceleration((int32_t)(accelDps2 * STEPS_PER_DEG));
  st->moveTo(target);
  waitIdle();
}

// Run toward a nub until the driver reports a stall. Returns false if nothing found.
bool seek(int dir, long& hitPos) {
  st->setSpeedInHz((uint32_t)(HOME_SPEED_DPS * STEPS_PER_DEG));
  st->setAcceleration((int32_t)(HOME_ACCEL_DPS2 * STEPS_PER_DEG));
  long start = st->getCurrentPosition();
  if (dir > 0) st->runForward(); else st->runBackward();
  uint32_t t0 = millis();
  int buf[4] = {999, 999, 999, 999};
  int k = 0, freeMin = 9999;
  long freeSum = 0, freeN = 0;
  while (true) {
    if (labs(st->getCurrentPosition() - start) > degToSteps(MAX_SEEK_DEG)) {
      st->forceStopAndNewPosition(st->getCurrentPosition());
      Serial.println("  no stall seen - check the SG_HARD / SG_AVG settings");
      return false;
    }
    int sg = drv->SG_RESULT();
    uint32_t t = millis() - t0;
    if (showSG) Serial.printf("    %5lu ms  SG %d\n", t, sg);
    if (t >= IGNORE_MS) {
      buf[k % 4] = sg; k++;
      int avg = (buf[0] + buf[1] + buf[2] + buf[3]) / 4;
      if (sg <= SG_HARD || (k >= 4 && avg < SG_AVG)) {
        long p = st->getCurrentPosition();
        st->forceStopAndNewPosition(p);
        hitPos = p;
        Serial.printf("  stall: reading %d (avg %d). Before contact it ran at avg %ld, lowest %d\n",
                      sg, avg, freeN ? freeSum / freeN : 0, freeMin == 9999 ? 0 : freeMin);
        return true;
      }
      if (k > 4) { freeSum += sg; freeN++; freeMin = min(freeMin, sg); }
    }
    delay(4);
  }
}

bool home() {
  homed = false;
  Serial.println("\nHOMING - keep clear of the arm");
  st->setCurrentPosition(0);
  moveToSteps(degToSteps(PREMOVE_DEG), 60, 500);

  Serial.println("seeking the nub going LEFT...");
  long L, R;
  if (!seek(-1, L)) return false;
  delay(200);
  moveToSteps(L + degToSteps(BACKOFF_DEG), 60, 500);
  delay(200);

  Serial.println("going round to the nub's other face (RIGHT)...");
  if (!seek(+1, R)) return false;
  delay(200);

  float rangeDeg = stepsToDeg(R - L);
  Serial.printf("range between the nub's two faces: %.1f deg\n", rangeDeg);
  if (rangeDeg < 2 * MARGIN_DEG + 20 || rangeDeg > 360) {
    Serial.println("implausible range - a stall was probably detected falsely. Press h to retry.");
    return false;
  }
  long mid = (L + R) / 2;
  moveToSteps(mid, MOVE_SPEED_DPS, MOVE_ACCEL_DPS2);
  st->setCurrentPosition(0);
  limitSteps = (R - L) / 2 - degToSteps(MARGIN_DEG);
  homed = true;

  prefs.begin("furuta", false);
  float last = prefs.getFloat("range", NAN);
  prefs.putFloat("range", rangeDeg);
  prefs.end();
  Serial.printf("HOMED. 0 = opposite the nub, nub faces at about +/-%.1f deg, working range +/-%.1f deg",
                rangeDeg / 2, stepsToDeg(limitSteps));
  if (!isnan(last)) Serial.printf("  (last time %.1f deg, difference %+.1f)", last, rangeDeg - last);
  Serial.println();
  return true;
}

void jog(float deg) {
  long target = st->getCurrentPosition() + degToSteps(deg);
  if (homed && labs(target) > limitSteps) {
    Serial.printf("refused: %.1f deg is outside the working range +/-%.1f\n",
                  stepsToDeg(target), stepsToDeg(limitSteps));
    return;
  }
  moveToSteps(target, MOVE_SPEED_DPS, MOVE_ACCEL_DPS2);
}

void printStatus() {
  Serial.printf("arm %.1f deg | %s", stepsToDeg(st->getCurrentPosition()), homed ? "homed" : "NOT homed");
  if (homed) Serial.printf(", working range +/-%.1f deg", stepsToDeg(limitSteps));
  if (pendZeroed) Serial.printf(" | pendulum alpha %.2f deg (0 = up)", alphaDeg());
  else if (encOk) Serial.printf(" | pendulum not zeroed (press z)");
  Serial.println();
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  pinMode(EN_PIN, OUTPUT);
  digitalWrite(EN_PIN, LOW);
  Serial2.begin(115200, SERIAL_8N1, UART_RX, UART_TX);
  delay(300);
  Serial.println("\nFuruta homing (StallGuard) + pendulum encoder");
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);
  checkMagnet();
  if (!findDriver()) {
    Serial.println("NO REPLY from the driver - check 12 V and the RX/PDN wiring, then press EN.");
    return;
  }
  configureDriver();

  engine.init();
  st = engine.stepperConnectToPin(STEP_PIN);
  if (!st) { Serial.println("FastAccelStepper could not use the STEP pin"); return; }
  st->setDirectionPin(DIR_PIN, DIR_HIGH_IS_RIGHT);
  st->setEnablePin(EN_PIN);          // active LOW
  st->setAutoEnable(false);
  st->enableOutputs();

  home();
  zeroPendulum();
  printStatus();
  Serial.println("commands: l r (10 deg)  L R (1 deg)  0 (centre)  h (home)  p (status)  d (show readings)");
  Serial.println("          e (stream arm + pendulum)  z (re-zero pendulum)");
}

void streamAngles() {
  static uint32_t last = 0;
  static float prevA = NAN;
  if (!streaming || millis() - last < 100) return;
  last = millis();
  float a = pendZeroed ? alphaDeg() : encDeg();
  float rate = (isnan(a) || isnan(prevA)) ? 0 : wrapDeg(a - prevA) / 0.1f;
  prevA = a;
  Serial.printf("arm %7.1f deg | %s %7.2f deg | swing %7.1f deg/s\n", stepsToDeg(st->getCurrentPosition()),
                pendZeroed ? "alpha" : "encoder", a, rate);
}

void loop() {
  if (!st) return;
  streamAngles();
  if (!Serial.available()) return;
  char c = Serial.read();
  switch (c) {
    case 'l': jog(-10); break;
    case 'r': jog(+10); break;
    case 'L': jog(-1);  break;
    case 'R': jog(+1);  break;
    case '0': if (homed) moveToSteps(0, MOVE_SPEED_DPS, MOVE_ACCEL_DPS2); else Serial.println("not homed"); break;
    case 'h': home(); break;
    case 'd': showSG = !showSG; Serial.printf("show readings %s\n", showSG ? "on" : "off"); break;
    case 'e': streaming = !streaming; return;
    case 'z': zeroPendulum(); break;
    case 'p': break;
    default: return;
  }
  printStatus();
}
