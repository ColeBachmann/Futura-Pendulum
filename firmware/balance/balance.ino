// Futura pendulum - BALANCE ONLY (physics method: LQR + model-based observer)
// ===========================================================================
// Startup: homes the arm with StallGuard (your tuned settings), then zeroes the pendulum while it
// hangs. Type b to ARM. Then lift the pendulum SLOWLY by hand to upright: once it is within 5 deg of
// vertical and nearly still, the controller takes over and holds it. Let go straight away, gently.
// Type c first for a SIGN CHECK: nothing moves, it just prints which way the arm would push.
//
// It stops (arm decelerates and holds) if:
//   * the pendulum falls more than 35 deg from upright
//   * the arm would get within its braking distance of the working-range limit (+/-~144 deg)
//   * you press any key
//
// Gains come from the simulation for your measured pendulum (config.py), using the smoother setting
// (LQR R = 1e-3, observer noise 20). In the simulation this caught the pendulum from up to +/-20 deg,
// held it to ~0.5 deg, and survived pushes and a +/-25 % mass error.
//
// Libraries: TMCStepper (teemuatlut), FastAccelStepper (gin66).
//
// Serial Monitor 115200, "Newline":
//   b      arm balancing (press again, or any key while balancing, to stop)
//   u      SWING-UP: one choreographed attempt (opening move + smooth pumping + catch); if it misses it
//          lets the pendulum fall, resets, pauses and tries again, up to 5 times (any key = stop)
//   [ / ]  weaker / stronger swing-up (pump and opening move -/+ 5 rad/s^2, 10..50); works between attempts
//   c      sign check: motor stays still, prints which way the arm WOULD push (any key ends it)
//   + / -  dither strength up / down by 10 (works WHILE balancing, doesn't stop it)
//   g      switch gain set: extra arm damping <-> original (also works while balancing)
//   l / r  jog 10 deg    L / R  jog 1 deg    0  arm to centre    h  home again
//   p      status        e      stream angles    z  re-zero pendulum (hanging still)    d  show homing readings
//
// Sign conventions (same as the simulation): arm positive = counterclockwise from above ('r');
// pendulum alpha 0 = up, positive = tipped the opposite way to where 'r' moves the arm's tip.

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

// ================= balance controller (from the simulation, config.py) =================
const float CTRL_HZ = 100.0f;
const float CTRL_DT = 1.0f / CTRL_HZ;
// u = -(K . [theta, alpha, theta_dot, alpha_dot])   [rad, rad, rad/s, rad/s] -> arm accel rad/s^2
// Two gain sets (press g while balancing to switch):
//   0 = original                     (LQR Q = 5, 50, 0.5, 1)
//   1 = more arm-speed damping       (LQR Q = 5, 50, 2,   1)  -> calmer arm   [default]
const float K_SETS[2][4] = {{-48.3826f, 615.0171f, -27.2758f, 50.7181f},
                            {-45.1553f, 765.4811f, -37.8152f, 61.3253f}};
int gainSet = 1;
float K_LQR[4] = {-45.1553f, 765.4811f, -37.8152f, 40.0f};
// DITHER: a tiny 50 Hz back-and-forth on the arm (about 0.03 deg, too small to see) that stops the
// pendulum bearing from sticking. Sticking friction is what makes the arm hunt between two spots.
// In the simulation 40 rad/s^2 cut the visible hunting from ~7 deg to ~0.3 deg. Adjust live with + / -.
float ditherAmp = 10.0f;          // rad/s^2, 0 = off
// observer: steady-state Kalman gains for [alpha, alpha_dot]
const float OBS_L[2] = {0.93777f, 112.6645f};
// pendulum model:  J_P * alpha_dd = MGL sin(a) + C2 sin(a)cos(a) th_d^2 + MRL cos(a) u - B alpha_d
const float J_P = 5.966335e-05f, MGL = 9.810000e-03f, MRL = 1.000000e-04f, C2 = 5.741567e-05f, B_DAMP = 2.0e-05f;
const float U_MAX     = 50.0f;    // rad/s^2  kept gentle so the stepper can't skip (sim: catches from <=10 deg)
const float V_MAX     = 25.0f;    // rad/s    (config.py max_speed)
const float CATCH_DEG = 5.0f;     // take over when |alpha| < this ... (lift it nearly vertical)
const float CATCH_RATE_DPS = 90.0f;   // ... and the pendulum is moving slower than this
const float DROP_DEG  = 35.0f;    // give up beyond this
const float STEPS_PER_RAD = STEPS_PER_DEG * 180.0f / PI;

// ---- SWING-UP: one choreographed attempt, then let it fall, reset and try again ----
// 1. OPENING MOVE (0.48 s, identical every time): push the arm out, back, and to rest -> the pendulum starts swinging.
// 2. SMOOTH PUMPING: arm accel = SWING_KE * (E_target - E)/E0 * SWING_AMAX * alpha_dot*cos(alpha)/5 (saturated),
//    a smooth wave in time with the pendulum that adds exactly the energy still missing, plus a pull to centre.
// 3. CATCH inside SWING_CATCH_DEG with the stronger catch gains for 1 s, then your K_LQR + dither.
// If it isn't caught within ATTEMPT_TIMEOUT_S, or falls after the catch: arm stops, pendulum falls, arm returns
// to centre, waits for the pendulum to hang still, pauses RETRY_PAUSE_S, and tries again (up to MAX_ATTEMPTS).
// Sim (friction x0.5..x4, swing period +/-3..6 %): caught in 10 of 11 variants, always 1.56-1.96 s after start,
// arm within +/-53 deg (typically ~34). The miss was a pendulum swinging 6 % faster than the model -> measure pend_period.
float OPEN_ACCEL            = 40.0f;   // rad/s^2  opening move: +A for 0.12 s, -A for 0.24 s, +A for 0.12 s   ( [ / ] adjust)
const float OPEN_T          = 0.12f;   // s
float SWING_AMAX            = 40.0f;   // rad/s^2  max pumping accel. 30 fell short on the rig; ( [ / ] adjust by 5)
const float SWING_KE        = 2.0f;    // pumping strength
const float ENERGY_MARGIN   = 0.08f;   // aim 8 % above the energy needed to reach the top
const float CENTER_KP       = 8.0f;    // pull to centre while pumping
const float CENTER_KD       = 2.0f;
const float SWING_CATCH_DEG = 30.0f;   // hand over to the balance controller inside this
const float CATCH_SETTLE_S  = 1.0f;    // after a catch, use the stronger catch gains for this long
const float ATTEMPT_TIMEOUT_S = 4.0f;  // not caught by then = missed (sim: caught at 1.6-2.0 s)
const float RETRY_PAUSE_S   = 2.0f;    // pause before the next attempt
const int   MAX_ATTEMPTS    = 5;
const float E0 = 2.0f * MGL;           // energy needed to go from hanging to upright (J)

bool  swingSession = false;       // started with 'u'
bool  swinging = false;           // opening move or pumping
int   attempts = 0;
uint32_t swingStartMs = 0, catchMs = 0, attemptStartMs = 0;
float closestDeg = 180;           // closest the pendulum got to upright in this attempt

bool  armed = false;              // waiting to catch
bool  balancing = false;
float xa = 0, xad = 0;            // observer estimate: alpha, alpha_dot (rad, rad/s)
float uPrev = 0;
uint32_t balStartMs = 0;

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

// ================= balance =================
float wrapRad(float a) { while (a > PI) a -= 2 * PI; while (a <= -PI) a += 2 * PI; return a; }

float alphaDd(float a, float ad, float thd, float u) {
  return (MGL * sinf(a) + C2 * sinf(a) * cosf(a) * thd * thd + MRL * cosf(a) * u - B_DAMP * ad) / J_P;
}

float armRad()      { return st->getCurrentPosition() / STEPS_PER_RAD; }
float armRateRad()  { return st->getCurrentSpeedInMilliHz() / 1000.0f / STEPS_PER_RAD; }

void stopBalance(const char* why) {
  st->setAcceleration((int32_t)(U_MAX * STEPS_PER_RAD));
  st->stopMove();                                   // decelerate to a stop at full accel
  waitIdle();
  if (swingSession) Serial.printf("STOPPED %.1f s after starting the swing-up: %s\n", (millis() - swingStartMs) / 1000.0f, why);
  else if (balancing) Serial.printf("STOPPED after %.1f s: %s\n", (millis() - balStartMs) / 1000.0f, why);
  else Serial.printf("disarmed: %s\n", why);
  balancing = false;
  armed = false;
  swinging = false;
  swingSession = false;
  printStatus();
}

void armBalance() {
  if (!homed)      { Serial.println("not homed - press h first"); return; }
  if (!pendZeroed) { Serial.println("pendulum not zeroed - let it hang still and press z"); return; }
  if (labs(st->getCurrentPosition()) > degToSteps(2)) moveToSteps(0, MOVE_SPEED_DPS, MOVE_ACCEL_DPS2);
  st->setSpeedInHz((uint32_t)(V_MAX * STEPS_PER_RAD));
  delay(50);                                      // let the rest of the typed line arrive...
  while (Serial.available()) Serial.read();       // ...and throw it away (the newline after 'b')
  armed = true;
  Serial.println("ARMED. Lift the pendulum SLOWLY to vertical - it takes over within 5 deg. Let go at once.");
  Serial.printf("  dither %.0f rad/s^2, gains: %s.  While balancing: + / - dither, g gains, any other key = stop.\n",
                ditherAmp, gainSet ? "extra arm damping" : "original");
}

bool keyPressed() {                                // any real key (newlines ignored)
  bool k = false;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') continue;
    if (c == ']' || c == '[') {                     // strength keys don't cancel, they adjust
      float d = (c == ']') ? 5.0f : -5.0f;
      SWING_AMAX = constrain(SWING_AMAX + d, 10.0f, 50.0f);
      OPEN_ACCEL = constrain(OPEN_ACCEL + d, 10.0f, 50.0f);
      Serial.printf(">> pump %.0f, opening %.0f rad/s^2\n", SWING_AMAX, OPEN_ACCEL);
      continue;
    }
    k = true;
  }
  return k;
}

// Wait until the pendulum hangs still (spread < 0.8 deg over 0.5 s, near hanging). Doesn't re-zero.
// Returns false if a key is pressed or it never settles.
bool waitHangingStill(uint32_t timeoutMs = 60000) {
  uint32_t t0 = millis();
  bool told = false;
  while (millis() - t0 < timeoutMs) {
    float lo = 999, hi = -999; bool bad = false;
    for (int i = 0; i < 50; i++) {
      if (keyPressed()) return false;
      float a = alphaDeg();
      if (isnan(a)) { bad = true; break; }
      float d = fabsf(a);                          // distance from upright; hanging = ~180
      lo = min(lo, d); hi = max(hi, d);
      delay(10);
    }
    if (!bad && lo > 170 && hi - lo < 0.8f) return true;
    if (!told) { Serial.println("  waiting for the pendulum to hang still..."); told = true; }
  }
  return false;
}

void beginAttempt() {
  attempts++;
  float a = alphaDeg();
  xa = a * DEG_TO_RAD; xad = 0; uPrev = 0;
  st->setSpeedInHz((uint32_t)(V_MAX * STEPS_PER_RAD));
  attemptStartMs = millis();
  swinging = true; balancing = false;
  closestDeg = 180;
  Serial.printf("ATTEMPT %d of %d  (pump %.0f, opening %.0f rad/s^2;  [ / ] = weaker / stronger)\n",
                attempts, MAX_ATTEMPTS, SWING_AMAX, OPEN_ACCEL);
}

// Called when an attempt misses: let the pendulum fall, reset, pause, go again.
void missed(const char* why) {
  st->setAcceleration((int32_t)(U_MAX * STEPS_PER_RAD));
  st->stopMove(); waitIdle();
  swinging = false; balancing = false;
  Serial.printf("MISSED (%s). Closest to upright: %.0f deg away%s\n", why, closestDeg,
                closestDeg > SWING_CATCH_DEG ? "  -> never reached the catch zone: try ] (stronger)" :
                "  -> reached the top but the catch failed");
  if (attempts >= MAX_ATTEMPTS) { stopBalance("no success after the maximum number of attempts"); return; }
  delay(500);                                       // let it fall away from the arm first
  moveToSteps(0, 60, 200);                          // gently back to centre
  if (!waitHangingStill()) { stopBalance("stopped while resetting (key, or pendulum never settled)"); return; }
  Serial.printf("  pausing %.0f s...\n", RETRY_PAUSE_S);
  uint32_t t0 = millis();
  while (millis() - t0 < RETRY_PAUSE_S * 1000) { if (keyPressed()) { stopBalance("key pressed"); return; } delay(10); }
  beginAttempt();
}

void startSwingUp() {
  if (!homed)      { Serial.println("not homed - press h first"); return; }
  if (!pendZeroed) { Serial.println("pendulum not zeroed - let it hang still and press z"); return; }
  float a = alphaDeg();
  if (isnan(a) || fabsf(a) < 150) { Serial.println("let the pendulum hang down first"); return; }
  if (labs(st->getCurrentPosition()) > degToSteps(2)) moveToSteps(0, MOVE_SPEED_DPS, MOVE_ACCEL_DPS2);
  delay(50); while (Serial.available()) Serial.read();
  Serial.println("SWING-UP - keep clear. Any key = stop (+ / - / g still tune the balance).");
  if (!waitHangingStill()) { Serial.println("cancelled"); return; }
  attempts = 0;
  swingStartMs = millis();
  swingSession = true;
  Serial.println("Log: t_s  mode  arm_deg  alpha_deg  alpha_rate_dps  accel_cmd");
  beginAttempt();
}

// One control step, called every 10 ms while armed, swinging or balancing.
void controlStep() {
  static float prevA = NAN;
  static int logDiv = 0;
  float aDeg = alphaDeg();
  if (isnan(aDeg)) aDeg = alphaDeg();             // one retry
  if (isnan(aDeg)) { stopBalance("encoder read failed"); return; }
  float aMeas = aDeg * DEG_TO_RAD;

  if (!balancing && !swinging) {                   // ---- armed (b), waiting for a hand-lift catch ----
    float rate = isnan(prevA) ? 999 : wrapRad(aMeas - prevA) / CTRL_DT;
    prevA = aMeas;
    if (fabsf(aDeg) < CATCH_DEG && fabsf(rate) * RAD_TO_DEG < CATCH_RATE_DPS) {
      balancing = true;
      xa = aMeas; xad = rate; uPrev = 0;
      balStartMs = millis();
      Serial.println("CAUGHT - balancing. Log: t_s  arm_deg  alpha_deg  alpha_rate_dps  accel_cmd");
    }
    return;
  }

  // ---- observer: predict with the nonlinear model, correct with the encoder ----
  float th = armRad(), thd = armRateRad();
  float a = xa, ad = xad, thd0 = thd - uPrev * CTRL_DT;
  const int NS = 4; const float h = CTRL_DT / NS;
  for (int i = 0; i < NS; i++) {
    float acc = alphaDd(a, ad, thd0 + uPrev * CTRL_DT * i / NS, uPrev);
    a += ad * h + 0.5f * acc * h * h;
    ad += acc * h;
  }
  float e = wrapRad(aMeas - a);
  xa = wrapRad(a + OBS_L[0] * e);
  xad = ad + OBS_L[1] * e;

  // ---- mode switching ----
  float tAtt = (millis() - attemptStartMs) / 1000.0f;
  if (swinging) closestDeg = min(closestDeg, (float)(fabsf(xa) * RAD_TO_DEG));
  if (swinging && tAtt > 4 * OPEN_T && fabsf(xa) * RAD_TO_DEG < SWING_CATCH_DEG) {
    swinging = false; balancing = true;
    catchMs = balStartMs = millis();
    Serial.printf("CAUGHT %.2f s into attempt %d\n", tAtt, attempts);
  } else if (balancing && fabsf(xa) * RAD_TO_DEG > DROP_DEG) {
    prevA = NAN;
    if (swingSession) missed("fell after the catch"); else stopBalance("pendulum fell past 35 deg");
    return;
  }
  if (swinging && tAtt > ATTEMPT_TIMEOUT_S) { missed("not caught in time"); return; }

  // ---- safety: arm must be able to brake before its working-range limit ----
  float limitRad = limitSteps / STEPS_PER_RAD;
  if (fabsf(th) + thd * thd / (2 * U_MAX) > limitRad) { prevA = NAN; stopBalance("arm reached its working-range limit"); return; }

  // ---- control law ----
  float u;
  if (swinging && tAtt < 4 * OPEN_T) {             // 1. opening move (open loop, same every time)
    u = (tAtt < OPEN_T || tAtt >= 3 * OPEN_T) ? OPEN_ACCEL : -OPEN_ACCEL;
  } else if (swinging) {                           // 2. smooth energy pumping
    float E = 0.5f * J_P * xad * xad + MGL * (cosf(xa) - 1.0f);
    float pump = SWING_KE * ((ENERGY_MARGIN * E0 - E) / E0) * SWING_AMAX * xad * cosf(xa) / 5.0f;
    pump = constrain(pump, -SWING_AMAX, SWING_AMAX);
    u = pump - CENTER_KP * th - CENTER_KD * thd;
  } else {                                         // LQR
    const float* K = (swingSession && (millis() - catchMs) < CATCH_SETTLE_S * 1000) ? K_SETS[1] : K_LQR;
    u = -(K[0] * th + K[1] * xa + K[2] * thd + K[3] * xad);
  }
  u = constrain(u, -U_MAX, U_MAX);
  uPrev = u;                                       // observer uses the smooth command
  static bool ditherSign = false;
  ditherSign = !ditherSign;
  float uOut = balancing ? u + (ditherSign ? ditherAmp : -ditherAmp) : u;
  int32_t aSteps = lroundf(uOut * STEPS_PER_RAD);
  if (aSteps == 0) aSteps = (u >= 0) ? 1 : -1;     // moveByAcceleration needs a non-zero value
  st->moveByAcceleration(aSteps, true);

  if (++logDiv >= 5) {                             // log at 20 Hz
    logDiv = 0;
    float tLog = (millis() - (swingSession ? attemptStartMs : balStartMs)) / 1000.0f;
    Serial.printf("%6.2f %s %7.2f %7.2f %8.1f %7.1f\n", tLog, swinging ? "SW" : "BAL",
                  th * RAD_TO_DEG, xa * RAD_TO_DEG, xad * RAD_TO_DEG, u);
  }
}

// Sign check: nothing moves. Tilt the pendulum near upright by hand and read which way the
// controller would push the arm. The arm should always push TOWARD the side the pendulum leans.
void signCheck() {
  if (!pendZeroed) { Serial.println("pendulum not zeroed - let it hang still and press z"); return; }
  delay(50); while (Serial.available()) Serial.read();
  Serial.println("SIGN CHECK (motor stays still). Stand outside the rig looking along the arm at the motor.");
  Serial.println("Hold the pendulum near upright and tilt it left / right. Any key ends.");
  float prev = NAN;
  while (true) {
    if (Serial.available()) {
      bool realKey = false;
      while (Serial.available()) { char k = Serial.read(); if (k != '\n' && k != '\r') realKey = true; }
      if (realKey) break;
    }
    float aDeg = alphaDeg();
    if (!isnan(aDeg)) {
      float a = aDeg * DEG_TO_RAD;
      float ad = isnan(prev) ? 0 : wrapRad(a - prev) / 0.1f;
      prev = a;
      if (fabsf(aDeg) > 45) Serial.printf("alpha %7.1f deg - bring it closer to upright\n", aDeg);
      else {
        float u = -(K_LQR[1] * a + K_LQR[3] * ad);
        // u > 0 = counterclockwise from above = the arm's tip moves to YOUR RIGHT (you facing the motor)
        Serial.printf("pendulum leans to your %-5s (alpha %+6.1f deg) -> arm would push its tip to your %-5s  %s\n",
                      aDeg > 0 ? "LEFT" : "RIGHT", aDeg, u > 0 ? "RIGHT" : "LEFT",
                      ((aDeg > 0) == (u < 0)) ? "OK (toward the lean)" : "<-- WRONG WAY");
      }
    }
    delay(100);
  }
  Serial.println("sign check done");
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
  st->setForwardPlanningTimeInMs(4);   // react within ~4 ms (default 20 ms is too slow for balancing)

  home();
  zeroPendulum();
  printStatus();
  Serial.println("commands: l r (10 deg)  L R (1 deg)  0 (centre)  h (home)  p (status)  d (show readings)");
  Serial.println("          e (stream arm + pendulum)  z (re-zero pendulum)  c (sign check)  b (ARM balancing)  u (SWING-UP)");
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

  if (armed || balancing || swinging) {            // fixed 100 Hz control loop
    static uint32_t next = 0;
    uint32_t now = micros();
    if (next == 0 || (int32_t)(now - next) > 20000) next = now;   // (re)start the schedule
    if ((int32_t)(now - next) >= 0) {
      next += (uint32_t)(CTRL_DT * 1e6f);
      controlStep();
    }
    if (Serial.available()) {                      // tuning keys work live; any other key stops
      bool stopKey = false;
      while (Serial.available()) {
        char k = Serial.read();
        if (k == '\n' || k == '\r') continue;
        if (k == '+') { ditherAmp += 10; Serial.printf(">> dither %.0f rad/s^2\n", ditherAmp); }
        else if (k == '-') { ditherAmp = max(0.0f, ditherAmp - 10); Serial.printf(">> dither %.0f rad/s^2\n", ditherAmp); }
        else if (k == ']' || k == '[') {
          float d = (k == ']') ? 5.0f : -5.0f;
          SWING_AMAX = constrain(SWING_AMAX + d, 10.0f, 50.0f);
          OPEN_ACCEL = constrain(OPEN_ACCEL + d, 10.0f, 50.0f);
          Serial.printf(">> pump %.0f, opening %.0f rad/s^2 (takes effect now)\n", SWING_AMAX, OPEN_ACCEL);
        }
        else if (k == 'g') {
          gainSet = 1 - gainSet;
          for (int i = 0; i < 4; i++) K_LQR[i] = K_SETS[gainSet][i];
          Serial.printf(">> gains: %s\n", gainSet ? "extra arm damping" : "original");
        }
        else stopKey = true;
      }
      if (stopKey) stopBalance("key pressed");
    }
    return;
  }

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
    case 'b': armBalance(); return;
    case 'u': startSwingUp(); return;
    case ']': SWING_AMAX = min(50.0f, SWING_AMAX + 5); OPEN_ACCEL = min(50.0f, OPEN_ACCEL + 5);
              Serial.printf("pump %.0f, opening %.0f rad/s^2\n", SWING_AMAX, OPEN_ACCEL); return;
    case '[': SWING_AMAX = max(10.0f, SWING_AMAX - 5); OPEN_ACCEL = max(10.0f, OPEN_ACCEL - 5);
              Serial.printf("pump %.0f, opening %.0f rad/s^2\n", SWING_AMAX, OPEN_ACCEL); return;
    case 'c': signCheck(); break;
    case 'p': break;
    default: return;
  }
  printStatus();
}
