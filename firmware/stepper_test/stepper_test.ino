/*
  Futura pendulum - stepper bring-up test for the ESP32 (Arduino IDE)
  ===================================================================
  Turns the arm motor with smooth (trapezoidal) moves so you can check wiring, direction,
  and find the max_accel / max_speed values that go into config.py.

  Works with any STEP/DIR driver: A4988, DRV8825, TMC2209 (standalone mode), DM542, ...
  No extra libraries needed.

  WIRING (change the pin numbers below to match yours)
    ESP32 GPIO18 -> driver STEP
    ESP32 GPIO19 -> driver DIR
    ESP32 GPIO23 -> driver EN   (active LOW; set PIN_EN to -1 if EN is tied to GND)
    ESP32 GND    -> driver GND  (logic ground MUST be shared)
    Motor supply (e.g. 12 V) -> driver VMOT/GND, with a 100 uF capacitor across it.
    Never plug or unplug the motor while the driver is powered - it kills drivers.

  BEFORE THE FIRST RUN
    * Set the driver's current limit (Vref pot) to your motor's rated current.
    * Microstepping must match MICROSTEPS below (16 here, as in config.py):
        A4988   1/16: MS1=H MS2=H MS3=H
        DRV8825 1/16: M0=L  M1=L  M2=H
        TMC2209 1/16 (standalone): MS1=H MS2=H
    * First runs: take the pendulum off (or let it hang freely) and keep fingers clear.

  USE: open Serial Monitor at 115200 baud, line ending "Newline", type a command.
    t              basic test: +90, -90, back to 0 deg (slow)
    r <deg>        move relative, e.g.  r 45   r -30
    m <deg>        move to absolute angle (0 = where it was at power-up / last 'z')
    z              call the current position zero
    v <rad/s>      set max speed        (default 5)
    a <rad/s^2>    set acceleration     (default 20)
    o <deg> <n>    oscillate +/-deg n times, then return to 0  (check it lands on your mark)
    ramp           find max acceleration: oscillates at 25 ... 400 rad/s^2, asks after each
    speed          find max speed (full turns - needs 'limit 0' and no pendulum cable)
    limit <deg>    soft travel limit either side of zero (default 180, 0 = off)
    e / d          enable / disable (de-energise) the motor
    p              print position and settings
    any key while moving = controlled stop
*/

#include <Arduino.h>

// ------------------------- wiring -------------------------
const int  PIN_STEP   = 18;
const int  PIN_DIR    = 19;
const int  PIN_EN     = 23;     // -1 if not connected
const bool DIR_INVERT = false;  // flip if "r 90" turns the arm clockwise seen from above

// ------------------------- motor (match config.py) -------------------------
const int   STEPS_PER_REV = 200;  // 1.8 deg motor
const int   MICROSTEPS    = 16;
const float STEPS_PER_RAD = STEPS_PER_REV * MICROSTEPS / (2.0f * PI);
const float RAD_PER_STEP  = 1.0f / STEPS_PER_RAD;

// ------------------------- state -------------------------
float vmax = 5.0f;           // rad/s
float amax = 20.0f;          // rad/s^2
float softLimitDeg = 180.0f; // 0 = off
long  pos = 0;               // steps from zero
bool  enabled = false;

float posDeg() { return pos * RAD_PER_STEP * RAD_TO_DEG; }

void enableMotor(bool on) {
  if (PIN_EN >= 0) digitalWrite(PIN_EN, on ? LOW : HIGH);
  enabled = on;
  if (on) delay(5);
}

// Move n steps with a trapezoidal profile (accel a, cruise v). Returns false if stopped early.
bool moveSteps(long n, float v, float a) {
  if (n == 0) return true;
  long target = pos + n;
  if (softLimitDeg > 0 && fabsf(target * RAD_PER_STEP * RAD_TO_DEG) > softLimitDeg + 0.01f) {
    Serial.printf("  refused: would go to %.1f deg, soft limit is +/-%.0f (use 'limit')\n",
                  target * RAD_PER_STEP * RAD_TO_DEG, softLimitDeg);
    return false;
  }
  if (!enabled) enableMotor(true);
  int dir = n > 0 ? 1 : -1;
  long N = labs(n);
  digitalWrite(PIN_DIR, ((dir > 0) != DIR_INVERT) ? HIGH : LOW);
  delayMicroseconds(5);                         // DIR setup time

  const float vStart = sqrtf(2.0f * a * RAD_PER_STEP);   // speed after the first step
  bool stopping = false;
  float vel = vStart;
  uint32_t t = micros();
  for (long i = 0; i < N; i++) {
    float sAcc = (i + 1) * RAD_PER_STEP;        // distance travelled
    float sDec = (N - i) * RAD_PER_STEP;        // distance left
    vel = sqrtf(2.0f * a * fminf(sAcc, sDec));
    if (vel > v) vel = v;
    if (vel < vStart) vel = vStart;
    uint32_t interval = (uint32_t)(RAD_PER_STEP / vel * 1e6f);
    while ((uint32_t)(micros() - t) < interval) { }
    t += interval;
    digitalWrite(PIN_STEP, HIGH);
    delayMicroseconds(3);                       // pulse width (>= 2 us for DRV8825)
    digitalWrite(PIN_STEP, LOW);
    pos += dir;

    if (!stopping && Serial.available()) {      // key pressed: brake at the same accel
      while (Serial.available()) Serial.read();
      stopping = true;
      long stopSteps = (long)(vel * vel / (2.0f * a) * STEPS_PER_RAD) + 1;
      if (i + 1 + stopSteps < N) N = i + 1 + stopSteps;
      Serial.println("  stopping");
    }
  }
  return !stopping;
}

bool moveToDeg(float deg, float v, float a) {
  long target = lroundf(deg * DEG_TO_RAD * STEPS_PER_RAD);
  return moveSteps(target - pos, v, a);
}

bool moveRelDeg(float deg, float v, float a) {
  return moveSteps(lroundf(deg * DEG_TO_RAD * STEPS_PER_RAD), v, a);
}

// Back-and-forth +/-amp n times, then back to 0. Skipped steps show up as the arm
// not landing on the mark you put at zero.
bool oscillate(float ampDeg, int n, float v, float a) {
  if (!moveToDeg(0, v, a)) return false;
  for (int k = 0; k < n; k++) {
    if (!moveToDeg(ampDeg, v, a)) return false;
    if (!moveToDeg(-ampDeg, v, a)) return false;
  }
  return moveToDeg(0, v, a);
}

String waitLine() {
  while (!Serial.available()) delay(10);
  String s = Serial.readStringUntil('\n');
  s.trim();
  return s;
}

void accelRamp() {
  const float levels[] = {25, 50, 75, 100, 150, 200, 250, 300, 400};
  const float vCap = 40.0f;   // let the speed go high so acceleration is the limit
  float lastGood = 0;
  Serial.println("ACCEL TEST: put a pencil/tape mark where the arm points now (0 deg).");
  Serial.println("Each level swings +/-45 deg 5 times and comes back to 0.");
  Serial.println("Press Enter to start (x to cancel).");
  if (waitLine() == "x") return;
  for (float lvl : levels) {
    Serial.printf("  %.0f rad/s^2 ... ", lvl);
    if (!oscillate(45, 5, vCap, lvl)) { Serial.println("stopped"); break; }
    Serial.println("done. Back exactly on the mark and no buzzing/stalling? Enter = yes, x = no");
    if (waitLine() == "x") break;
    lastGood = lvl;
  }
  enableMotor(false); delay(200); enableMotor(true);
  pos = 0;   // re-zero; reposition the arm by hand if it missed the mark
  if (lastGood > 0)
    Serial.printf("Last clean level: %.0f rad/s^2  ->  put max_accel = %.0f in config.py (70%%)\n",
                  lastGood, 0.7f * lastGood);
  else
    Serial.println("No clean level - check driver current (Vref), supply voltage and wiring.");
}

void speedRamp() {
  if (softLimitDeg > 0) {
    Serial.println("Speed test spins full turns. Remove the pendulum / its cable, then type 'limit 0'.");
    return;
  }
  const float levels[] = {5, 10, 15, 20, 25, 30, 35, 40, 50};
  float a = fminf(amax, 100.0f);
  float lastGood = 0;
  Serial.printf("SPEED TEST at %.0f rad/s^2: 3 turns each way per level. Mark the arm's position. Enter to start.\n", a);
  if (waitLine() == "x") return;
  for (float lvl : levels) {
    Serial.printf("  %.0f rad/s (%.0f rpm, %.0f steps/s) ... ", lvl, lvl * 60 / (2 * PI), lvl * STEPS_PER_RAD);
    if (!moveRelDeg(1080, lvl, a) || !moveRelDeg(-1080, lvl, a)) { Serial.println("stopped"); break; }
    Serial.println("done. On the mark and no stalling? Enter = yes, x = no");
    if (waitLine() == "x") break;
    lastGood = lvl;
  }
  pos = 0;
  if (lastGood > 0)
    Serial.printf("Last clean speed: %.0f rad/s  ->  put max_speed = %.0f in config.py (70%%)\n",
                  lastGood, 0.7f * lastGood);
}

void printStatus() {
  Serial.printf("pos %.2f deg (%ld steps) | v %.1f rad/s | a %.1f rad/s^2 | limit %s | motor %s\n",
                posDeg(), pos, vmax, amax,
                softLimitDeg > 0 ? String(softLimitDeg, 0).c_str() : "off",
                enabled ? "on" : "off");
}

void printHelp() {
  Serial.println("Commands: t | r <deg> | m <deg> | z | v <rad/s> | a <rad/s^2> | o <deg> <n> |");
  Serial.println("          ramp | speed | limit <deg> | e | d | p | help");
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_STEP, OUTPUT); digitalWrite(PIN_STEP, LOW);
  pinMode(PIN_DIR, OUTPUT);
  if (PIN_EN >= 0) pinMode(PIN_EN, OUTPUT);
  enableMotor(true);
  delay(500);
  Serial.println("\nFutura pendulum - stepper test");
  Serial.printf("%d steps/rev x %d microsteps = %.1f steps/rad (%.4f deg/step)\n",
                STEPS_PER_REV, MICROSTEPS, STEPS_PER_RAD, RAD_PER_STEP * RAD_TO_DEG);
  printHelp();
  printStatus();
}

void loop() {
  if (!Serial.available()) return;
  String line = waitLine();
  if (line.length() == 0) return;
  char cmd = line.charAt(0);
  String rest = line.substring(1); rest.trim();
  float x = rest.toFloat();

  if (line == "help") printHelp();
  else if (line == "ramp") accelRamp();
  else if (line == "speed") speedRamp();
  else if (line.startsWith("limit")) { softLimitDeg = fabsf(line.substring(5).toFloat()); }
  else if (cmd == 't') {
    Serial.println("basic test: +90, -90, 0 ...");
    moveToDeg(90, vmax, amax) && moveToDeg(-90, vmax, amax) && moveToDeg(0, vmax, amax);
  }
  else if (cmd == 'r') moveRelDeg(x, vmax, amax);
  else if (cmd == 'm') moveToDeg(x, vmax, amax);
  else if (cmd == 'z') pos = 0;
  else if (cmd == 'v') { if (x > 0) vmax = x; }
  else if (cmd == 'a') { if (x > 0) amax = x; }
  else if (cmd == 'o') {
    int sp = rest.indexOf(' ');
    float amp = rest.toFloat();
    int n = sp > 0 ? rest.substring(sp + 1).toInt() : 3;
    oscillate(amp, max(n, 1), vmax, amax);
  }
  else if (cmd == 'e') enableMotor(true);
  else if (cmd == 'd') enableMotor(false);
  else if (cmd != 'p') { Serial.println("?"); printHelp(); }
  printStatus();
}
