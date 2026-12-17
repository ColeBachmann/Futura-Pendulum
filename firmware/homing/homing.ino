// Futura pendulum - startup homing using the two nubs (no extra sensors)
// =====================================================================
// How it finds a nub: the arm creeps toward it at a slow, steady speed. When it hits the nub
// the arm stops dead, and the hanging pendulum gets a sudden kick. The AS5600 on the pendulum
// sees that kick within ~10 ms, before the stepper starts skipping steps, and the motor stops.
//
// Startup sequence:
//   1. wait for the pendulum to hang still, move 20 deg right (run-up room)
//   2. creep LEFT until the left nub     -> L
//   3. back off, creep RIGHT to the right nub -> R
//   4. range = R - L, centre = midpoint. Move to the centre and call it 0.
//      Arm angle is then negative to the left, positive to the right, and the
//      soft limits are +/-(range/2 - MARGIN_DEG).
//   5. range is saved in flash and compared with last time (repeatability check)
//
// Serial Monitor 115200, "Newline":
//   l / r  : jog 10 deg (refused past the soft limits)      L / R : jog 1 deg
//   0      : go back to centre (0)                          h     : run homing again
//   p      : print position, limits and pendulum angle      d     : toggle detection debug print
//
// The pendulum MUST be on and hanging freely during homing.

#include <Wire.h>
#include <Preferences.h>

// ---------------- pins (change to match your wiring) ----------------
const int STEP_PIN = 18;
const int DIR_PIN  = 19;          // HIGH = "right" = positive arm angle
const int EN_PIN   = 23;          // LOW = driver on
const int SDA_PIN  = 22;
const int SCL_PIN  = 21;

// ---------------- motor ----------------
const float STEPS_PER_DEG = 200.0f * 16.0f / 360.0f;   // 8.89 microsteps per degree

// ---------------- homing settings ----------------
const float SEEK_SPEED_DPS   = 45.0f;   // creep speed toward a nub, deg/s (slower = gentler, weaker kick)
const float SEEK_RAMP_S      = 1.5f;    // smooth S-shaped speed-up (3x the pendulum's swing period,
                                        // so starting to move doesn't make the pendulum swing)
const float SEEK_ACCEL_DPS2  = 40.0f;   // for the short back-off moves
const float SEEK_MAX_DEG     = 370.0f;  // give up if no nub found within this travel
const float BACKOFF_DEG      = 10.0f;   // back off this far after touching a nub
const float TRIG_ANGLE_DEG   = 1.5f;    // trigger: pendulum moved this far from its resting angle...
const float TRIG_SPEED_DPS   = 40.0f;   // ...or swings faster than this
const float MARGIN_DEG       = 10.0f;   // working limits stay this far inside each nub
const float MOVE_SPEED_DPS   = 90.0f;   // normal moves
const float MOVE_ACCEL_DPS2  = 300.0f;

// ---------------- state ----------------
long  pos = 0;                 // arm position in microsteps (0 = centre after homing)
bool  homed = false;
long  limitSteps = 0;          // soft limit (+/-) in steps
bool  debug = false;
float hangRest = 0;            // pendulum resting angle during homing
Preferences prefs;

// ================= AS5600 =================
int readRaw() {                // 0..4095, or -1 on I2C error
  Wire.beginTransmission(0x36);
  Wire.write(0x0C);
  if (Wire.endTransmission(false) != 0) return -1;
  if (Wire.requestFrom((uint8_t)0x36, (uint8_t)2) != 2) return -1;
  int hi = Wire.read(), lo = Wire.read();
  return ((hi << 8) | lo) & 0x0FFF;
}

float wrapDeg(float a) { while (a > 180) a -= 360; while (a <= -180) a += 360; return a; }

float pendDeg() {              // pendulum angle in degrees, NAN on error
  int raw = readRaw();
  return raw < 0 ? NAN : raw * 360.0f / 4096.0f;
}

// Wait until the pendulum hangs still (spread < 0.8 deg over 0.5 s). Returns its resting angle.
// After bumping a nub it can take a while to stop swinging; touching it lightly speeds this up.
bool waitStill(float &rest, uint32_t timeoutMs = 60000) {
  uint32_t t0 = millis();
  bool told = false;
  while (millis() - t0 < timeoutMs) {
    float first = pendDeg(), lo = 0, hi = 0, sum = 0;
    if (isnan(first)) { Serial.println("encoder read failed (I2C)"); return false; }
    int n = 0;
    for (; n < 50; n++) {                       // 50 samples x 10 ms
      float d = wrapDeg(pendDeg() - first);
      lo = min(lo, d); hi = max(hi, d); sum += d;
      delay(10);
    }
    if (hi - lo < 0.8f) { rest = wrapDeg(first + sum / n); return true; }
    if (!told) { Serial.println("waiting for the pendulum to hang still..."); told = true; }
  }
  Serial.println("pendulum never settled - is something touching it?");
  return false;
}

// ================= stepping =================
inline void stepOnce(int dir) {
  digitalWrite(STEP_PIN, HIGH);
  delayMicroseconds(5);
  digitalWrite(STEP_PIN, LOW);
  pos += dir;
}

inline void setDir(int dir) {
  digitalWrite(DIR_PIN, dir > 0 ? HIGH : LOW);
  delayMicroseconds(5);
}

// Trapezoidal move by n steps (blocking).
void moveSteps(long n, float speedDps, float accelDps2) {
  if (n == 0) return;
  int dir = n > 0 ? 1 : -1;
  long N = labs(n);
  setDir(dir);
  const float v = speedDps * STEPS_PER_DEG, a = accelDps2 * STEPS_PER_DEG;   // steps/s, steps/s^2
  const float vMin = sqrtf(2 * a);
  uint32_t t = micros();
  for (long i = 0; i < N; i++) {
    float vel = sqrtf(2 * a * (float)min(i + 1, N - i));
    vel = constrain(vel, vMin, v);
    uint32_t dt = (uint32_t)(1e6f / vel);
    while ((uint32_t)(micros() - t) < dt) {}
    t += dt;
    stepOnce(dir);
  }
}

bool moveToDeg(float deg) {
  long target = lroundf(deg * STEPS_PER_DEG);
  if (homed && labs(target) > limitSteps) {
    Serial.printf("refused: %.1f deg is outside the working range +/-%.1f deg\n",
                  deg, limitSteps / STEPS_PER_DEG);
    return false;
  }
  moveSteps(target - pos, MOVE_SPEED_DPS, MOVE_ACCEL_DPS2);
  return true;
}

// Creep in direction dir until the pendulum feels the nub. Returns true and leaves pos at the
// contact point, or false if nothing was found within SEEK_MAX_DEG.
bool seekNub(int dir) {
  setDir(dir);
  const long maxSteps = (long)(SEEK_MAX_DEG * STEPS_PER_DEG);
  const uint32_t SAMPLE_US = 5000;              // read the encoder every 5 ms
  float hist[3] = {hangRest, hangRest, hangRest};   // last 3 samples for a 10 ms derivative
  float peakQuiet = 0;                          // largest disturbance seen before contact (for tuning)
  const uint32_t t0 = micros();
  uint32_t t = t0, tSample = t0;
  for (long i = 0; i < maxSteps; i++) {
    // speed: smooth S-curve from 0 to SEEK_SPEED over SEEK_RAMP_S, then constant
    float ts = (micros() - t0) * 1e-6f;
    float frac = ts < SEEK_RAMP_S ? 0.5f * (1 - cosf(PI * ts / SEEK_RAMP_S)) : 1.0f;
    float vel = max(SEEK_SPEED_DPS * frac, 2.0f) * STEPS_PER_DEG;          // steps/s, min 2 deg/s
    uint32_t dt = (uint32_t)(1e6f / vel);
    while ((uint32_t)(micros() - t) < dt) {
      if ((uint32_t)(micros() - tSample) >= SAMPLE_US) {
        tSample += SAMPLE_US;
        float d = pendDeg();
        if (isnan(d)) continue;
        hist[0] = hist[1]; hist[1] = hist[2]; hist[2] = d;
        float dev   = fabsf(wrapDeg(d - hangRest));
        float speed = fabsf(wrapDeg(hist[2] - hist[0])) / 0.010f;   // deg/s
        if (dev > TRIG_ANGLE_DEG || speed > TRIG_SPEED_DPS) {
          if (debug)
            Serial.printf("  trigger: pendulum moved %.2f deg, %.0f deg/s "
                          "(biggest wobble before contact: %.0f%% of the trigger level)\n",
                          dev, speed, 100 * peakQuiet);
          return true;
        }
        peakQuiet = max(peakQuiet, max(dev / TRIG_ANGLE_DEG, speed / TRIG_SPEED_DPS));
      }
    }
    t += dt;
    stepOnce(dir);
  }
  return false;
}

// ================= homing =================
bool home() {
  homed = false;
  digitalWrite(EN_PIN, LOW);
  Serial.println("\nHOMING - keep clear of the arm, let the pendulum hang");

  if (!waitStill(hangRest)) return false;
  pos = 0;
  // The arm needs ~8 deg of run-up before it's fast enough for the bump to show on the pendulum.
  // So first move 20 deg right: if it started right next to the left nub, this gets it clear.
  // (If the right nub is within 20 deg it just buzzes gently against it - harmless at this speed.)
  moveSteps(lroundf(20 * STEPS_PER_DEG), 20, SEEK_ACCEL_DPS2);
  if (!waitStill(hangRest)) return false;
  Serial.println("seeking LEFT nub...");
  if (!seekNub(-1)) { Serial.println("no left nub found - stopping"); return false; }
  long L = pos;
  Serial.printf("  left nub touched\n");
  moveSteps(lroundf(BACKOFF_DEG * STEPS_PER_DEG), SEEK_SPEED_DPS, SEEK_ACCEL_DPS2);

  if (!waitStill(hangRest)) return false;
  Serial.println("seeking RIGHT nub...");
  if (!seekNub(+1)) { Serial.println("no right nub found - stopping"); return false; }
  long R = pos;
  float rangeDeg = (R - L) / STEPS_PER_DEG;
  Serial.printf("  right nub touched. Range between nubs: %.1f deg\n", rangeDeg);
  if (rangeDeg < 2 * MARGIN_DEG + 10) {
    Serial.println("range is implausibly small - a nub was probably detected falsely. Try 'h' again.");
    return false;
  }

  // centre = midpoint; make it 0
  long mid = (L + R) / 2;
  moveSteps(-lroundf(BACKOFF_DEG * STEPS_PER_DEG), SEEK_SPEED_DPS, SEEK_ACCEL_DPS2);  // off the nub first
  moveSteps(mid - pos, MOVE_SPEED_DPS, MOVE_ACCEL_DPS2);
  pos = 0;
  limitSteps = (R - L) / 2 - lroundf(MARGIN_DEG * STEPS_PER_DEG);
  homed = true;

  // repeatability check against last time
  prefs.begin("furuta", false);
  float last = prefs.getFloat("range", NAN);
  prefs.putFloat("range", rangeDeg);
  prefs.end();
  Serial.printf("HOMED. 0 = centre. Nubs at +/-%.1f deg, working range +/-%.1f deg",
                rangeDeg / 2, limitSteps / STEPS_PER_DEG);
  if (!isnan(last)) Serial.printf("  (last time %.1f, difference %+.1f deg)", last, rangeDeg - last);
  Serial.println();
  return true;
}

void printStatus() {
  float d = pendDeg();
  Serial.printf("arm %.1f deg | %s", pos / STEPS_PER_DEG,
                homed ? "" : "NOT HOMED ");
  if (homed) Serial.printf("limits +/-%.1f deg ", limitSteps / STEPS_PER_DEG);
  if (!isnan(d)) Serial.printf("| pendulum %.1f deg from hanging rest", wrapDeg(d - hangRest));
  Serial.println();
}

void setup() {
  Serial.begin(115200);
  pinMode(STEP_PIN, OUTPUT);
  pinMode(DIR_PIN, OUTPUT);
  pinMode(EN_PIN, OUTPUT);
  digitalWrite(EN_PIN, LOW);
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);
  delay(500);
  if (readRaw() < 0) {
    Serial.println("AS5600 not answering - homing needs the encoder. Check wiring, then press EN/RST.");
    return;
  }
  home();
  Serial.println("commands: l r (10 deg)  L R (1 deg)  0 (centre)  h (home)  p (status)  d (debug)");
}

void loop() {
  if (!Serial.available()) return;
  char c = Serial.read();
  float step = 0;
  switch (c) {
    case 'l': step = -10; break;
    case 'r': step = +10; break;
    case 'L': step = -1;  break;
    case 'R': step = +1;  break;
    case '0': if (homed) moveToDeg(0); else Serial.println("not homed - press h"); break;
    case 'h': home(); break;
    case 'd': debug = !debug; Serial.printf("debug %s\n", debug ? "on" : "off"); break;
    case 'p': break;
    default: return;          // ignore newline etc.
  }
  if (step != 0) {
    if (!homed) moveSteps(lroundf(step * STEPS_PER_DEG), MOVE_SPEED_DPS, MOVE_ACCEL_DPS2);
    else moveToDeg(pos / STEPS_PER_DEG + step);
  }
  printStatus();
}
