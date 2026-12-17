// TMC2209 StallGuard test (BigTreeTech TMC2209 + ESP32)
// =====================================================
// Shows the driver's load reading (SG_RESULT) while the arm turns, so you can see what a
// stall against the nub looks like before we use it for homing.
//
// Library: install "TMCStepper" by teemuatlut (Arduino IDE -> Tools -> Manage Libraries).
//
// WIRING (in addition to STEP/DIR/EN, which stay as they are)
//   driver PDN/UART pin --------------------- ESP32 GPIO16 (RX2)
//   driver PDN/UART pin ---[ 1k resistor ]--- ESP32 GPIO17 (TX2)
//   (470 ohm ... 2.2k is fine)
//
// Serial Monitor 115200, "Newline":
//   l / r   run the arm left / right at the test speed, printing the load reading every 20 ms.
//           Let it reach the nub and watch the number drop. Any key stops it (also stops after 4 s).
//   + / -   test speed x1.25 / /1.25            (StallGuard needs some speed to work)
//   i <mA>  motor current, e.g.  i 600          (start low; ~70% of your motor's rated current)
//   s <n>   auto-stop when the reading falls to n or below (0 = off), e.g.  s 40
//   p       print settings
//
// Before the first 'l'/'r': with the 12 V off, move the arm by hand to the middle of its range.

#include <TMCStepper.h>

const int STEP_PIN = 18;
const int DIR_PIN  = 19;
const int EN_PIN   = 23;          // LOW = driver on
const int UART_RX  = 16;
const int UART_TX  = 17;
const float R_SENSE = 0.11f;      // BigTreeTech TMC2209 sense resistors

const int MICROSTEPS = 16;
const float USTEPS_PER_DEG = 200.0f * MICROSTEPS / 360.0f;

TMC2209Stepper* drv = nullptr;
float speedDps = 90;              // test speed, deg/s
int   currentMa = 600;
int   stopBelow = 0;              // auto-stop threshold (0 = off)

// The driver's internal step generator: microsteps/s = VACTUAL * 0.715 (12 MHz clock)
int32_t vactualFor(float dps) { return (int32_t)(dps * USTEPS_PER_DEG / 0.715f); }

bool findDriver() {
  for (uint8_t addr = 0; addr < 4; addr++) {
    TMC2209Stepper* d = new TMC2209Stepper(&Serial2, R_SENSE, addr);
    d->begin();
    if (d->test_connection() == 0) {
      Serial.printf("Driver answered at address %d, chip version 0x%02X (TMC2209 = 0x21)\n",
                    addr, d->version());
      drv = d;
      return true;
    }
    delete d;
  }
  return false;
}

void configure() {
  drv->pdn_disable(true);         // PDN pin is used for UART, not power-down
  drv->I_scale_analog(false);     // current set here in software, not by the Vref screw
  drv->mstep_reg_select(true);    // microsteps set here, not by MS1/MS2
  drv->microsteps(MICROSTEPS);
  drv->rms_current(currentMa, 0.5f);   // run current, hold at 50%
  drv->toff(4);
  drv->blank_time(24);
  drv->en_spreadCycle(false);     // StealthChop: StallGuard on the TMC2209 only works in this mode
  drv->pwm_autoscale(true);
  drv->TCOOLTHRS(0xFFFFF);        // report StallGuard at all speeds (for this test)
  drv->SGTHRS(0);
  drv->VACTUAL(0);
}

void run(int dir) {
  Serial.printf("running %s at %.0f deg/s - any key stops\n", dir < 0 ? "LEFT" : "RIGHT", speedDps);
  Serial.println("  time_ms  SG_RESULT   (high = turning freely, low = straining / stalled)");
  int32_t v = vactualFor(speedDps);
  drv->VACTUAL(dir * v);
  uint32_t t0 = millis(), tPrint = 0;
  int minSeen = 9999;
  while (millis() - t0 < 4000) {
    if (Serial.available()) { while (Serial.available()) Serial.read(); break; }
    if (millis() - tPrint >= 20) {
      tPrint = millis();
      int sg = drv->SG_RESULT();
      uint32_t t = millis() - t0;
      if (t > 300) minSeen = min(minSeen, sg);     // ignore the start-up
      Serial.printf("  %6lu  %5d  ", t, sg);
      for (int k = 0; k < sg / 10 && k < 50; k++) Serial.print('#');   // bar graph
      Serial.println();
      if (stopBelow > 0 && t > 300 && sg <= stopBelow) { Serial.println("  AUTO-STOP: stall detected"); break; }
    }
  }
  drv->VACTUAL(0);
  Serial.printf("stopped. Lowest reading after start-up: %d\n", minSeen);
}

void printSettings() {
  Serial.printf("speed %.0f deg/s | current %d mA | auto-stop %s",
                speedDps, currentMa, stopBelow ? "" : "off");
  if (stopBelow) Serial.printf("at <= %d", stopBelow);
  Serial.println();
}

void setup() {
  delay(1000);
  Serial.begin(115200);
  pinMode(STEP_PIN, OUTPUT); digitalWrite(STEP_PIN, LOW);
  pinMode(DIR_PIN, OUTPUT);  digitalWrite(DIR_PIN, LOW);
  pinMode(EN_PIN, OUTPUT);   digitalWrite(EN_PIN, LOW);
  Serial2.begin(115200, SERIAL_8N1, UART_RX, UART_TX);
  delay(500);
  Serial.println("\nTMC2209 StallGuard test");
  if (!findDriver()) {
    Serial.println("NO REPLY from the driver. Check: 12 V connected (the driver needs it to talk),");
    Serial.println("PDN/UART pin -> GPIO16 and -> resistor -> GPIO17, and the shared GND. Then press EN/RST.");
    return;
  }
  configure();
  printSettings();
  Serial.println("commands: l r | + - | i <mA> | s <n> | p");
}

void loop() {
  if (!drv || !Serial.available()) return;
  String line = Serial.readStringUntil('\n');
  line.trim();
  if (line.length() == 0) return;
  char c = line.charAt(0);
  int n = line.substring(1).toInt();
  if (c == 'l') run(-1);
  else if (c == 'r') run(+1);
  else if (c == '+') speedDps *= 1.25f;
  else if (c == '-') speedDps /= 1.25f;
  else if (c == 'i' && n > 0) { currentMa = n; drv->rms_current(currentMa, 0.5f); }
  else if (c == 's') stopBelow = max(n, 0);
  printSettings();
}
