// Simple stepper test: type l or r in the Serial Monitor (115200 baud)
//   l -> turn 10 degrees left
//   r -> turn 10 degrees right
// If l and r turn the wrong way, swap HIGH and LOW in the two digitalWrite(DIR_PIN, ...) lines.

const int STEP_PIN = 18;
const int DIR_PIN  = 19;
const int EN_PIN   = 23;   // driver enable, LOW = on

const int STEPS_PER_REV = 200 * 16;                     // 200-step motor, 1/16 microstepping
const int STEPS_10_DEG  = STEPS_PER_REV * 10 / 360;      // = 88 steps

void turn(int steps) {
  for (int i = 0; i < steps; i++) {
    digitalWrite(STEP_PIN, HIGH);
    delayMicroseconds(5);
    digitalWrite(STEP_PIN, LOW);
    delayMicroseconds(1000);                             // slow and steady
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(STEP_PIN, OUTPUT);
  pinMode(DIR_PIN, OUTPUT);
  pinMode(EN_PIN, OUTPUT);
  digitalWrite(EN_PIN, LOW);
  Serial.println("Type l or r");
}

void loop() {
  if (Serial.available()) {
    char c = Serial.read();
    if (c == 'l') {
      digitalWrite(DIR_PIN, LOW);
      turn(STEPS_10_DEG);
      Serial.println("left 10 deg");
    } else if (c == 'r') {
      digitalWrite(DIR_PIN, HIGH);
      turn(STEPS_10_DEG);
      Serial.println("right 10 deg");
    }
  }
}
