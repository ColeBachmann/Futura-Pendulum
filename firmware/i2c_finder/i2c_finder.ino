// AS5600 / I2C finder for the ESP32
// Upload, open Serial Monitor at 115200, press the board's EN/RST button, read the report.
// It (1) checks the SDA/SCL lines on the pins you think you used, then
// (2) tries every usable pin pair to find where the AS5600 (address 0x36) answers.
// Stepper pins 18/19/23 are never touched.

#include <Wire.h>

const int MY_SDA = 22;  // what the encoder sketch uses
const int MY_SCL = 21;

const int CANDIDATES[] = {2, 4, 5, 13, 14, 15, 16, 17, 21, 22, 25, 26, 27, 32, 33};
const int N = sizeof(CANDIDATES) / sizeof(CANDIDATES[0]);

bool probe(int sda, int scl, uint8_t addr) {
  Wire.end();
  if (!Wire.begin(sda, scl, 100000)) return false;
  Wire.setTimeOut(20);
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}

void lineCheck(const char* name, int pin) {
  Wire.end();
  pinMode(pin, INPUT);
  delay(2);
  int level = digitalRead(pin);
  Serial.printf("  %s (GPIO%d) idle level: %s", name, pin, level ? "HIGH (ok, pull-up present)" : "LOW");
  if (!level) {
    pinMode(pin, INPUT_PULLUP);
    delay(2);
    Serial.printf(" -> with ESP32 pull-up: %s", digitalRead(pin) ? "HIGH (board has no pull-up resistor)"
                                                             : "still LOW (something is holding it low: "
                                                               "onboard LED, short, or wrong pin)");
  }
  Serial.println();
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("\n=== I2C / AS5600 finder ===");

  Serial.println("1) Line check on your pins (both should be HIGH when idle):");
  lineCheck("SDA", MY_SDA);
  lineCheck("SCL", MY_SCL);

  Serial.printf("2) AS5600 on SDA=%d SCL=%d: ", MY_SDA, MY_SCL);
  Serial.println(probe(MY_SDA, MY_SCL, 0x36) ? "FOUND" : "no answer");
  Serial.printf("   Swapped (SDA=%d SCL=%d): ", MY_SCL, MY_SDA);
  Serial.println(probe(MY_SCL, MY_SDA, 0x36) ? "FOUND -> SDA and SCL are swapped" : "no answer");

  Serial.println("3) Searching all pin pairs for the AS5600 (takes a few seconds)...");
  int found = 0;
  for (int i = 0; i < N; i++)
    for (int j = 0; j < N; j++) {
      if (i == j) continue;
      if (probe(CANDIDATES[i], CANDIDATES[j], 0x36)) {
        Serial.printf("   AS5600 answers on SDA=GPIO%d SCL=GPIO%d\n", CANDIDATES[i], CANDIDATES[j]);
        found++;
      }
    }
  if (!found)
    Serial.println("   nothing found on any pins -> power/ground problem or the board is not connected");
  Serial.println("=== done (press EN/RST to run again) ===");
}

void loop() {}
