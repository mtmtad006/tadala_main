#include <Wire.h>

const int SDA_PIN = 22;
const int SCL_PIN = 23;

void setup() {
  Serial.begin(115200);
  delay(2000);                              // camera boots in under 1.2 s
  Wire.begin(SDA_PIN, SCL_PIN, 100000);     // start slow at 100 kHz
}

void loop() {
  Serial.println("Scanning I2C...");
  int found = 0;
  for (uint8_t addr = 1; addr < 127; addr++) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0) {
      Serial.printf("  device at 0x%02X%s\n", addr, addr == 0x2A ? "  <-- Lepton" : "");
      found++;
    }
  }
  if (found == 0) Serial.println("  nothing found - check wiring and Lepton seating");
  delay(2000);
}