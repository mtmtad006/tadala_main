// ESP32-C6 ADC example (Arduino-ESP32 core 3.x)
// Potentiometer wiper -> GPIO2 (ADC1_CH2)

const int POT_PIN = 2;

void setup() {
  Serial.begin(115200);

  analogReadResolution(12);        // 12-bit: readings from 0 to 4095
  analogSetAttenuation(ADC_11db);  // lets the ADC measure up to ~3.1 V
}

void loop() {
  int raw = analogRead(POT_PIN);
  int mV  = analogReadMilliVolts(POT_PIN);

  Serial.printf("Raw: %d  Voltage: %d mV\n", raw, mV);
  delay(1000);
}