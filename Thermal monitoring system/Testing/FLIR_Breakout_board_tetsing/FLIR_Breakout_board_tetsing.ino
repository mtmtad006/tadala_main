// GPIO22->J2-5 (SDA), GPIO23->J2-8 (SCL), GPIO6->J2-7 (CLK), GPIO10->J2-10 (CS)
const int pins[] = {22, 23, 6, 10};
void setup() {
  Serial.begin(115200);
  for (int p : pins) pinMode(p, OUTPUT);
}
void loop() {
  for (int p : pins) {
    Serial.printf("GPIO%d HIGH\n", p);
    digitalWrite(p, HIGH); delay(4000);
    digitalWrite(p, LOW);  delay(1000);
  }
}