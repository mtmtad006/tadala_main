void setup() {
  // put your setup code here, to run once:
 Serial.begin(115200);
}

void loop() {
  // put your main code here, to run repeatedly:
Serial.println("Flash OK");
  neopixelWrite(8, 0, 20, 0);  // green on (values are 0-255)
  delay(500);
  neopixelWrite(8, 20, 0, 0);   // red on 
  delay(500);
  neopixelWrite(8, 0, 0, 20);  // blue on 
  delay(500);
}
