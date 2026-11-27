// ESP32-C6 LED fade using PWM (analogWrite)
// Requires Arduino-ESP32 core 3.0.0 or newer

#define LED_PIN  18   // GPIO2 -> resistor -> LED anode, LED cathode -> GND

void setup()
{
  // Optional: uncomment BOTH lines to change the defaults.
  // They must come before the first analogWrite().
  // Set resolution first, then frequency.
  // analogWriteResolution(LED_PIN, 10);   // duty range becomes 0 - 1023
  // analogWriteFrequency(LED_PIN, 5000);  // 5 kHz instead of 1 kHz

  // Nothing else is needed: the first analogWrite() call
  // attaches the pin to the LEDC hardware (1 kHz, 8-bit by default).
}

void loop()
{
  // Fade IN: off (0) to fully on (255)
  for (int dutyCycle = 0; dutyCycle <= 255; dutyCycle++)
  {
    analogWrite(LED_PIN, dutyCycle);
    delay(10);   // 256 steps x 10 ms = about 2.5 seconds
  }

  // Fade OUT: fully on (255) back to off (0)
  for (int dutyCycle = 255; dutyCycle >= 0; dutyCycle--)
  {
    analogWrite(LED_PIN, dutyCycle);
    delay(10);   // another 2.5 seconds
  }
}