#define LED_GPIO    18    // PWM output pin (was 5)
#define PWM_FREQ    1000
#define PWM_RES     12    // 12-bit PWM to match the 12-bit ADC result
#define AN_POT_PIN  2     // ADC input pin (was 35), GPIO2 = ADC2_CH2

int AN_Pot_Result = 0;

void setup()
{
  ledcAttach(LED_GPIO, PWM_FREQ, PWM_RES); // Core 3.x: pin-based LEDC (no channel)
  Serial.begin(115200);
}

void loop()
{
  
  AN_Pot_Result = analogRead(AN_POT_PIN);
  ledcWrite(LED_GPIO, AN_Pot_Result);      // Core 3.x: write by pin
  Serial.println(AN_Pot_Result);
  delay(1000);
}