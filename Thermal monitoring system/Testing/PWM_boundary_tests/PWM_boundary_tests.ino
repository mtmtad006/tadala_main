#include "soc/soc_caps.h"

#define PWM_PIN  18

const uint8_t resolutions[] = {1, 2, 4, 8, 10, 12, 13, 14};

void setup()
{
  Serial.begin(115200);
  delay(5000);
  // Default LEDC clock in Arduino core 3.x:
  // 40MHz XTAL on chips that have it (S2, S3, C3, C6, H2), 80MHz APB on the ESP32
#if SOC_LEDC_SUPPORT_XTAL_CLOCK
  uint32_t clk = 40000000;
#else
  uint32_t clk = 80000000;
#endif
  Serial.printf("LEDC clock: %lu Hz\n", (unsigned long)clk);
  Serial.println("Res(bits)  Requested(Hz)  ledcAttach  Actual(Hz)");

  for (uint8_t i = 0; i < sizeof(resolutions); i++)
  {
    uint8_t res = resolutions[i];
    uint32_t fMax = clk >> res;              // f_max = f_clk / 2^res
    uint32_t tests[2] = {fMax, fMax * 2};    // at the limit, then 2x over it
    for (uint8_t t = 0; t < 2; t++)
    {
      bool ok = ledcAttach(PWM_PIN, tests[t], res);
      uint32_t actual = ok ? ledcReadFreq(PWM_PIN) : 0;
      Serial.printf("%9u  %13lu  %10s  %10lu\n", res, (unsigned long)tests[t], ok ? "true" : "false", (unsigned long)actual);
      if (ok)
      {
        ledcDetach(PWM_PIN);
      }
    }
  }
  // Leave the classic 8-bit limit running
  ledcAttach(PWM_PIN, clk >> 8, 8);
  ledcWrite(PWM_PIN, 128);   // 50% duty
  Serial.printf("Now outputting %lu Hz, 8-bit, 50%% duty on GPIO%d\n", (unsigned long)ledcReadFreq(PWM_PIN), PWM_PIN);
}

void loop()
{
}