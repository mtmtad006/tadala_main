#define LED_GPIO 18 // GPIO pin 18 on the board 
#define BTN_GPIO 10 // define button pin 
#define DEBOUNCE_MS 50

bool ledState = LOW;
int lastReading = HIGH;
int BTN_State = 1;
unsigned long lastChangeTime = 0 ;
unsigned long pressCount = 0;
void setup() {
  // put your setup code here, to run once:
  Serial.begin(115200);
  pinMode(LED_GPIO, OUTPUT);
  pinMode(BTN_GPIO, INPUT_PULLUP);
  digitalWrite(LED_GPIO, ledState);
  Serial.println("press the button to toggle the LED");  
}

void loop() {
  // put your main code here, to run repeatedly:
 int reading = digitalRead(BTN_GPIO);

  if (reading !=lastReading) {

    lastChangeTime = millis();
    lastReading = reading;
  }

  if ((millis() - lastChangeTime) > DEBOUNCE_MS && reading != BTN_State) {
    BTN_State = reading;
    if (BTN_State == LOW) {
      ledState = !ledState;
      digitalWrite(LED_GPIO, ledState);
      pressCount++;
      Serial.printf("Press #%lu -> LED %s\n", pressCount, ledState ? "ON" : "OFF");
    }
  }
}
