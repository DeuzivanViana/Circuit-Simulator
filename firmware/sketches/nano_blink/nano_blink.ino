// Classic Blink + Serial: the built-in LED on D13 toggles every 500 ms.
#include <Arduino.h>

void setup() {
  pinMode(LED_BUILTIN, OUTPUT);
  Serial.begin(9600);
  Serial.println(F("Blink started"));
}

void loop() {
  digitalWrite(LED_BUILTIN, HIGH);
  Serial.print(F("ON  t=")); Serial.println(millis());
  delay(500);
  digitalWrite(LED_BUILTIN, LOW);
  Serial.print(F("OFF t=")); Serial.println(millis());
  delay(500);
}
