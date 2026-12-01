// 433 MHz ASK transmitter (FS1000A on D1/TX). Sends the potentiometer (A0) and the
// button (D2) ten times per second as a framed packet through the hardware UART at
// 2400 baud, the classic "Serial over a cheap RF link" setup.
//
// Packet: 0x55 0x55 0x55 (preamble: lets the receiver's data slicer settle), 0x7E (start),
//         seq, pot high, pot low, buttons, checksum (sum of seq..buttons, inverted).
#include <Arduino.h>

const uint8_t PIN_POT = A0;
const uint8_t PIN_BTN = 2;

uint8_t seq = 0;

void setup() {
  pinMode(LED_BUILTIN, OUTPUT);
  pinMode(PIN_BTN, INPUT_PULLUP);
  Serial.begin(2400);
}

void loop() {
  static uint32_t last = 0;
  uint32_t now = millis();
  if (now - last < 100) return;
  last = now;
  uint16_t pot = analogRead(PIN_POT);
  uint8_t buttons = digitalRead(PIN_BTN) ? 0 : 1;
  uint8_t body[4] = { seq, (uint8_t)(pot >> 8), (uint8_t)pot, buttons };
  uint8_t sum = 0;
  for (uint8_t i = 0; i < 4; i++) sum += body[i];
  digitalWrite(LED_BUILTIN, HIGH);
  Serial.write(0x55); Serial.write(0x55); Serial.write(0x55);
  Serial.write(0x7E);
  Serial.write(body, 4);
  Serial.write((uint8_t)~sum);
  Serial.flush();
  digitalWrite(LED_BUILTIN, LOW);
  seq++;
}
