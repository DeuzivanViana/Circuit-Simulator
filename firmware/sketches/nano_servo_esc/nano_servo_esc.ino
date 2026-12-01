// Servo + drone ESC demo. D9 drives an SG90 servo (544-2400 us pulses at 50 Hz),
// D10 drives an ESC (1000-2000 us at 50 Hz). Pot on A0 sets the throttle / angle.
// Pulses are generated with Timer1 in fast PWM mode 14 (TOP = ICR1), exactly like the
// Servo library hardware path.
#include <Arduino.h>

void setup() {
  Serial.begin(115200);
  pinMode(9, OUTPUT);
  pinMode(10, OUTPUT);
  // Timer1: fast PWM, TOP = ICR1, prescaler 8 -> 0.5 us per tick, 20 ms period.
  TCCR1A = _BV(COM1A1) | _BV(COM1B1) | _BV(WGM11);
  TCCR1B = _BV(WGM13) | _BV(WGM12) | _BV(CS11);
  ICR1 = 40000;
  OCR1A = 1472 * 2;  // servo centered
  OCR1B = 1000 * 2;  // ESC armed at minimum throttle
  Serial.println(F("Arming ESC..."));
  delay(2000);
  Serial.println(F("Ready"));
}

void loop() {
  int raw = analogRead(A0);
  uint16_t servo_us = map(raw, 0, 1023, 544, 2400);
  uint16_t esc_us = map(raw, 0, 1023, 1000, 2000);
  OCR1A = servo_us * 2;
  OCR1B = esc_us * 2;
  static uint32_t last = 0;
  if (millis() - last > 250) {
    last = millis();
    Serial.print(F("servo=")); Serial.print(servo_us);
    Serial.print(F("us esc=")); Serial.print(esc_us); Serial.println(F("us"));
  }
  delay(20);
}
