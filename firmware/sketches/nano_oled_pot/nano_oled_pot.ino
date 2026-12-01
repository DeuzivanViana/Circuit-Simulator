// Arduino Nano demo: potentiometer on A0, LED dimmer on D9 (PWM), push button on D2,
// SSD1306 128x64 OLED on I2C (A4 = SDA, A5 = SCL) and serial telemetry at 115200 baud.
#include <Arduino.h>
#include <Wire.h>
#include "oled_fb.h"

const uint8_t OLED_ADDR = 0x3C;
void oled_begin_tx() { Wire.beginTransmission(OLED_ADDR); }
void oled_tx(uint8_t b) { Wire.write(b); }
void oled_end_tx() { Wire.endTransmission(); }

const uint8_t PIN_POT = A0;
const uint8_t PIN_LED = 9;
const uint8_t PIN_BTN = 2;

uint16_t history[64];
uint8_t hist_pos = 0;
uint16_t presses = 0;
bool last_btn = true;

void setup() {
  pinMode(LED_BUILTIN, OUTPUT);
  pinMode(PIN_LED, OUTPUT);
  pinMode(PIN_BTN, INPUT_PULLUP);
  Serial.begin(115200);
  Wire.begin();
  Wire.setClock(400000);
  oled_init();
  Serial.println(F("Circuit Simulator - Nano OLED demo"));
}

void loop() {
  static uint32_t last_draw = 0, last_print = 0;
  uint32_t now = millis();
  int raw = analogRead(PIN_POT);
  analogWrite(PIN_LED, raw >> 2);
  digitalWrite(LED_BUILTIN, (now / 500) & 1);

  bool btn = digitalRead(PIN_BTN);
  if (!btn && last_btn) presses++;
  last_btn = btn;

  if (now - last_draw >= 40) {
    last_draw = now;
    history[hist_pos] = raw;
    hist_pos = (hist_pos + 1) & 63;
    char line[24];
    oled_clear();
    oled_text(0, 0, "NANO + SSD1306");
    float volts = raw * 5.0 / 1023.0;
    char vbuf[8];
    dtostrf(volts, 4, 2, vbuf);
    snprintf(line, sizeof(line), "%sV", vbuf);
    oled_text(0, 12, line, 2);
    snprintf(line, sizeof(line), "A0=%4d", raw);
    oled_text(80, 12, line);
    snprintf(line, sizeof(line), "BTN %u", presses);
    oled_text(80, 22, line);
    oled_rect(0, 30, 128, 8, false);
    oled_rect(2, 32, (long)raw * 124 / 1023, 4, true);
    for (uint8_t i = 0; i < 64; i++) {
      uint16_t v = history[(hist_pos + i) & 63];
      oled_pixel(i * 2, 63 - (v * 22L / 1023), true);
      oled_pixel(i * 2 + 1, 63 - (v * 22L / 1023), true);
    }
    snprintf(line, sizeof(line), "%lus", now / 1000);
    oled_text(92, 44, line);
    oled_display();
  }
  if (now - last_print >= 500) {
    last_print = now;
    Serial.print(F("t=")); Serial.print(now);
    Serial.print(F(" ms  A0=")); Serial.print(raw);
    Serial.print(F("  V=")); Serial.print(raw * 5.0 / 1023.0, 3);
    Serial.print(F("  presses=")); Serial.println(presses);
  }
}
