// 433 MHz ASK receiver (XY-MK-5V DATA on D0/RX, 2400 baud). Decodes the packets sent by
// rf_tx, rejecting the receiver's idle noise with the start byte and checksum. Shows the
// remote potentiometer and button on an SSD1306 OLED, dims an LED on D6 with the pot
// value, lights an LED on D4 while the remote button is held, and logs to Serial.
#include <Arduino.h>
#include <Wire.h>
#include "oled_fb.h"

const uint8_t OLED_ADDR = 0x3C;
void oled_begin_tx() { Wire.beginTransmission(OLED_ADDR); }
void oled_tx(uint8_t b) { Wire.write(b); }
void oled_end_tx() { Wire.endTransmission(); }

const uint8_t PIN_DIM = 6;
const uint8_t PIN_BTN_LED = 4;

uint16_t pot = 0;
uint8_t buttons = 0, seq = 0;
uint16_t good = 0, bad = 0, lost = 0;
uint32_t last_rx = 0;

// Packet parser state.
uint8_t state = 0, idx = 0, body[4];

void handle(uint8_t b) {
  if (state == 0) {
    if (b == 0x7E) { state = 1; idx = 0; }
    return;
  }
  if (idx < 4) { body[idx++] = b; return; }
  uint8_t sum = 0;
  for (uint8_t i = 0; i < 4; i++) sum += body[i];
  state = 0;
  if ((uint8_t)~sum != b) { bad++; return; }
  if (good > 0) lost += (uint8_t)(body[0] - seq - 1);
  seq = body[0];
  pot = ((uint16_t)body[1] << 8) | body[2];
  buttons = body[3];
  good++;
  last_rx = millis();
  analogWrite(PIN_DIM, pot >> 2);
  digitalWrite(PIN_BTN_LED, buttons & 1);
  if ((good & 1) == 0) {
    Serial.print('#'); Serial.print(seq);
    Serial.print(F(" pot=")); Serial.print(pot);
    Serial.print(F(" btn=")); Serial.println(buttons & 1);
  }
}

void setup() {
  pinMode(PIN_DIM, OUTPUT);
  pinMode(PIN_BTN_LED, OUTPUT);
  pinMode(LED_BUILTIN, OUTPUT);
  Serial.begin(2400);
  Wire.begin();
  Wire.setClock(400000);
  oled_init();
}

void loop() {
  while (Serial.available()) handle(Serial.read());
  static uint32_t last_draw = 0;
  uint32_t now = millis();
  bool linked = last_rx && now - last_rx < 500;
  digitalWrite(LED_BUILTIN, linked);
  if (now - last_draw < 60) return;
  last_draw = now;
  char line[24];
  oled_clear();
  oled_text(0, 0, "433MHz RX");
  oled_text(70, 0, linked ? "LINK" : "----");
  snprintf(line, sizeof(line), "%4u", pot);
  oled_text(0, 12, line, 2);
  oled_text(56, 12, "pot");
  oled_text(56, 22, (buttons & 1) ? "BTN ON" : "btn off");
  oled_rect(0, 32, 128, 8, false);
  oled_rect(2, 34, (long)pot * 124 / 1023, 4, true);
  snprintf(line, sizeof(line), "ok %u  bad %u", good, bad);
  oled_text(0, 46, line);
  snprintf(line, sizeof(line), "lost %u  #%u", lost, seq);
  oled_text(0, 56, line);
  oled_display();
}
