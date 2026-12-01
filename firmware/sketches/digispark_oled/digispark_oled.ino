// Digispark (ATtiny85 @ 16.5 MHz) demo: blinks the on-board LED (P1) and drives an
// SSD1306 OLED over software I2C on P0 (SDA) and P2 (SCL) -- the standard Digispark
// I2C pins. RAM is only 512 bytes, so it writes straight into the display RAM.
#include <Arduino.h>
#include "font5x7.h"

#define SDA_BIT 0
#define SCL_BIT 2
#define OLED_ADDR 0x3C

static inline void sda_low()  { DDRB |= _BV(SDA_BIT); }
static inline void sda_high() { DDRB &= ~_BV(SDA_BIT); }
static inline void scl_low()  { DDRB |= _BV(SCL_BIT); }
static inline void scl_high() { DDRB &= ~_BV(SCL_BIT); }

static void i2c_start() { sda_high(); scl_high(); sda_low(); scl_low(); }
static void i2c_stop()  { sda_low(); scl_high(); sda_high(); }
static bool i2c_write(uint8_t b) {
  for (uint8_t i = 0; i < 8; i++) {
    if (b & 0x80) sda_high(); else sda_low();
    scl_high(); scl_low();
    b <<= 1;
  }
  sda_high(); scl_high();
  bool ack = !(PINB & _BV(SDA_BIT));
  scl_low();
  return ack;
}

static void cmd(uint8_t c) { i2c_start(); i2c_write(OLED_ADDR << 1); i2c_write(0x00); i2c_write(c); i2c_stop(); }

static void set_cursor(uint8_t col, uint8_t page) {
  cmd(0xB0 | page); cmd(col & 0x0F); cmd(0x10 | (col >> 4));
}

static void data_begin() { i2c_start(); i2c_write(OLED_ADDR << 1); i2c_write(0x40); }

static void draw_text(uint8_t col, uint8_t page, const char* s) {
  set_cursor(col, page);
  data_begin();
  while (*s) {
    const uint8_t* g = FONT5X7 + (*s++ - 32) * 5;
    for (uint8_t i = 0; i < 5; i++) i2c_write(pgm_read_byte(g + i));
    i2c_write(0);
  }
  i2c_stop();
}

static void clear_screen() {
  for (uint8_t p = 0; p < 8; p++) {
    set_cursor(0, p);
    data_begin();
    for (uint8_t c = 0; c < 128; c++) i2c_write(0);
    i2c_stop();
  }
}

bool oled_ok = false;

void setup() {
  pinMode(1, OUTPUT);
  PORTB &= ~(_BV(SDA_BIT) | _BV(SCL_BIT));
  sda_high(); scl_high();
  delay(50);
  static const uint8_t init[] PROGMEM = {0xAE, 0xD5, 0x80, 0xA8, 0x3F, 0xD3, 0x00, 0x40, 0x8D, 0x14,
                                          0x20, 0x02, 0xA1, 0xC8, 0xDA, 0x12, 0x81, 0xCF, 0xD9, 0xF1,
                                          0xDB, 0x40, 0xA4, 0xA6, 0xAF};
  i2c_start(); oled_ok = i2c_write(OLED_ADDR << 1); i2c_stop();
  for (uint8_t i = 0; i < sizeof(init); i++) cmd(pgm_read_byte(&init[i]));
  clear_screen();
  draw_text(10, 0, "DIGISPARK ATtiny85");
  draw_text(10, 2, "Circuit Simulator");
}

void loop() {
  static uint16_t frame = 0;
  static uint8_t x = 0;
  static int8_t dir = 1;
  digitalWrite(1, (millis() / 250) & 1);
  char buf[22];
  uint32_t s = millis() / 100;
  snprintf(buf, sizeof(buf), "uptime %lu.%lus  ", s / 10, s % 10);
  draw_text(10, 4, buf);
  // Bouncing block on page 6.
  set_cursor(0, 6);
  data_begin();
  for (uint8_t c = 0; c < 128; c++) i2c_write((c >= x && c < x + 12) ? 0x7E : (c % 8 == 0 ? 0x40 : 0x00));
  i2c_stop();
  x += dir * 3;
  if (x >= 114 || x == 0) dir = -dir;
  frame++;
}
