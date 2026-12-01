// Minimal SSD1306 128x64 framebuffer driver (no external libraries).
// The transport is provided by the sketch: oled_begin_tx(), oled_tx(byte), oled_end_tx().
#pragma once
#include <Arduino.h>
#include "font5x7.h"

void oled_begin_tx();
void oled_tx(uint8_t b);
void oled_end_tx();

static uint8_t oled_buf[1024];

static void oled_cmd(uint8_t c) { oled_begin_tx(); oled_tx(0x00); oled_tx(c); oled_end_tx(); }

static void oled_init() {
  static const uint8_t init[] PROGMEM = {
    0xAE, 0xD5, 0x80, 0xA8, 0x3F, 0xD3, 0x00, 0x40, 0x8D, 0x14, 0x20, 0x00,
    0xA1, 0xC8, 0xDA, 0x12, 0x81, 0xCF, 0xD9, 0xF1, 0xDB, 0x40, 0xA4, 0xA6, 0xAF };
  for (uint8_t i = 0; i < sizeof(init); i++) oled_cmd(pgm_read_byte(&init[i]));
}

static void oled_clear() { memset(oled_buf, 0, sizeof(oled_buf)); }

static void oled_pixel(int x, int y, bool on) {
  if (x < 0 || x > 127 || y < 0 || y > 63) return;
  if (on) oled_buf[x + (y >> 3) * 128] |= (1 << (y & 7));
  else oled_buf[x + (y >> 3) * 128] &= ~(1 << (y & 7));
}

static void oled_rect(int x, int y, int w, int h, bool fill) {
  for (int i = 0; i < w; i++)
    for (int j = 0; j < h; j++)
      if (fill || i == 0 || j == 0 || i == w - 1 || j == h - 1) oled_pixel(x + i, y + j, true);
}

static void oled_char(int x, int y, char c, uint8_t scale) {
  if (c < 32 || c > 126) c = '?';
  const uint8_t* g = FONT5X7 + (c - 32) * 5;
  for (uint8_t col = 0; col < 5; col++) {
    uint8_t bits = pgm_read_byte(g + col);
    for (uint8_t row = 0; row < 8; row++)
      if (bits & (1 << row))
        for (uint8_t sx = 0; sx < scale; sx++)
          for (uint8_t sy = 0; sy < scale; sy++) oled_pixel(x + col * scale + sx, y + row * scale + sy, true);
  }
}

static void oled_text(int x, int y, const char* s, uint8_t scale = 1) {
  while (*s) { oled_char(x, y, *s++, scale); x += 6 * scale; }
}

static void oled_display() {
  oled_cmd(0x21); oled_cmd(0); oled_cmd(127);
  oled_cmd(0x22); oled_cmd(0); oled_cmd(7);
  for (uint16_t i = 0; i < 1024; i += 16) {
    oled_begin_tx();
    oled_tx(0x40);
    for (uint8_t k = 0; k < 16; k++) oled_tx(oled_buf[i + k]);
    oled_end_tx();
  }
}
