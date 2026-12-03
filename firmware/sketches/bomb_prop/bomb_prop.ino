// Toy game-prop countdown timer (the "bomb" of team shooter games, as used for airsoft
// and escape rooms). It only shows a countdown on an LCD and beeps: there is nothing
// else attached. Arduino Nano, 16x2 LCD on a PCF8574 I2C backpack (A4/A5), 4x3 matrix
// keypad (rows D2..D5, columns D6..D8), active buzzer through an NPN on D9, red LED on
// D10, green LED on D11.
//
// Use: type a 4..7 digit code and press # to arm. The timer counts down from 40 s with
// beeps that speed up. Type the same code and # to defuse. * clears the entry.

#include <Arduino.h>
#include <Wire.h>

// ---- LCD1602 over a PCF8574: P0 RS, P1 RW, P2 E, P3 backlight, P4..P7 D4..D7.
static const uint8_t LCD_ADDR = 0x27;
static const uint8_t LCD_RS = 0x01, LCD_E = 0x04, LCD_BL = 0x08;

// One nibble = three port writes (E low, E high, E low) in a single I2C transfer.
static void lcdNibbles(uint8_t value, uint8_t rs, bool both) {
  Wire.beginTransmission(LCD_ADDR);
  uint8_t hi = (value & 0xF0) | rs | LCD_BL;
  Wire.write(hi);
  Wire.write(hi | LCD_E);
  Wire.write(hi);
  if (both) {
    uint8_t lo = ((value << 4) & 0xF0) | rs | LCD_BL;
    Wire.write(lo);
    Wire.write(lo | LCD_E);
    Wire.write(lo);
  }
  Wire.endTransmission();
}

static void lcdCommand(uint8_t c) {
  lcdNibbles(c, 0, true);
  if (c <= 0x03) delay(2);  // clear / home take 1.52 ms
}

static void lcdInit() {
  delay(50);  // HD44780 power-on time
  // Reset by instruction: three times "8-bit", then "4-bit" (datasheet figure 24).
  lcdNibbles(0x30, 0, false);
  delay(5);
  lcdNibbles(0x30, 0, false);
  delayMicroseconds(150);
  lcdNibbles(0x30, 0, false);
  lcdNibbles(0x20, 0, false);
  lcdCommand(0x28);  // 4-bit, 2 lines, 5x8
  lcdCommand(0x08);  // display off
  lcdCommand(0x01);  // clear
  lcdCommand(0x06);  // increment, no shift
  lcdCommand(0x0C);  // display on, no cursor
}

// Write a full 16-character line (padded with spaces).
static void lcdLine(uint8_t row, const char *text) {
  lcdCommand(0x80 | (row ? 0x40 : 0x00));
  uint8_t n = 0;
  while (n < 16 && text[n]) lcdNibbles(text[n++], LCD_RS, true);
  while (n++ < 16) lcdNibbles(' ', LCD_RS, true);
}

// ---- Keypad.
static const uint8_t ROWS[4] = {2, 3, 4, 5};
static const uint8_t COLS[3] = {6, 7, 8};
static const char KEYS[12] = {'1', '2', '3', '4', '5', '6', '7', '8', '9', '*', '0', '#'};

static char scanRaw() {
  char found = 0;
  for (uint8_t c = 0; c < 3; c++) {
    pinMode(COLS[c], OUTPUT);
    digitalWrite(COLS[c], LOW);
    delayMicroseconds(20);
    for (uint8_t r = 0; r < 4; r++) {
      if (!digitalRead(ROWS[r])) found = KEYS[r * 3 + c];
    }
    pinMode(COLS[c], INPUT);
  }
  return found;
}

// Debounced: returns a key once when it has been stable for two scans 10 ms apart.
static char getKey() {
  static char last = 0, stable = 0;
  static unsigned long next = 0;
  if ((long)(millis() - next) < 0) return 0;
  next = millis() + 10;
  char k = scanRaw();
  char out = 0;
  if (k == last && k != stable) {
    stable = k;
    out = k;
  }
  last = k;
  return out;
}

// ---- Outputs.
static const uint8_t BUZZER = 9, LED_RED = 10, LED_GREEN = 11;
static unsigned long beepUntil = 0;

static void beep(unsigned int ms) {
  digitalWrite(BUZZER, HIGH);
  beepUntil = millis() + ms;
}

// ---- Game state.
enum State { IDLE, ARMED, DEFUSED, EXPLODED };
static State state = IDLE;
static const unsigned long FUSE_MS = 40000UL;
static char code[8], entry[8];
static uint8_t entryLen = 0;
static unsigned long armedAt = 0, nextBeep = 0, msgUntil = 0;
static long lastShown = -1;

static void showEntry(const char *prompt) {
  char line[17];
  uint8_t n = strlen(prompt);
  memcpy(line, prompt, n);
  for (uint8_t i = 0; i < 7; i++) line[n + i] = i < entryLen ? entry[i] : '_';
  line[n + 7] = 0;
  lcdLine(1, line);
}

static void toIdle() {
  state = IDLE;
  entryLen = 0;
  digitalWrite(LED_RED, LOW);
  digitalWrite(LED_GREEN, LOW);
  lcdLine(0, " TOY PROP TIMER");
  showEntry("Code:   ");
}

static void arm() {
  memcpy(code, entry, entryLen);
  code[entryLen] = 0;
  entryLen = 0;
  state = ARMED;
  armedAt = millis();
  nextBeep = armedAt;
  lastShown = -1;
  Serial.print(F("ARMED code="));
  Serial.println(code);
  showEntry("Defuse: ");
}

void setup() {
  Serial.begin(115200);
  for (uint8_t r = 0; r < 4; r++) pinMode(ROWS[r], INPUT_PULLUP);
  for (uint8_t c = 0; c < 3; c++) pinMode(COLS[c], INPUT);
  pinMode(BUZZER, OUTPUT);
  pinMode(LED_RED, OUTPUT);
  pinMode(LED_GREEN, OUTPUT);
  Wire.begin();
  Wire.setClock(100000);  // the PCF8574 is a 100 kHz part
  lcdInit();
  toIdle();
  Serial.println(F("Toy prop timer ready"));
}

void loop() {
  unsigned long now = millis();
  if (beepUntil && (long)(now - beepUntil) >= 0) {
    digitalWrite(BUZZER, LOW);
    beepUntil = 0;
    if (state == ARMED) digitalWrite(LED_RED, LOW);
  }

  char k = getKey();
  if (k) {
    beep(25);  // key click
    if (k == '*') {
      if (state == DEFUSED || state == EXPLODED) {
        toIdle();
      } else {
        entryLen = 0;
        showEntry(state == ARMED ? "Defuse: " : "Code:   ");
      }
    } else if (k == '#') {
      if (state == IDLE) {
        if (entryLen >= 4) {
          arm();
        } else {
          lcdLine(1, "4-7 digits!");
          msgUntil = now + 1000;
        }
      } else if (state == ARMED) {
        entry[entryLen] = 0;
        if (entryLen > 0 && strcmp(entry, code) == 0) {
          state = DEFUSED;
          unsigned long left = FUSE_MS - (now - armedAt);
          char line[17];
          snprintf(line, sizeof line, "Time left %2lu.%lus", left / 1000, (left / 100) % 10);
          lcdLine(0, "    DEFUSED");
          lcdLine(1, line);
          digitalWrite(LED_RED, LOW);
          digitalWrite(LED_GREEN, HIGH);
          beep(400);
          Serial.println(F("DEFUSED"));
        } else {
          entryLen = 0;
          lcdLine(1, "  WRONG CODE");
          msgUntil = now + 800;
          Serial.println(F("wrong code"));
        }
      }
    } else if ((state == IDLE || state == ARMED) && entryLen < 7) {
      entry[entryLen++] = k;
      showEntry(state == ARMED ? "Defuse: " : "Code:   ");
    }
  }

  if (msgUntil && (long)(now - msgUntil) >= 0) {
    msgUntil = 0;
    if (state == IDLE) showEntry("Code:   ");
    if (state == ARMED) showEntry("Defuse: ");
  }

  if (state == ARMED) {
    now = millis();
    unsigned long elapsed = now - armedAt;
    if (elapsed >= FUSE_MS) {
      state = EXPLODED;
      lcdLine(0, "  *** BOOM ***");
      lcdLine(1, " (toy) * reset");
      digitalWrite(LED_RED, HIGH);
      beep(1500);
      Serial.println(F("TIME UP (toy prop)"));
      return;
    }
    unsigned long left = FUSE_MS - elapsed;
    long tenths = left / 100;
    if (tenths != lastShown) {
      lastShown = tenths;
      char line[17];
      snprintf(line, sizeof line, "ARMED   T-%2ld.%ld s", tenths / 10, tenths % 10);
      lcdLine(0, line);
    }
    if ((long)(now - nextBeep) >= 0) {
      // Beep period shrinks from 1 s to 0.1 s as the fuse burns down.
      unsigned long period = 100 + (900UL * left) / FUSE_MS;
      nextBeep = now + period;
      beep(left < 2000 ? 80 : 60);
      digitalWrite(LED_RED, HIGH);
    }
  }
}
