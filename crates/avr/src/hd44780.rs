//! HD44780 character LCD controller (16×2) behind a PCF8574 I²C port expander, the
//! usual "LCD1602 + I²C backpack" module. The PCF8574 latches every byte the master
//! writes on its eight quasi-bidirectional outputs, wired on the backpack as
//! P0 = RS, P1 = R/W, P2 = E, P3 = backlight transistor, P4..P7 = D4..D7. The HD44780
//! samples the data lines on the falling edge of E, so the firmware has to toggle E
//! through I²C writes exactly as on the real module (4-bit mode, init by instruction).

use std::any::Any;
use std::sync::{Arc, Mutex};

use crate::i2c::I2cSlave;

/// Emulated LCD1602 module (PCF8574 + HD44780U with the A00 character ROM).
#[derive(Debug, Clone)]
pub struct Lcd1602 {
    pub address: u8,
    /// PCF8574 output latch (power-on: all high).
    pub port: u8,
    /// Display data RAM (80 bytes: 0x00..0x27 line 1, 0x40..0x67 line 2).
    pub ddram: [u8; 128],
    /// Character generator RAM: 8 user glyphs of 8 rows (5 LSBs used).
    pub cgram: [u8; 64],
    pub eight_bit: bool,
    pub two_lines: bool,
    pub display_on: bool,
    pub cursor_on: bool,
    pub blink_on: bool,
    /// Entry mode: increment (true) or decrement; shift the display on write.
    pub increment: bool,
    pub entry_shift: bool,
    /// Display shift (characters, 0..40).
    pub shift: u8,
    /// Address counter and which RAM it points into.
    pub addr: u8,
    pub cgram_mode: bool,
    /// Function set received since power-up (otherwise the panel shows the classic
    /// row of dark boxes of an uninitialised 1-line HD44780).
    pub initialised: bool,
    pending_nibble: Option<u8>,
    pub powered: bool,
    pub version: u64,
    pub bytes_received: u64,
    pub instructions: u64,
}

pub type Lcd1602Handle = Arc<Mutex<Lcd1602>>;

impl Lcd1602 {
    pub fn new(address: u8) -> Self {
        Self {
            address,
            port: 0xFF,
            ddram: [0x20; 128],
            cgram: [0; 64],
            eight_bit: true,
            two_lines: false,
            display_on: false,
            cursor_on: false,
            blink_on: false,
            increment: true,
            entry_shift: false,
            shift: 0,
            addr: 0,
            cgram_mode: false,
            initialised: false,
            pending_nibble: None,
            powered: false,
            version: 0,
            bytes_received: 0,
            instructions: 0,
        }
    }

    /// Power cycle: the HD44780 internal reset runs and RAM content is lost.
    pub fn set_powered(&mut self, on: bool) {
        if on == self.powered {
            return;
        }
        let address = self.address;
        *self = Self::new(address);
        self.powered = on;
        self.version += 1;
    }

    pub fn backlight(&self) -> bool {
        self.powered && self.port & 0x08 != 0
    }

    /// I²C byte to the PCF8574: update the outputs, clock the LCD on E falling.
    pub fn write_port(&mut self, byte: u8) {
        self.bytes_received += 1;
        let prev = self.port;
        self.port = byte;
        if (prev ^ byte) & 0x08 != 0 {
            self.version += 1;
        }
        if prev & 0x04 != 0 && byte & 0x04 == 0 {
            // E falling edge: sample RS, R/W and D4..D7 as they were while E was high.
            let rs = prev & 0x01 != 0;
            let rw = prev & 0x02 != 0;
            if rw {
                return;
            }
            let nibble = prev >> 4;
            if self.eight_bit {
                // D0..D3 are not wired on the backpack: they read as 0.
                self.execute(rs, nibble << 4);
            } else if let Some(hi) = self.pending_nibble.take() {
                self.execute(rs, (hi << 4) | nibble);
            } else {
                self.pending_nibble = Some(nibble);
            }
        }
    }

    fn advance(&mut self) {
        if self.cgram_mode {
            self.addr = if self.increment { (self.addr + 1) & 0x3F } else { self.addr.wrapping_sub(1) & 0x3F };
            return;
        }
        let a = self.addr;
        self.addr = if self.increment {
            match a {
                0x27 => 0x40,
                0x67 => 0x00,
                _ => a + 1,
            }
        } else {
            match a {
                0x00 => 0x67,
                0x40 => 0x27,
                _ => a - 1,
            }
        };
        if !self.two_lines && self.increment && a == 0x4F {
            self.addr = 0;
        }
    }

    fn execute(&mut self, rs: bool, b: u8) {
        self.instructions += 1;
        self.version += 1;
        if rs {
            if self.cgram_mode {
                self.cgram[(self.addr & 0x3F) as usize] = b & 0x1F;
            } else {
                self.ddram[(self.addr & 0x7F) as usize] = b;
                if self.entry_shift {
                    self.shift = if self.increment { (self.shift + 1) % 40 } else { (self.shift + 39) % 40 };
                }
            }
            self.advance();
            return;
        }
        if b & 0x80 != 0 {
            self.cgram_mode = false;
            self.addr = b & 0x7F;
        } else if b & 0x40 != 0 {
            self.cgram_mode = true;
            self.addr = b & 0x3F;
        } else if b & 0x20 != 0 {
            self.eight_bit = b & 0x10 != 0;
            self.two_lines = b & 0x08 != 0;
            self.pending_nibble = None;
            self.initialised = true;
        } else if b & 0x10 != 0 {
            let right = b & 0x04 != 0;
            if b & 0x08 != 0 {
                self.shift = if right { (self.shift + 39) % 40 } else { (self.shift + 1) % 40 };
            } else {
                let inc = self.increment;
                self.increment = right;
                self.advance();
                self.increment = inc;
            }
        } else if b & 0x08 != 0 {
            self.display_on = b & 0x04 != 0;
            self.cursor_on = b & 0x02 != 0;
            self.blink_on = b & 0x01 != 0;
        } else if b & 0x04 != 0 {
            self.increment = b & 0x02 != 0;
            self.entry_shift = b & 0x01 != 0;
        } else if b & 0x02 != 0 {
            self.addr = 0;
            self.cgram_mode = false;
            self.shift = 0;
        } else if b & 0x01 != 0 {
            self.ddram = [0x20; 128];
            self.addr = 0;
            self.cgram_mode = false;
            self.shift = 0;
            self.increment = true;
        }
    }

    /// Character code shown at (column, row) of the 16×2 window.
    pub fn char_at(&self, col: usize, row: usize) -> u8 {
        let off = (col + self.shift as usize) % 40;
        self.ddram[row * 0x40 + off]
    }

    /// The visible text (for tests and the inspector).
    pub fn text(&self, row: usize) -> String {
        (0..16)
            .map(|c| match self.char_at(c, row) {
                ch @ 0x20..=0x7D => ch as char,
                0x7E => '→',
                0x7F => '←',
                0xFF => '█',
                _ => '?',
            })
            .collect()
    }

    /// Row bits (5 LSBs, bit 4 = leftmost column) of `code`, row 0..8.
    pub fn glyph_row(&self, code: u8, row: usize) -> u8 {
        match code {
            0x00..=0x0F => self.cgram[((code & 7) as usize) * 8 + row] & 0x1F,
            0x20..=0x7F if row < 7 => {
                let cols = match code {
                    0x5C => [0x15, 0x16, 0x7C, 0x16, 0x15],
                    0x7F => [0x08, 0x1C, 0x2A, 0x08, 0x08],
                    _ => ASCII[(code - 0x20) as usize],
                };
                (0..5).fold(0u8, |acc, c| acc | (((cols[c] >> row) & 1) << (4 - c)))
            }
            0xFF => 0x1F,
            _ => 0,
        }
    }

    /// Dot state of the panel: 0 = off, 1 = on. `cell` is (col 0..16, row 0..2),
    /// `dot` is (x 0..5, y 0..8). `blink_phase` drives the blinking block cursor.
    pub fn dot(&self, col: usize, row: usize, x: usize, y: usize, blink_phase: bool) -> bool {
        if !self.powered {
            return false;
        }
        if !self.initialised || !self.two_lines && !self.display_on {
            // 1/8 duty bias after the internal reset: the first row of cells goes dark.
            return row == 0;
        }
        if !self.display_on {
            return false;
        }
        if !self.two_lines && row == 1 {
            return false;
        }
        let at_cursor = !self.cgram_mode && {
            let line = if self.addr >= 0x40 { 1 } else { 0 };
            let off = (self.addr as usize & 0x3F) as isize - self.shift as isize;
            line == row && off.rem_euclid(40) as usize == col
        };
        if at_cursor && self.blink_on && blink_phase {
            return true;
        }
        if at_cursor && self.cursor_on && y == 7 {
            return true;
        }
        let bits = self.glyph_row(self.char_at(col, row), y);
        bits & (0x10 >> x) != 0
    }
}

/// Adapter registering a shared LCD1602 backpack on the bus.
pub struct SharedLcd1602(pub Lcd1602Handle);

impl I2cSlave for SharedLcd1602 {
    fn address(&self) -> u8 {
        self.0.lock().map(|d| d.address).unwrap_or(0x27)
    }
    fn powered(&self) -> bool {
        self.0.lock().map(|d| d.powered).unwrap_or(false)
    }
    fn write(&mut self, byte: u8) -> bool {
        self.0.lock().map(|mut d| d.write_port(byte)).is_ok()
    }
    fn read(&mut self) -> u8 {
        self.0.lock().map(|d| d.port).unwrap_or(0xFF)
    }
    fn as_any(&self) -> &dyn Any {
        self
    }
}

/// 5×7 glyphs for 0x20..0x7E, column-major, LSB = top row.
const ASCII: [[u8; 5]; 95] = [
    [0x00, 0x00, 0x00, 0x00, 0x00], [0x00, 0x00, 0x5F, 0x00, 0x00], [0x00, 0x07, 0x00, 0x07, 0x00], [0x14, 0x7F, 0x14, 0x7F, 0x14], [0x24, 0x2A, 0x7F, 0x2A, 0x12], [0x23, 0x13, 0x08, 0x64, 0x62],
    [0x36, 0x49, 0x55, 0x22, 0x50], [0x00, 0x05, 0x03, 0x00, 0x00], [0x00, 0x1C, 0x22, 0x41, 0x00], [0x00, 0x41, 0x22, 0x1C, 0x00], [0x08, 0x2A, 0x1C, 0x2A, 0x08], [0x08, 0x08, 0x3E, 0x08, 0x08],
    [0x00, 0x50, 0x30, 0x00, 0x00], [0x08, 0x08, 0x08, 0x08, 0x08], [0x00, 0x60, 0x60, 0x00, 0x00], [0x20, 0x10, 0x08, 0x04, 0x02], [0x3E, 0x51, 0x49, 0x45, 0x3E], [0x00, 0x42, 0x7F, 0x40, 0x00],
    [0x42, 0x61, 0x51, 0x49, 0x46], [0x21, 0x41, 0x45, 0x4B, 0x31], [0x18, 0x14, 0x12, 0x7F, 0x10], [0x27, 0x45, 0x45, 0x45, 0x39], [0x3C, 0x4A, 0x49, 0x49, 0x30], [0x01, 0x71, 0x09, 0x05, 0x03],
    [0x36, 0x49, 0x49, 0x49, 0x36], [0x06, 0x49, 0x49, 0x29, 0x1E], [0x00, 0x36, 0x36, 0x00, 0x00], [0x00, 0x56, 0x36, 0x00, 0x00], [0x00, 0x08, 0x14, 0x22, 0x41], [0x14, 0x14, 0x14, 0x14, 0x14],
    [0x41, 0x22, 0x14, 0x08, 0x00], [0x02, 0x01, 0x51, 0x09, 0x06], [0x32, 0x49, 0x79, 0x41, 0x3E], [0x7E, 0x11, 0x11, 0x11, 0x7E], [0x7F, 0x49, 0x49, 0x49, 0x36], [0x3E, 0x41, 0x41, 0x41, 0x22],
    [0x7F, 0x41, 0x41, 0x22, 0x1C], [0x7F, 0x49, 0x49, 0x49, 0x41], [0x7F, 0x09, 0x09, 0x01, 0x01], [0x3E, 0x41, 0x41, 0x51, 0x32], [0x7F, 0x08, 0x08, 0x08, 0x7F], [0x00, 0x41, 0x7F, 0x41, 0x00],
    [0x20, 0x40, 0x41, 0x3F, 0x01], [0x7F, 0x08, 0x14, 0x22, 0x41], [0x7F, 0x40, 0x40, 0x40, 0x40], [0x7F, 0x02, 0x04, 0x02, 0x7F], [0x7F, 0x04, 0x08, 0x10, 0x7F], [0x3E, 0x41, 0x41, 0x41, 0x3E],
    [0x7F, 0x09, 0x09, 0x09, 0x06], [0x3E, 0x41, 0x51, 0x21, 0x5E], [0x7F, 0x09, 0x19, 0x29, 0x46], [0x46, 0x49, 0x49, 0x49, 0x31], [0x01, 0x01, 0x7F, 0x01, 0x01], [0x3F, 0x40, 0x40, 0x40, 0x3F],
    [0x1F, 0x20, 0x40, 0x20, 0x1F], [0x7F, 0x20, 0x18, 0x20, 0x7F], [0x63, 0x14, 0x08, 0x14, 0x63], [0x03, 0x04, 0x78, 0x04, 0x03], [0x61, 0x51, 0x49, 0x45, 0x43], [0x00, 0x00, 0x7F, 0x41, 0x41],
    [0x02, 0x04, 0x08, 0x10, 0x20], [0x41, 0x41, 0x7F, 0x00, 0x00], [0x04, 0x02, 0x01, 0x02, 0x04], [0x40, 0x40, 0x40, 0x40, 0x40], [0x00, 0x01, 0x02, 0x04, 0x00], [0x20, 0x54, 0x54, 0x54, 0x78],
    [0x7F, 0x48, 0x44, 0x44, 0x38], [0x38, 0x44, 0x44, 0x44, 0x20], [0x38, 0x44, 0x44, 0x48, 0x7F], [0x38, 0x54, 0x54, 0x54, 0x18], [0x08, 0x7E, 0x09, 0x01, 0x02], [0x08, 0x14, 0x54, 0x54, 0x3C],
    [0x7F, 0x08, 0x04, 0x04, 0x78], [0x00, 0x44, 0x7D, 0x40, 0x00], [0x20, 0x40, 0x44, 0x3D, 0x00], [0x00, 0x7F, 0x10, 0x28, 0x44], [0x00, 0x41, 0x7F, 0x40, 0x00], [0x7C, 0x04, 0x18, 0x04, 0x78],
    [0x7C, 0x08, 0x04, 0x04, 0x78], [0x38, 0x44, 0x44, 0x44, 0x38], [0x7C, 0x14, 0x14, 0x14, 0x08], [0x08, 0x14, 0x14, 0x18, 0x7C], [0x7C, 0x08, 0x04, 0x04, 0x08], [0x48, 0x54, 0x54, 0x54, 0x20],
    [0x04, 0x3F, 0x44, 0x40, 0x20], [0x3C, 0x40, 0x40, 0x20, 0x7C], [0x1C, 0x20, 0x40, 0x20, 0x1C], [0x3C, 0x40, 0x30, 0x40, 0x3C], [0x44, 0x28, 0x10, 0x28, 0x44], [0x0C, 0x50, 0x50, 0x50, 0x3C],
    [0x44, 0x64, 0x54, 0x4C, 0x44], [0x00, 0x08, 0x36, 0x41, 0x00], [0x00, 0x00, 0x7F, 0x00, 0x00], [0x00, 0x41, 0x36, 0x08, 0x00], [0x08, 0x08, 0x2A, 0x1C, 0x08],
];

#[cfg(test)]
mod tests {
    use super::*;

    /// Send one byte the way LiquidCrystal_I2C does: two nibbles, each with an E pulse.
    fn send(lcd: &mut Lcd1602, b: u8, rs: bool) {
        for n in [b & 0xF0, (b << 4) & 0xF0] {
            let base = n | 0x08 | u8::from(rs);
            lcd.write_port(base);
            lcd.write_port(base | 0x04);
            lcd.write_port(base);
        }
    }

    #[test]
    fn four_bit_init_and_text() {
        let mut lcd = Lcd1602::new(0x27);
        lcd.set_powered(true);
        assert!(lcd.dot(0, 0, 0, 0, false), "uninitialised panel shows dark boxes");
        for n in [0x30, 0x30, 0x30, 0x20] {
            lcd.write_port(n | 0x08);
            lcd.write_port(n | 0x0C);
            lcd.write_port(n | 0x08);
        }
        assert!(!lcd.eight_bit);
        send(&mut lcd, 0x28, false);
        send(&mut lcd, 0x0C, false);
        send(&mut lcd, 0x01, false);
        send(&mut lcd, 0x06, false);
        for c in b"HELLO" {
            send(&mut lcd, *c, true);
        }
        send(&mut lcd, 0xC0, false);
        for c in b"line 2" {
            send(&mut lcd, *c, true);
        }
        assert!(lcd.two_lines && lcd.display_on && lcd.backlight());
        assert_eq!(lcd.text(0), "HELLO           ");
        assert_eq!(lcd.text(1), "line 2          ");
        // 'H' top row: X...X
        assert!(lcd.dot(0, 0, 0, 0, false) && !lcd.dot(0, 0, 1, 0, false) && lcd.dot(0, 0, 4, 0, false));
    }
}
