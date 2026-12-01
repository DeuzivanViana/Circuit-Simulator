//! SSD1306 128×64 / 128×32 monochrome OLED controller (I²C interface).

/// Emulated SSD1306 controller state and graphic display RAM.
#[derive(Debug, Clone)]
pub struct Ssd1306 {
    pub address: u8,
    pub width: usize,
    pub height: usize,
    /// 8 pages × 128 columns.
    pub gddram: [[u8; 128]; 8],
    pub display_on: bool,
    pub charge_pump: bool,
    pub inverted: bool,
    pub entire_on: bool,
    pub contrast: u8,
    pub segment_remap: bool,
    pub com_reverse: bool,
    pub start_line: u8,
    pub offset: u8,
    pub multiplex: u8,
    pub addressing_mode: u8,
    col_start: u8,
    col_end: u8,
    page_start: u8,
    page_end: u8,
    col: u8,
    page: u8,
    /// Electrical power present (set by the co-simulation).
    pub powered: bool,
    /// Incremented on every visible change.
    pub version: u64,
    // Transfer parser state.
    expecting_control: bool,
    continuation: bool,
    data_mode: bool,
    cmd_buf: Vec<u8>,
    /// Total bytes received (diagnostics).
    pub bytes_received: u64,
}

impl Ssd1306 {
    pub fn new(address: u8, height: usize) -> Self {
        Self {
            address,
            width: 128,
            height,
            gddram: [[0; 128]; 8],
            display_on: false,
            charge_pump: false,
            inverted: false,
            entire_on: false,
            contrast: 0x7F,
            segment_remap: false,
            com_reverse: false,
            start_line: 0,
            offset: 0,
            multiplex: (height - 1) as u8,
            addressing_mode: 2,
            col_start: 0,
            col_end: 127,
            page_start: 0,
            page_end: 7,
            col: 0,
            page: 0,
            powered: false,
            version: 0,
            expecting_control: true,
            continuation: false,
            data_mode: false,
            cmd_buf: Vec::new(),
            bytes_received: 0,
        }
    }

    /// Power loss clears the controller (RAM content is undefined; we blank it).
    pub fn set_powered(&mut self, on: bool) {
        if on == self.powered {
            return;
        }
        let address = self.address;
        let height = self.height;
        let version = self.version;
        *self = Self::new(address, height);
        self.powered = on;
        self.version = version + 1;
    }

    /// True when the panel actually emits light.
    pub fn is_lit(&self) -> bool {
        self.powered && self.display_on && self.charge_pump
    }

    pub fn i2c_start(&mut self) {
        self.expecting_control = true;
        self.continuation = false;
    }

    pub fn i2c_stop(&mut self) {
        self.expecting_control = true;
    }

    pub fn i2c_write(&mut self, byte: u8) -> bool {
        if !self.powered {
            return false;
        }
        self.bytes_received += 1;
        if self.expecting_control {
            self.continuation = byte & 0x80 != 0;
            self.data_mode = byte & 0x40 != 0;
            self.expecting_control = false;
            return true;
        }
        if self.data_mode {
            self.write_data(byte);
        } else {
            self.cmd_buf.push(byte);
            self.try_execute_command();
        }
        if self.continuation {
            self.expecting_control = true;
        }
        true
    }

    fn write_data(&mut self, byte: u8) {
        let (p, c) = (self.page as usize & 7, self.col as usize & 127);
        if self.gddram[p][c] != byte {
            self.gddram[p][c] = byte;
            self.version += 1;
        }
        match self.addressing_mode {
            0 => {
                if self.col >= self.col_end {
                    self.col = self.col_start;
                    self.page = if self.page >= self.page_end { self.page_start } else { self.page + 1 };
                } else {
                    self.col += 1;
                }
            }
            1 => {
                if self.page >= self.page_end {
                    self.page = self.page_start;
                    self.col = if self.col >= self.col_end { self.col_start } else { self.col + 1 };
                } else {
                    self.page += 1;
                }
            }
            _ => {
                if self.col < 127 {
                    self.col += 1;
                }
            }
        }
    }

    fn args_needed(cmd: u8) -> usize {
        match cmd {
            0x81 | 0x20 | 0xA8 | 0xD3 | 0xDA | 0xD5 | 0xD9 | 0xDB | 0x8D => 1,
            0x21 | 0x22 | 0xA3 => 2,
            0x26 | 0x27 => 6,
            0x29 | 0x2A => 5,
            _ => 0,
        }
    }

    fn try_execute_command(&mut self) {
        let cmd = self.cmd_buf[0];
        if self.cmd_buf.len() < 1 + Self::args_needed(cmd) {
            return;
        }
        let args: Vec<u8> = self.cmd_buf.drain(..).skip(1).collect();
        let before = (self.display_on, self.charge_pump, self.inverted, self.contrast, self.segment_remap, self.com_reverse, self.start_line, self.entire_on);
        match cmd {
            0x81 => self.contrast = args[0],
            0xA4 => self.entire_on = false,
            0xA5 => self.entire_on = true,
            0xA6 => self.inverted = false,
            0xA7 => self.inverted = true,
            0xAE => self.display_on = false,
            0xAF => self.display_on = true,
            0x20 => self.addressing_mode = args[0] & 3,
            0x21 => {
                self.col_start = args[0] & 127;
                self.col_end = args[1] & 127;
                self.col = self.col_start;
            }
            0x22 => {
                self.page_start = args[0] & 7;
                self.page_end = args[1] & 7;
                self.page = self.page_start;
            }
            0xB0..=0xB7 => self.page = cmd & 7,
            0x00..=0x0F => self.col = (self.col & 0xF0) | (cmd & 0x0F),
            0x10..=0x1F => self.col = ((cmd & 0x07) << 4) | (self.col & 0x0F),
            0x40..=0x7F => self.start_line = cmd & 0x3F,
            0xA0 => self.segment_remap = false,
            0xA1 => self.segment_remap = true,
            0xA8 => self.multiplex = args[0] & 0x3F,
            0xC0 => self.com_reverse = false,
            0xC8 => self.com_reverse = true,
            0xD3 => self.offset = args[0] & 0x3F,
            0x8D => self.charge_pump = args[0] & 0x04 != 0,
            _ => {}
        }
        let after = (self.display_on, self.charge_pump, self.inverted, self.contrast, self.segment_remap, self.com_reverse, self.start_line, self.entire_on);
        if before != after {
            self.version += 1;
        }
    }

    /// Visible pixel at panel coordinate (x, y), applying remap, scan direction,
    /// start line, offset, inversion and power state.
    pub fn pixel(&self, x: usize, y: usize) -> bool {
        if !self.is_lit() || x >= self.width || y >= self.height {
            return false;
        }
        if self.entire_on {
            return true;
        }
        let rows = (self.multiplex as usize + 1).min(64);
        if y >= rows {
            return false;
        }
        let com = if self.com_reverse { rows - 1 - y } else { y };
        let line = (com + self.start_line as usize + self.offset as usize) % 64;
        let seg = if self.segment_remap { 127 - x } else { x };
        let on = (self.gddram[line / 8][seg] >> (line % 8)) & 1 != 0;
        on != self.inverted
    }

    /// Render to an RGBA buffer (`width × height × 4`) with the given lit colour.
    pub fn render_rgba(&self, lit: [u8; 3], out: &mut Vec<u8>) {
        out.clear();
        out.reserve(self.width * self.height * 4);
        let k = 0.35 + 0.65 * f32::from(self.contrast) / 255.0;
        let on = [(f32::from(lit[0]) * k) as u8, (f32::from(lit[1]) * k) as u8, (f32::from(lit[2]) * k) as u8];
        for y in 0..self.height {
            for x in 0..self.width {
                if self.pixel(x, y) {
                    out.extend_from_slice(&[on[0], on[1], on[2], 255]);
                } else {
                    out.extend_from_slice(&[6, 8, 10, 255]);
                }
            }
        }
    }

    /// Number of lit pixels (the panel's current draw is proportional to it).
    pub fn lit_pixel_count(&self) -> usize {
        if !self.is_lit() {
            return 0;
        }
        let mut n = 0;
        for y in 0..self.height {
            for x in 0..self.width {
                n += usize::from(self.pixel(x, y));
            }
        }
        n
    }
}
