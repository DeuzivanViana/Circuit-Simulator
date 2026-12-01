//! On-chip peripherals. Each struct holds the peripheral's internal state; register
//! address decoding lives in `mcu.rs`.

use std::collections::VecDeque;

// ---------------------------------------------------------------------------------------
// Timers
// ---------------------------------------------------------------------------------------

/// Canonical flag bits (match ATmega328P TIFRn layout).
pub const TOV: u8 = 1 << 0;
pub const OCFA: u8 = 1 << 1;
pub const OCFB: u8 = 1 << 2;
pub const ICF: u8 = 1 << 5;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TimerKind {
    Normal,
    Ctc,
    Fast,
    PhaseCorrect,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TopSource {
    Fixed(u16),
    OcrA,
    Icr,
}

/// Which timer hardware this is (selects WGM decoding and prescaler table).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TimerVariant {
    /// 8-bit timer with the standard prescaler (Timer0).
    Eight,
    /// 8-bit timer with the asynchronous timer prescaler (Timer2).
    EightAsync,
    /// 16-bit Timer1 of the ATmega.
    Sixteen,
}

/// Generic AVR timer/counter with two output compare channels.
#[derive(Debug, Clone)]
pub struct Timer {
    pub variant: TimerVariant,
    pub tccra: u8,
    pub tccrb: u8,
    pub tcnt: u16,
    pub ocr: [u16; 2],
    ocr_buf: [u16; 2],
    pub icr: u16,
    pub flags: u8,
    pub mask: u8,
    down: bool,
    prescale_count: u32,
    /// Output compare pin levels.
    pub oc_out: [bool; 2],
    /// 16-bit register access temporary.
    pub temp: u8,
}

impl Timer {
    pub fn new(variant: TimerVariant) -> Self {
        Self { variant, tccra: 0, tccrb: 0, tcnt: 0, ocr: [0; 2], ocr_buf: [0; 2], icr: 0, flags: 0, mask: 0, down: false, prescale_count: 0, oc_out: [false; 2], temp: 0 }
    }

    pub fn prescaler(&self) -> u32 {
        let cs = self.tccrb & 7;
        match self.variant {
            TimerVariant::EightAsync => [0, 1, 8, 32, 64, 128, 256, 1024][cs as usize],
            _ => [0, 1, 8, 64, 256, 1024, 0, 0][cs as usize],
        }
    }

    pub fn mode(&self) -> (TimerKind, TopSource) {
        match self.variant {
            TimerVariant::Eight | TimerVariant::EightAsync => {
                let wgm = (self.tccra & 3) | ((self.tccrb >> 1) & 4);
                match wgm {
                    0 => (TimerKind::Normal, TopSource::Fixed(0xFF)),
                    1 => (TimerKind::PhaseCorrect, TopSource::Fixed(0xFF)),
                    2 => (TimerKind::Ctc, TopSource::OcrA),
                    3 => (TimerKind::Fast, TopSource::Fixed(0xFF)),
                    5 => (TimerKind::PhaseCorrect, TopSource::OcrA),
                    7 => (TimerKind::Fast, TopSource::OcrA),
                    _ => (TimerKind::Normal, TopSource::Fixed(0xFF)),
                }
            }
            TimerVariant::Sixteen => {
                let wgm = (self.tccra & 3) | ((self.tccrb >> 1) & 0x0C);
                match wgm {
                    0 => (TimerKind::Normal, TopSource::Fixed(0xFFFF)),
                    1 => (TimerKind::PhaseCorrect, TopSource::Fixed(0xFF)),
                    2 => (TimerKind::PhaseCorrect, TopSource::Fixed(0x1FF)),
                    3 => (TimerKind::PhaseCorrect, TopSource::Fixed(0x3FF)),
                    4 => (TimerKind::Ctc, TopSource::OcrA),
                    5 => (TimerKind::Fast, TopSource::Fixed(0xFF)),
                    6 => (TimerKind::Fast, TopSource::Fixed(0x1FF)),
                    7 => (TimerKind::Fast, TopSource::Fixed(0x3FF)),
                    8 | 10 => (TimerKind::PhaseCorrect, TopSource::Icr),
                    9 | 11 => (TimerKind::PhaseCorrect, TopSource::OcrA),
                    12 => (TimerKind::Ctc, TopSource::Icr),
                    14 => (TimerKind::Fast, TopSource::Icr),
                    15 => (TimerKind::Fast, TopSource::OcrA),
                    _ => (TimerKind::Normal, TopSource::Fixed(0xFFFF)),
                }
            }
        }
    }

    fn max(&self) -> u16 {
        if self.variant == TimerVariant::Sixteen {
            0xFFFF
        } else {
            0xFF
        }
    }

    /// Compare output mode of channel `ch` (0 = A, 1 = B).
    pub fn com(&self, ch: usize) -> u8 {
        (self.tccra >> (6 - 2 * ch)) & 3
    }

    /// True when the channel's pin is driven by the timer instead of PORTx.
    pub fn oc_connected(&self, ch: usize) -> bool {
        let com = self.com(ch);
        if com == 0 {
            return false;
        }
        if com == 1 {
            let (kind, top) = self.mode();
            return match kind {
                TimerKind::Normal | TimerKind::Ctc => true,
                // Toggle mode in PWM only on channel A when TOP = OCRA (or ICR for timer1).
                _ => ch == 0 && top != TopSource::Fixed(self.max()) && top != TopSource::Fixed(0xFF) && matches!(top, TopSource::OcrA),
            };
        }
        true
    }

    /// Write an OCR register (buffered in PWM modes).
    pub fn write_ocr(&mut self, ch: usize, v: u16) {
        let (kind, _) = self.mode();
        match kind {
            TimerKind::Normal | TimerKind::Ctc => {
                self.ocr[ch] = v;
                self.ocr_buf[ch] = v;
            }
            _ => self.ocr_buf[ch] = v,
        }
    }

    pub fn ocr_value(&self, ch: usize) -> u16 {
        let (kind, _) = self.mode();
        match kind {
            TimerKind::Normal | TimerKind::Ctc => self.ocr[ch],
            _ => self.ocr_buf[ch],
        }
    }

    fn top(&self, src: TopSource) -> u16 {
        match src {
            TopSource::Fixed(v) => v,
            TopSource::OcrA => self.ocr[0],
            TopSource::Icr => self.icr,
        }
    }

    /// Advance by CPU cycles. Returns true if an OC output level changed.
    pub fn tick(&mut self, cycles: u32) -> bool {
        let div = self.prescaler();
        if div == 0 {
            return false;
        }
        self.prescale_count += cycles;
        if self.prescale_count < div {
            return false;
        }
        let mut changed = false;
        while self.prescale_count >= div {
            self.prescale_count -= div;
            changed |= self.count();
        }
        changed
    }

    /// Number of CPU cycles until the next timer clock edge (for fast-forwarding sleep).
    pub fn cycles_to_next_tick(&self) -> Option<u32> {
        let div = self.prescaler();
        (div != 0).then(|| div - self.prescale_count)
    }

    fn compare_action(&mut self, ch: usize, kind: TimerKind, counting_up: bool) -> bool {
        let com = self.com(ch);
        if com == 0 {
            return false;
        }
        let before = self.oc_out[ch];
        match kind {
            TimerKind::Normal | TimerKind::Ctc => match com {
                1 => self.oc_out[ch] = !self.oc_out[ch],
                2 => self.oc_out[ch] = false,
                _ => self.oc_out[ch] = true,
            },
            TimerKind::Fast => match com {
                1 => {
                    if ch == 0 {
                        self.oc_out[ch] = !self.oc_out[ch];
                    }
                }
                2 => self.oc_out[ch] = false,
                _ => self.oc_out[ch] = true,
            },
            TimerKind::PhaseCorrect => match com {
                1 => {
                    if ch == 0 {
                        self.oc_out[ch] = !self.oc_out[ch];
                    }
                }
                2 => self.oc_out[ch] = !counting_up,
                _ => self.oc_out[ch] = counting_up,
            },
        }
        before != self.oc_out[ch]
    }

    fn count(&mut self) -> bool {
        let (kind, top_src) = self.mode();
        let top = self.top(top_src);
        let mut changed = false;
        match kind {
            TimerKind::Normal => {
                if self.tcnt >= self.max() {
                    self.tcnt = 0;
                    self.flags |= TOV;
                } else {
                    self.tcnt += 1;
                }
                for ch in 0..2 {
                    if self.tcnt == self.ocr[ch] {
                        self.flags |= if ch == 0 { OCFA } else { OCFB };
                        changed |= self.compare_action(ch, kind, true);
                    }
                }
            }
            TimerKind::Ctc => {
                if self.tcnt == top {
                    self.tcnt = 0;
                    if top_src == TopSource::Icr {
                        self.flags |= ICF;
                    }
                } else if self.tcnt >= self.max() {
                    self.tcnt = 0;
                    self.flags |= TOV;
                } else {
                    self.tcnt += 1;
                }
                for ch in 0..2 {
                    if self.tcnt == self.ocr[ch] {
                        self.flags |= if ch == 0 { OCFA } else { OCFB };
                        changed |= self.compare_action(ch, kind, true);
                    }
                }
            }
            TimerKind::Fast => {
                if self.tcnt >= top {
                    self.tcnt = 0;
                    self.flags |= TOV;
                    if top_src == TopSource::Icr {
                        self.flags |= ICF;
                    }
                    self.ocr = self.ocr_buf;
                    for ch in 0..2 {
                        let com = self.com(ch);
                        let before = self.oc_out[ch];
                        if com == 2 {
                            self.oc_out[ch] = true;
                        } else if com == 3 {
                            self.oc_out[ch] = false;
                        }
                        changed |= before != self.oc_out[ch];
                    }
                } else {
                    self.tcnt += 1;
                }
                let top_now = self.top(top_src);
                for ch in 0..2 {
                    if self.tcnt == self.ocr[ch] {
                        self.flags |= if ch == 0 { OCFA } else { OCFB };
                        // Compare match at TOP is ignored so OCR = TOP gives a steady level.
                        if self.ocr[ch] != top_now {
                            changed |= self.compare_action(ch, kind, true);
                        }
                    }
                }
            }
            TimerKind::PhaseCorrect => {
                if !self.down {
                    if self.tcnt >= top {
                        self.down = true;
                        self.ocr = self.ocr_buf;
                        if top_src == TopSource::Icr {
                            self.flags |= ICF;
                        }
                        self.tcnt = self.tcnt.saturating_sub(1);
                    } else {
                        self.tcnt += 1;
                    }
                } else if self.tcnt == 0 {
                    self.down = false;
                    self.flags |= TOV;
                    self.tcnt = 1.min(top);
                } else {
                    self.tcnt -= 1;
                }
                for ch in 0..2 {
                    if self.tcnt == self.ocr[ch] {
                        self.flags |= if ch == 0 { OCFA } else { OCFB };
                        changed |= self.compare_action(ch, kind, !self.down);
                    }
                }
            }
        }
        changed
    }
}

/// ATtiny85 Timer/Counter1 (8-bit with OCR1C top and 1..16384 prescaler).
#[derive(Debug, Clone, Default)]
pub struct TinyTimer1 {
    pub tccr1: u8,
    pub gtccr: u8,
    pub tcnt: u8,
    pub ocr1a: u8,
    pub ocr1b: u8,
    pub ocr1c: u8,
    /// Flags in canonical layout (TOV, OCFA, OCFB).
    pub flags: u8,
    pub oc_out: [bool; 2],
    prescale_count: u32,
}

impl TinyTimer1 {
    pub fn prescaler(&self) -> u32 {
        let cs = self.tccr1 & 0x0F;
        if cs == 0 {
            0
        } else {
            1 << (cs - 1)
        }
    }
    fn pwm(&self, ch: usize) -> bool {
        if ch == 0 {
            self.tccr1 & 0x40 != 0
        } else {
            self.gtccr & 0x40 != 0
        }
    }
    pub fn com(&self, ch: usize) -> u8 {
        if ch == 0 {
            (self.tccr1 >> 4) & 3
        } else {
            (self.gtccr >> 4) & 3
        }
    }
    pub fn tick(&mut self, cycles: u32) -> bool {
        let div = self.prescaler();
        if div == 0 {
            return false;
        }
        self.prescale_count += cycles;
        let mut changed = false;
        while self.prescale_count >= div {
            self.prescale_count -= div;
            let ctc = self.tccr1 & 0x80 != 0;
            let top = if ctc || self.pwm(0) || self.pwm(1) { self.ocr1c } else { 0xFF };
            if self.tcnt >= top {
                self.tcnt = 0;
                self.flags |= TOV;
                for ch in 0..2 {
                    if self.pwm(ch) && self.com(ch) >= 1 {
                        let before = self.oc_out[ch];
                        self.oc_out[ch] = self.com(ch) != 3;
                        changed |= before != self.oc_out[ch];
                    }
                }
            } else {
                self.tcnt += 1;
            }
            for ch in 0..2 {
                let ocr = if ch == 0 { self.ocr1a } else { self.ocr1b };
                if self.tcnt == ocr {
                    self.flags |= if ch == 0 { OCFA } else { OCFB };
                    let before = self.oc_out[ch];
                    match (self.pwm(ch), self.com(ch)) {
                        (_, 0) => {}
                        (false, 1) => self.oc_out[ch] = !self.oc_out[ch],
                        (false, 2) | (true, 1) | (true, 2) => self.oc_out[ch] = false,
                        (false, _) => self.oc_out[ch] = true,
                        (true, _) => self.oc_out[ch] = true,
                    }
                    changed |= before != self.oc_out[ch];
                }
            }
        }
        changed
    }
}

// ---------------------------------------------------------------------------------------
// USART
// ---------------------------------------------------------------------------------------

#[derive(Debug, Clone, Default)]
pub struct Usart {
    pub ucsra: u8,
    pub ucsrb: u8,
    pub ucsrc: u8,
    pub ubrr: u16,
    tx_shift_busy: bool,
    tx_buffer: Option<u8>,
    tx_countdown: u32,
    tx_current: u8,
    rx_countdown: u32,
    pub rx_queue: VecDeque<u8>,
    rx_data: u8,
    /// Bytes transmitted by the firmware (drained by the host).
    pub tx_log: Vec<u8>,
    /// Receive from the RXD pin level (something electrical drives it) instead of the
    /// host queue (serial monitor).
    pub rx_electrical: bool,
    /// Receiver shift state: (next bit index 0..=8, cycles to its sampling point, data).
    rx_shift: Option<(u8, u32, u8)>,
    last_rx_level: bool,
    /// Current TXD level (start bit, data LSB first, stop bit).
    pub tx_level: bool,
}

pub const RXC: u8 = 1 << 7;
pub const TXC: u8 = 1 << 6;
pub const UDRE: u8 = 1 << 5;

impl Usart {
    pub fn new() -> Self {
        Self { ucsra: UDRE, ucsrc: 0x06, last_rx_level: true, tx_level: true, ..Default::default() }
    }
    pub fn bit_cycles(&self) -> u32 {
        let div = if self.ucsra & 0x02 != 0 { 8 } else { 16 };
        div * (u32::from(self.ubrr) + 1)
    }
    fn compute_tx_level(&self) -> bool {
        if !self.tx_shift_busy {
            return true;
        }
        let elapsed = self.frame_cycles().saturating_sub(self.tx_countdown);
        match elapsed / self.bit_cycles().max(1) {
            0 => false,
            b @ 1..=8 => (self.tx_current >> (b - 1)) & 1 != 0,
            _ => true,
        }
    }
    pub fn frame_cycles(&self) -> u32 {
        let div = if self.ucsra & 0x02 != 0 { 8 } else { 16 };
        10 * div * (u32::from(self.ubrr) + 1)
    }
    pub fn baud(&self, f_cpu: u32) -> f64 {
        let div = if self.ucsra & 0x02 != 0 { 8.0 } else { 16.0 };
        f64::from(f_cpu) / (div * (f64::from(self.ubrr) + 1.0))
    }
    pub fn tx_enabled(&self) -> bool {
        self.ucsrb & 0x08 != 0
    }
    pub fn rx_enabled(&self) -> bool {
        self.ucsrb & 0x10 != 0
    }
    pub fn write_udr(&mut self, v: u8) {
        if !self.tx_enabled() {
            return;
        }
        if !self.tx_shift_busy {
            self.tx_shift_busy = true;
            self.tx_current = v;
            self.tx_countdown = self.frame_cycles();
            self.ucsra |= UDRE;
        } else {
            self.tx_buffer = Some(v);
            self.ucsra &= !UDRE;
        }
        self.ucsra &= !TXC;
    }
    pub fn read_udr(&mut self) -> u8 {
        self.ucsra &= !RXC;
        self.rx_data
    }
    /// Advance by `cycles`. `rx_level` is the logic level on RXD. Returns true when the
    /// TXD level changed.
    pub fn tick(&mut self, cycles: u32, rx_level: bool) -> bool {
        if self.rx_electrical && self.rx_enabled() {
            let bit = self.bit_cycles();
            match self.rx_shift {
                None => {
                    if self.last_rx_level && !rx_level {
                        // Start bit: sample the data bits in the middle of each bit.
                        self.rx_shift = Some((0, bit + bit / 2, 0));
                    }
                }
                Some((n, wait, data)) => {
                    if wait > cycles {
                        self.rx_shift = Some((n, wait - cycles, data));
                    } else if n < 8 {
                        let d = data | (u8::from(rx_level) << n);
                        self.rx_shift = Some((n + 1, wait + bit - cycles, d));
                    } else {
                        // Stop bit.
                        if self.ucsra & RXC != 0 {
                            self.ucsra |= 0x08; // DOR
                        }
                        if rx_level {
                            self.ucsra &= !0x10;
                        } else {
                            self.ucsra |= 0x10; // FE
                        }
                        self.rx_data = data;
                        self.ucsra |= RXC;
                        self.rx_shift = None;
                    }
                }
            }
            self.last_rx_level = rx_level;
        }
        let before = self.tx_level;
        if self.tx_shift_busy {
            if self.tx_countdown > cycles {
                self.tx_countdown -= cycles;
            } else {
                self.tx_log.push(self.tx_current);
                if let Some(next) = self.tx_buffer.take() {
                    self.tx_current = next;
                    self.tx_countdown = self.frame_cycles();
                    self.ucsra |= UDRE;
                } else {
                    self.tx_shift_busy = false;
                    self.ucsra |= TXC;
                }
            }
        }
        self.tx_level = self.compute_tx_level();
        if !self.rx_electrical && self.rx_enabled() && !self.rx_queue.is_empty() {
            if self.rx_countdown == 0 {
                self.rx_countdown = self.frame_cycles();
            }
            if self.rx_countdown > cycles {
                self.rx_countdown -= cycles;
            } else {
                self.rx_countdown = 0;
                if let Some(b) = self.rx_queue.pop_front() {
                    if self.ucsra & RXC != 0 {
                        self.ucsra |= 0x08; // DOR
                    }
                    self.rx_data = b;
                    self.ucsra |= RXC;
                }
            }
        }
        before != self.tx_level
    }
}

// ---------------------------------------------------------------------------------------
// ADC
// ---------------------------------------------------------------------------------------

#[derive(Debug, Clone, Default)]
pub struct Adc {
    pub admux: u8,
    pub adcsra: u8,
    pub adcsrb: u8,
    pub result: u16,
    countdown: u32,
    pub first_conversion: bool,
    /// Latched high byte after reading ADCL.
    pub latched_high: Option<u8>,
}

pub const ADEN: u8 = 1 << 7;
pub const ADSC: u8 = 1 << 6;
pub const ADATE: u8 = 1 << 5;
pub const ADIF: u8 = 1 << 4;
pub const ADIE: u8 = 1 << 3;

impl Adc {
    pub fn new() -> Self {
        Self { first_conversion: true, ..Default::default() }
    }
    fn prescaler(&self) -> u32 {
        [2, 2, 4, 8, 16, 32, 64, 128][(self.adcsra & 7) as usize]
    }
    pub fn start(&mut self) {
        let clocks = if self.first_conversion { 25 } else { 13 };
        self.countdown = clocks * self.prescaler();
        self.first_conversion = false;
    }
    /// Returns true when a conversion completes during these cycles.
    pub fn tick(&mut self, cycles: u32) -> bool {
        if self.adcsra & ADEN == 0 || self.adcsra & ADSC == 0 {
            return false;
        }
        if self.countdown > cycles {
            self.countdown -= cycles;
            false
        } else {
            self.countdown = 0;
            true
        }
    }
    pub fn finish(&mut self, value: u16) {
        self.result = value.min(1023);
        self.adcsra |= ADIF;
        if self.adcsra & ADATE != 0 {
            self.start();
        } else {
            self.adcsra &= !ADSC;
        }
    }
    pub fn adch_adcl(&self) -> (u8, u8) {
        if self.admux & 0x20 != 0 {
            ((self.result >> 2) as u8, ((self.result & 3) << 6) as u8)
        } else {
            ((self.result >> 8) as u8, self.result as u8)
        }
    }
}

// ---------------------------------------------------------------------------------------
// TWI (I²C master)
// ---------------------------------------------------------------------------------------

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TwiPending {
    None,
    Start,
    Stop,
    Byte,
}

#[derive(Debug, Clone)]
pub struct Twi {
    pub twbr: u8,
    pub twsr: u8,
    pub twar: u8,
    pub twdr: u8,
    pub twcr: u8,
    pub pending: TwiPending,
    pub countdown: u32,
    /// Bus phase: None = idle, Some(true) = master transmit, Some(false) = master receive.
    pub address_phase: bool,
    pub active_slave: Option<usize>,
    pub reading: bool,
    pub bus_owned: bool,
}

pub const TWINT: u8 = 1 << 7;
pub const TWEA: u8 = 1 << 6;
pub const TWSTA: u8 = 1 << 5;
pub const TWSTO: u8 = 1 << 4;
pub const TWEN: u8 = 1 << 2;
pub const TWIE: u8 = 1 << 0;

impl Default for Twi {
    fn default() -> Self {
        Self { twbr: 0, twsr: 0xF8, twar: 0xFE, twdr: 0xFF, twcr: 0, pending: TwiPending::None, countdown: 0, address_phase: false, active_slave: None, reading: false, bus_owned: false }
    }
}

impl Twi {
    /// CPU cycles per SCL period.
    pub fn scl_cycles(&self) -> u32 {
        let prescale = [1u32, 4, 16, 64][(self.twsr & 3) as usize];
        16 + 2 * u32::from(self.twbr) * prescale
    }
    pub fn status(&self) -> u8 {
        self.twsr & 0xF8
    }
    pub fn set_status(&mut self, s: u8) {
        self.twsr = (self.twsr & 3) | s;
    }
}

// ---------------------------------------------------------------------------------------
// EEPROM and watchdog
// ---------------------------------------------------------------------------------------

#[derive(Debug, Clone, Default)]
pub struct EepromCtl {
    pub eecr: u8,
    pub eedr: u8,
    pub eear: u16,
    pub master_write_window: u32,
    pub write_busy: u32,
}

#[derive(Debug, Clone, Default)]
pub struct Watchdog {
    pub wdtcsr: u8,
    pub counter: u64,
    pub change_window: u32,
}

impl Watchdog {
    pub fn timeout_cycles(&self, f_cpu: u32) -> u64 {
        let wdp = (self.wdtcsr & 7) | ((self.wdtcsr >> 2) & 8);
        // 128 kHz oscillator: 2K cycles (16 ms) << wdp
        let ms = 16u64 << wdp.min(9);
        u64::from(f_cpu) * ms / 1000
    }
}
