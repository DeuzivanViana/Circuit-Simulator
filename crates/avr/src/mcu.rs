//! Microcontroller: memory map, register decoding, interrupts, pins and the run loop.

use crate::decode::{decode, Op};
use crate::hex::{parse_hex, HexError};
use crate::i2c::{BitBangDecoder, I2cSlave};
use crate::peripherals::*;

/// Supported chips.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, serde::Serialize, serde::Deserialize)]
pub enum McuKind {
    Atmega328p,
    Attiny85,
}

/// Pin index: `port * 8 + bit` (port B = 0, C = 1, D = 2). ATmega328P analog-only
/// inputs ADC6/ADC7 are 24/25.
pub type PinId = u8;

/// Electrical state of a pin as configured by firmware.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum PinDrive {
    #[default]
    Input,
    InputPullUp,
    OutputHigh,
    OutputLow,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StopReason {
    /// Requested number of cycles executed.
    CyclesDone,
    /// A pin's electrical configuration changed; the analog solver should run.
    PinsChanged,
}

#[derive(Debug, Clone)]
pub(crate) struct Spec {
    pub flash_words: usize,
    pub data_size: usize,
    /// First address after the I/O space.
    pub io_end: u16,
    pub ramend: u16,
    pub eeprom_size: usize,
    pub pc_bytes: u8,
    pub vector_words: u32,
    pub bod_level: f64,
}

#[derive(Debug, Clone, Copy, Default)]
struct PortRegs {
    ddr: u8,
    port: u8,
}

/// An emulated AVR microcontroller.
pub struct Mcu {
    pub kind: McuKind,
    pub(crate) spec: Spec,
    pub f_cpu: u32,
    pub(crate) pc: u32,
    pub(crate) pc_mask: u32,
    pub(crate) flash: Vec<u16>,
    pub(crate) ops: Vec<Op>,
    pub(crate) data: Vec<u8>,
    pub(crate) sreg: u8,
    pub(crate) sp: u16,
    pub cycles: u64,
    pub(crate) eeprom: Vec<u8>,
    pub(crate) sleeping: bool,
    pub(crate) irq_delay: bool,
    ports: [PortRegs; 3],
    input_level: [u8; 4],
    ext_pull_low: [u8; 4],
    last_level: [u8; 4],
    analog_v: [f64; 32],
    vcc: f64,
    t0: Timer,
    t1: Timer,
    t2: Timer,
    tiny_t1: TinyTimer1,
    usart: Usart,
    adc: Adc,
    twi: Twi,
    ee: EepromCtl,
    wdt: Watchdog,
    eicra: u8,
    eimsk: u8,
    eifr: u8,
    pcicr: u8,
    pcifr: u8,
    pcmsk: [u8; 3],
    mcucr: u8,
    smcr: u8,
    mcusr: u8,
    spsr: u8,
    io_shadow: Vec<u8>,
    pending: u32,
    irq_dirty: bool,
    drives: Vec<PinDrive>,
    pins_changed: bool,
    slaves: Vec<Box<dyn I2cSlave>>,
    bitbang: Vec<BitBangDecoder>,
    in_reset: bool,
    reset_pin_driven: bool,
    firmware_loaded: bool,
    noise_state: u32,
    /// Standard deviation of the ADC noise in LSB.
    pub adc_noise_lsb: f64,
    /// Instructions executed since power-on (statistics).
    pub instructions: u64,
}

impl Mcu {
    pub fn new(kind: McuKind) -> Self {
        let spec = match kind {
            McuKind::Atmega328p => Spec { flash_words: 16384, data_size: 0x900, io_end: 0x100, ramend: 0x8FF, eeprom_size: 1024, pc_bytes: 2, vector_words: 2, bod_level: 2.7 },
            McuKind::Attiny85 => Spec { flash_words: 4096, data_size: 0x260, io_end: 0x60, ramend: 0x25F, eeprom_size: 512, pc_bytes: 2, vector_words: 1, bod_level: 2.7 },
        };
        let pin_count = match kind {
            McuKind::Atmega328p => 26,
            McuKind::Attiny85 => 6,
        };
        let f_cpu = match kind {
            McuKind::Atmega328p => 16_000_000,
            McuKind::Attiny85 => 16_500_000,
        };
        let mut m = Self {
            kind,
            pc_mask: (spec.flash_words as u32).next_power_of_two() - 1,
            flash: vec![0xFFFF; spec.flash_words],
            ops: Vec::new(),
            data: vec![0; spec.data_size],
            eeprom: vec![0xFF; spec.eeprom_size],
            spec,
            f_cpu,
            pc: 0,
            sreg: 0,
            sp: 0,
            cycles: 0,
            sleeping: false,
            irq_delay: false,
            ports: [PortRegs::default(); 3],
            input_level: [0; 4],
            ext_pull_low: [0; 4],
            last_level: [0; 4],
            analog_v: [0.0; 32],
            vcc: 0.0,
            t0: Timer::new(TimerVariant::Eight),
            t1: Timer::new(TimerVariant::Sixteen),
            t2: Timer::new(TimerVariant::EightAsync),
            tiny_t1: TinyTimer1::default(),
            usart: Usart::new(),
            adc: Adc::new(),
            twi: Twi::default(),
            ee: EepromCtl::default(),
            wdt: Watchdog::default(),
            eicra: 0,
            eimsk: 0,
            eifr: 0,
            pcicr: 0,
            pcifr: 0,
            pcmsk: [0; 3],
            mcucr: 0,
            smcr: 0,
            mcusr: 1,
            spsr: 0,
            io_shadow: vec![0; 0x100],
            pending: 0,
            irq_dirty: true,
            drives: vec![PinDrive::Input; pin_count],
            pins_changed: false,
            slaves: Vec::new(),
            bitbang: Vec::new(),
            in_reset: true,
            reset_pin_driven: false,
            firmware_loaded: false,
            noise_state: 0x1234_5678,
            adc_noise_lsb: 0.4,
            instructions: 0,
        };
        m.decode_flash();
        m.reset();
        m
    }

    // ---------------------------------------------------------------------------------
    // Firmware, reset and power
    // ---------------------------------------------------------------------------------

    /// Load an Intel HEX image into flash and reset.
    pub fn load_hex(&mut self, text: &str) -> Result<usize, HexError> {
        let image = parse_hex(text)?;
        self.load_binary(&image);
        Ok(image.len())
    }

    pub fn load_binary(&mut self, image: &[u8]) {
        self.flash.iter_mut().for_each(|w| *w = 0xFFFF);
        for (i, chunk) in image.chunks(2).enumerate() {
            if i >= self.flash.len() {
                break;
            }
            let lo = chunk[0];
            let hi = chunk.get(1).copied().unwrap_or(0xFF);
            self.flash[i] = u16::from_le_bytes([lo, hi]);
        }
        self.firmware_loaded = true;
        self.decode_flash();
        self.reset();
    }

    pub fn has_firmware(&self) -> bool {
        self.firmware_loaded
    }

    fn decode_flash(&mut self) {
        let n = self.flash.len();
        self.ops = (0..n).map(|i| decode(self.flash[i], self.flash.get(i + 1).copied().unwrap_or(0xFFFF))).collect();
    }

    /// Hardware reset (registers and peripherals to their defaults, EEPROM kept).
    pub fn reset(&mut self) {
        self.pc = 0;
        self.sreg = 0;
        self.sp = self.spec.ramend;
        self.data.iter_mut().for_each(|b| *b = 0);
        self.ports = [PortRegs::default(); 3];
        self.t0 = Timer::new(TimerVariant::Eight);
        self.t1 = Timer::new(TimerVariant::Sixteen);
        self.t2 = Timer::new(TimerVariant::EightAsync);
        self.tiny_t1 = TinyTimer1::default();
        let log = std::mem::take(&mut self.usart.tx_log);
        let electrical = self.usart.rx_electrical;
        self.usart = Usart::new();
        self.usart.tx_log = log;
        self.usart.rx_electrical = electrical;
        self.adc = Adc::new();
        self.twi = Twi::default();
        self.ee = EepromCtl::default();
        self.wdt = Watchdog::default();
        self.eicra = 0;
        self.eimsk = 0;
        self.eifr = 0;
        self.pcicr = 0;
        self.pcifr = 0;
        self.pcmsk = [0; 3];
        self.mcucr = 0;
        self.smcr = 0;
        self.spsr = 0;
        self.io_shadow.iter_mut().for_each(|b| *b = 0);
        self.sleeping = false;
        self.irq_delay = false;
        self.irq_dirty = true;
        self.ext_pull_low = [0; 4];
        self.update_pins();
    }

    /// Supply voltage between VCC and GND. Below the brown-out level the chip is held in
    /// reset with all pins high-impedance; rising above it performs a power-on reset.
    pub fn set_supply_voltage(&mut self, vcc: f64) {
        self.vcc = vcc;
        let ok = vcc >= self.spec.bod_level;
        if ok && self.in_reset && !self.reset_pin_low() {
            self.in_reset = false;
            self.mcusr |= 0x05;
            self.reset();
        } else if !ok && !self.in_reset {
            self.in_reset = true;
        }
        // The RESET pull-up follows VCC even while the chip is held in reset.
        self.update_pins();
    }

    pub fn supply_voltage(&self) -> f64 {
        self.vcc
    }

    /// True while running firmware (powered, not in reset).
    pub fn is_running(&self) -> bool {
        !self.in_reset && self.firmware_loaded
    }

    pub fn is_sleeping(&self) -> bool {
        self.sleeping
    }

    fn reset_pin(&self) -> Option<PinId> {
        match self.kind {
            McuKind::Atmega328p => Some(14),
            McuKind::Attiny85 => Some(5),
        }
    }

    fn reset_pin_low(&self) -> bool {
        self.reset_pin_driven && self.reset_pin().is_some_and(|p| self.vcc > 1.0 && self.analog_v[p as usize] < 0.2 * self.vcc)
    }

    // ---------------------------------------------------------------------------------
    // Pins
    // ---------------------------------------------------------------------------------

    pub fn pin_count(&self) -> usize {
        self.drives.len()
    }

    pub fn pin_name(&self, pin: PinId) -> String {
        match (self.kind, pin) {
            (McuKind::Atmega328p, 24) => "ADC6".into(),
            (McuKind::Atmega328p, 25) => "ADC7".into(),
            _ => format!("P{}{}", ["B", "C", "D", "E"][(pin / 8) as usize], pin % 8),
        }
    }

    /// Whether this pin index exists on the chip.
    pub fn pin_exists(&self, pin: PinId) -> bool {
        match self.kind {
            McuKind::Atmega328p => matches!(pin, 0..=14 | 16..=25),
            McuKind::Attiny85 => pin < 6,
        }
    }

    pub fn drives(&self) -> &[PinDrive] {
        &self.drives
    }

    /// Feed the analog voltage present on a pin (relative to the chip's GND).
    pub fn set_pin_voltage(&mut self, pin: PinId, v: f64) {
        let p = pin as usize;
        if p >= 32 {
            return;
        }
        self.analog_v[p] = v;
        if pin >= 24 {
            return;
        }
        let (port, bit) = (p / 8, p % 8);
        let prev = (self.input_level[port] >> bit) & 1 != 0;
        let vih = 0.6 * self.vcc;
        let vil = 0.3 * self.vcc;
        let level = if v > vih { true } else if v < vil { false } else { prev };
        if level != prev {
            if level {
                self.input_level[port] |= 1 << bit;
            } else {
                self.input_level[port] &= !(1 << bit);
            }
            self.check_pin_edges();
        }
        if Some(pin) == self.reset_pin() {
            self.reset_pin_driven = true;
        }
        if Some(pin) == self.reset_pin() && self.vcc >= self.spec.bod_level {
            let low = self.reset_pin_low();
            if low && !self.in_reset {
                self.in_reset = true;
                self.mcusr |= 0x02;
                self.update_pins();
            } else if !low && self.in_reset {
                self.in_reset = false;
                self.reset();
            }
        }
    }

    fn pud(&self) -> bool {
        self.mcucr & 0x10 != 0 && self.kind == McuKind::Atmega328p || (self.kind == McuKind::Attiny85 && self.mcucr & 0x40 != 0)
    }

    /// Peripheral output overriding PORTx (timer OC pins, UART TX).
    fn peripheral_output(&self, pin: PinId) -> Option<bool> {
        match self.kind {
            McuKind::Atmega328p => match pin {
                22 if self.t0.oc_connected(0) => Some(self.t0.oc_out[0]),
                21 if self.t0.oc_connected(1) => Some(self.t0.oc_out[1]),
                1 if self.t1.oc_connected(0) => Some(self.t1.oc_out[0]),
                2 if self.t1.oc_connected(1) => Some(self.t1.oc_out[1]),
                3 if self.t2.oc_connected(0) => Some(self.t2.oc_out[0]),
                19 if self.t2.oc_connected(1) => Some(self.t2.oc_out[1]),
                17 if self.usart.tx_enabled() => Some(self.usart.tx_level),
                _ => None,
            },
            McuKind::Attiny85 => match pin {
                0 if self.t0.oc_connected(0) => Some(self.t0.oc_out[0]),
                1 if self.t0.oc_connected(1) => Some(self.t0.oc_out[1]),
                1 if self.tiny_t1.com(0) != 0 => Some(self.tiny_t1.oc_out[0]),
                4 if self.tiny_t1.com(1) != 0 => Some(self.tiny_t1.oc_out[1]),
                _ => None,
            },
        }
    }

    fn compute_drive(&self, pin: PinId) -> PinDrive {
        if Some(pin) == self.reset_pin() && self.vcc >= 1.0 {
            return PinDrive::InputPullUp;
        }
        if self.in_reset || self.vcc < 1.0 {
            return PinDrive::Input;
        }
        if pin >= 24 {
            return PinDrive::Input;
        }
        let (port, bit) = ((pin / 8) as usize, pin % 8);
        let ddr = (self.ports[port].ddr >> bit) & 1 != 0;
        let out = (self.ports[port].port >> bit) & 1 != 0;
        if ddr {
            if let Some(level) = self.peripheral_output(pin) {
                return if level { PinDrive::OutputHigh } else { PinDrive::OutputLow };
            }
        } else if self.kind == McuKind::Atmega328p && pin == 17 && self.usart.tx_enabled() {
            return if self.usart.tx_level { PinDrive::OutputHigh } else { PinDrive::OutputLow };
        }
        if ddr {
            if out {
                PinDrive::OutputHigh
            } else {
                PinDrive::OutputLow
            }
        } else if out && !self.pud() {
            PinDrive::InputPullUp
        } else {
            PinDrive::Input
        }
    }

    pub(crate) fn update_pins(&mut self) {
        let mut changed = false;
        for p in 0..self.drives.len() {
            let d = self.compute_drive(p as PinId);
            if self.drives[p] != d {
                self.drives[p] = d;
                changed = true;
            }
        }
        if changed {
            self.pins_changed = true;
            self.update_bitbang();
            self.check_pin_edges();
        }
    }

    fn line_released_high(&self, pin: u8) -> bool {
        !matches!(self.drives.get(pin as usize), Some(PinDrive::OutputLow))
    }

    fn update_bitbang(&mut self) {
        if self.bitbang.is_empty() {
            return;
        }
        let mut decoders = std::mem::take(&mut self.bitbang);
        for dec in decoders.iter_mut() {
            let sda = self.line_released_high(dec.sda_pin);
            let scl = self.line_released_high(dec.scl_pin);
            dec.update(sda, scl, &mut self.slaves);
            let (port, bit) = ((dec.sda_pin / 8) as usize, dec.sda_pin % 8);
            if dec.slave_pull_low {
                self.ext_pull_low[port] |= 1 << bit;
            } else {
                self.ext_pull_low[port] &= !(1 << bit);
            }
        }
        self.bitbang = decoders;
    }

    fn is_bitbang_pin(&self, pin: u8) -> bool {
        self.bitbang.iter().any(|d| d.sda_pin == pin || d.scl_pin == pin)
    }

    /// Logic level of a pin as seen by the PINx register.
    fn effective_level(&self, pin: PinId) -> bool {
        let (port, bit) = ((pin / 8) as usize, pin % 8);
        let pulled = (self.ext_pull_low[port] >> bit) & 1 != 0;
        match self.drives[pin as usize] {
            PinDrive::OutputHigh => !pulled,
            PinDrive::OutputLow => false,
            _ => {
                if self.is_bitbang_pin(pin) {
                    // I²C lines have pull-ups; the slave may hold SDA low.
                    !pulled
                } else {
                    (self.input_level[port] >> bit) & 1 != 0 && !pulled
                }
            }
        }
    }

    fn pin_register(&self, port: usize) -> u8 {
        let mut v = 0;
        for bit in 0..8u8 {
            let pin = (port * 8) as u8 + bit;
            if (pin as usize) < self.drives.len() && self.pin_exists(pin) && self.effective_level(pin) {
                v |= 1 << bit;
            }
        }
        v
    }

    fn check_pin_edges(&mut self) {
        for port in 0..3 {
            let now = self.pin_register(port);
            let changed = now ^ self.last_level[port];
            if changed == 0 {
                continue;
            }
            let rising = changed & now;
            let falling = changed & !now;
            self.last_level[port] = now;
            match self.kind {
                McuKind::Atmega328p => {
                    if port == 2 {
                        for (n, bit) in [(0usize, 2u8), (1, 3)] {
                            if changed & (1 << bit) != 0 {
                                let isc = (self.eicra >> (2 * n)) & 3;
                                let hit = match isc {
                                    1 => true,
                                    2 => falling & (1 << bit) != 0,
                                    3 => rising & (1 << bit) != 0,
                                    _ => false,
                                };
                                if hit {
                                    self.eifr |= 1 << n;
                                }
                            }
                        }
                    }
                    if changed & self.pcmsk[port.min(2)] != 0 {
                        let idx = [0usize, 1, 2][port];
                        self.pcifr |= 1 << idx;
                    }
                }
                McuKind::Attiny85 => {
                    if port == 0 {
                        if changed & 0x04 != 0 {
                            let isc = self.mcucr & 3;
                            let hit = match isc {
                                1 => true,
                                2 => falling & 0x04 != 0,
                                3 => rising & 0x04 != 0,
                                _ => false,
                            };
                            if hit {
                                self.io_shadow[0x5A] |= 0x40;
                            }
                        }
                        if changed & self.pcmsk[0] != 0 {
                            self.io_shadow[0x5A] |= 0x20;
                        }
                    }
                }
            }
            self.irq_dirty = true;
        }
    }

    // ---------------------------------------------------------------------------------
    // I²C devices and serial port
    // ---------------------------------------------------------------------------------

    /// Attach an I²C slave. It is reachable through the hardware TWI and through any
    /// bit-banged bus registered with [`Mcu::add_bitbang_bus`].
    pub fn attach_i2c_slave(&mut self, slave: Box<dyn I2cSlave>) {
        self.slaves.push(slave);
    }

    /// Decode software I²C on the given SDA / SCL pins.
    pub fn add_bitbang_bus(&mut self, sda: PinId, scl: PinId) {
        if !self.bitbang.iter().any(|d| d.sda_pin == sda && d.scl_pin == scl) {
            self.bitbang.push(BitBangDecoder::new(sda, scl));
        }
    }

    pub fn clear_i2c(&mut self) {
        self.slaves.clear();
        self.bitbang.clear();
    }

    /// Pins used by the hardware TWI (SDA, SCL), if any.
    pub fn twi_pins(&self) -> Option<(PinId, PinId)> {
        match self.kind {
            McuKind::Atmega328p => Some((12, 13)),
            McuKind::Attiny85 => None,
        }
    }

    /// Drain bytes the firmware transmitted on the UART.
    pub fn take_serial_output(&mut self) -> Vec<u8> {
        std::mem::take(&mut self.usart.tx_log)
    }

    /// Receive the UART from the RXD pin voltage (true) or from [`Mcu::send_serial`]
    /// (false, the default: a serial monitor on a USB bridge).
    pub fn set_uart_rx_electrical(&mut self, on: bool) {
        self.usart.rx_electrical = on;
    }

    /// Queue bytes to be received by the UART.
    pub fn send_serial(&mut self, bytes: &[u8]) {
        self.usart.rx_queue.extend(bytes.iter().copied());
    }

    pub fn serial_baud(&self) -> f64 {
        self.usart.baud(self.f_cpu)
    }

    pub fn eeprom(&self) -> &[u8] {
        &self.eeprom
    }

    pub fn pc(&self) -> u32 {
        self.pc
    }

    /// Byte at a data-space address (for tests / debugging).
    pub fn peek(&self, addr: u16) -> u8 {
        self.data.get(addr as usize).copied().unwrap_or(0)
    }

    // ---------------------------------------------------------------------------------
    // Data space
    // ---------------------------------------------------------------------------------

    pub(crate) fn read_data(&mut self, addr: u16) -> u8 {
        if addr < 0x20 {
            self.data[addr as usize]
        } else if addr < self.spec.io_end {
            self.io_read(addr, true)
        } else {
            self.data.get(addr as usize).copied().unwrap_or(0)
        }
    }

    pub(crate) fn read_data_raw(&mut self, addr: u16) -> u8 {
        if addr < 0x20 {
            self.data[addr as usize]
        } else if addr < self.spec.io_end {
            self.io_read(addr, false)
        } else {
            self.data.get(addr as usize).copied().unwrap_or(0)
        }
    }

    pub(crate) fn write_data(&mut self, addr: u16, v: u8) {
        if addr < 0x20 {
            self.data[addr as usize] = v;
        } else if addr < self.spec.io_end {
            self.io_write(addr, v);
        } else if let Some(b) = self.data.get_mut(addr as usize) {
            *b = v;
        }
    }

    pub(crate) fn is_pin_register(&self, addr: u16) -> bool {
        match self.kind {
            McuKind::Atmega328p => matches!(addr, 0x23 | 0x26 | 0x29),
            McuKind::Attiny85 => addr == 0x36,
        }
    }

    pub(crate) fn is_flag_register(&self, addr: u16) -> bool {
        match self.kind {
            McuKind::Atmega328p => matches!(addr, 0x35..=0x37 | 0x3B | 0x3C),
            McuKind::Attiny85 => matches!(addr, 0x58 | 0x5A),
        }
    }

    pub(crate) fn sleep_enabled(&self) -> bool {
        match self.kind {
            McuKind::Atmega328p => self.smcr & 1 != 0,
            McuKind::Attiny85 => self.mcucr & 0x20 != 0,
        }
    }

    fn power_down(&self) -> bool {
        match self.kind {
            McuKind::Atmega328p => (self.smcr >> 1) & 7 == 2,
            McuKind::Attiny85 => (self.mcucr >> 3) & 3 == 2,
        }
    }

    pub(crate) fn wdt_reset(&mut self) {
        self.wdt.counter = 0;
    }

    fn port_toggle(&mut self, port: usize, mask: u8) {
        self.ports[port].port ^= mask;
        self.update_pins();
    }

    fn io_read(&mut self, addr: u16, side_effects: bool) -> u8 {
        match addr {
            0x5D => return self.sp as u8,
            0x5E => return (self.sp >> 8) as u8,
            0x5F => return self.sreg,
            _ => {}
        }
        match self.kind {
            McuKind::Atmega328p => match addr {
                0x23 => self.pin_register(0),
                0x24 => self.ports[0].ddr,
                0x25 => self.ports[0].port,
                0x26 => self.pin_register(1) & 0x7F,
                0x27 => self.ports[1].ddr,
                0x28 => self.ports[1].port,
                0x29 => self.pin_register(2),
                0x2A => self.ports[2].ddr,
                0x2B => self.ports[2].port,
                0x35 => self.t0.flags & 0x07,
                0x36 => self.t1.flags & 0x27,
                0x37 => self.t2.flags & 0x07,
                0x3B => self.pcifr,
                0x3C => self.eifr,
                0x3D => self.eimsk,
                0x3F => self.ee.eecr,
                0x40 => self.ee.eedr,
                0x41 => self.ee.eear as u8,
                0x42 => (self.ee.eear >> 8) as u8,
                0x44 => self.t0.tccra,
                0x45 => self.t0.tccrb,
                0x46 => self.t0.tcnt as u8,
                0x47 => self.t0.ocr_value(0) as u8,
                0x48 => self.t0.ocr_value(1) as u8,
                0x4D => self.spsr,
                0x53 => self.smcr,
                0x54 => self.mcusr,
                0x55 => self.mcucr,
                0x60 => self.wdt.wdtcsr,
                0x68 => self.pcicr,
                0x69 => self.eicra,
                0x6B => self.pcmsk[0],
                0x6C => self.pcmsk[1],
                0x6D => self.pcmsk[2],
                0x6E => self.t0.mask,
                0x6F => self.t1.mask,
                0x70 => self.t2.mask,
                0x78 => {
                    let (h, l) = self.adc.adch_adcl();
                    if side_effects {
                        self.adc.latched_high = Some(h);
                    }
                    l
                }
                0x79 => {
                    let (h, _) = self.adc.adch_adcl();
                    if side_effects {
                        self.adc.latched_high.take().unwrap_or(h)
                    } else {
                        h
                    }
                }
                0x7A => self.adc.adcsra,
                0x7B => self.adc.adcsrb,
                0x7C => self.adc.admux,
                0x80 => self.t1.tccra,
                0x81 => self.t1.tccrb,
                0x84 => {
                    if side_effects {
                        self.t1.temp = (self.t1.tcnt >> 8) as u8;
                    }
                    self.t1.tcnt as u8
                }
                0x86 => {
                    if side_effects {
                        self.t1.temp = (self.t1.icr >> 8) as u8;
                    }
                    self.t1.icr as u8
                }
                0x88 => {
                    let v = self.t1.ocr_value(0);
                    if side_effects {
                        self.t1.temp = (v >> 8) as u8;
                    }
                    v as u8
                }
                0x8A => {
                    let v = self.t1.ocr_value(1);
                    if side_effects {
                        self.t1.temp = (v >> 8) as u8;
                    }
                    v as u8
                }
                0x85 | 0x87 | 0x89 | 0x8B => self.t1.temp,
                0xB0 => self.t2.tccra,
                0xB1 => self.t2.tccrb,
                0xB2 => self.t2.tcnt as u8,
                0xB3 => self.t2.ocr_value(0) as u8,
                0xB4 => self.t2.ocr_value(1) as u8,
                0xB8 => self.twi.twbr,
                0xB9 => self.twi.twsr,
                0xBA => self.twi.twar,
                0xBB => self.twi.twdr,
                0xBC => self.twi.twcr,
                0xC0 => self.usart.ucsra,
                0xC1 => self.usart.ucsrb,
                0xC2 => self.usart.ucsrc,
                0xC4 => self.usart.ubrr as u8,
                0xC5 => (self.usart.ubrr >> 8) as u8,
                0xC6 => {
                    if side_effects {
                        let v = self.usart.read_udr();
                        self.irq_dirty = true;
                        v
                    } else {
                        0
                    }
                }
                _ => self.io_shadow[addr as usize],
            },
            McuKind::Attiny85 => match addr {
                0x23 => self.adc.adcsrb,
                0x24 => {
                    let (h, l) = self.adc.adch_adcl();
                    if side_effects {
                        self.adc.latched_high = Some(h);
                    }
                    l
                }
                0x25 => {
                    let (h, _) = self.adc.adch_adcl();
                    if side_effects {
                        self.adc.latched_high.take().unwrap_or(h)
                    } else {
                        h
                    }
                }
                0x26 => self.adc.adcsra,
                0x27 => self.adc.admux,
                0x2E => self.io_shadow[0x2E] | 0x40, // USISR: USIOIF stub
                0x35 => self.pcmsk[0],
                0x36 => self.pin_register(0) & 0x3F,
                0x37 => self.ports[0].ddr,
                0x38 => self.ports[0].port,
                0x3C => self.ee.eecr,
                0x3D => self.ee.eedr,
                0x3E => self.ee.eear as u8,
                0x3F => (self.ee.eear >> 8) as u8,
                0x41 => self.wdt.wdtcsr,
                0x47 => {
                    let v = self.io_shadow[0x47];
                    if v & 0x02 != 0 {
                        v | 0x01
                    } else {
                        v
                    }
                }
                0x48 => self.t0.ocr_value(1) as u8,
                0x49 => self.t0.ocr_value(0) as u8,
                0x4A => self.t0.tccra,
                0x4B => self.tiny_t1.ocr1b,
                0x4C => self.tiny_t1.gtccr,
                0x4D => self.tiny_t1.ocr1c,
                0x4E => self.tiny_t1.ocr1a,
                0x4F => self.tiny_t1.tcnt,
                0x50 => self.tiny_t1.tccr1,
                0x52 => self.t0.tcnt as u8,
                0x53 => self.t0.tccrb,
                0x54 => self.mcusr,
                0x55 => self.mcucr,
                0x58 => self.tiny_tifr(),
                0x59 => self.tiny_timsk(),
                _ => self.io_shadow[addr as usize],
            },
        }
    }

    fn tiny_tifr(&self) -> u8 {
        let t0 = self.t0.flags;
        let t1 = self.tiny_t1.flags;
        (u8::from(t1 & OCFA != 0) << 6) | (u8::from(t1 & OCFB != 0) << 5) | (u8::from(t0 & OCFA != 0) << 4) | (u8::from(t0 & OCFB != 0) << 3) | (u8::from(t1 & TOV != 0) << 2) | (u8::from(t0 & TOV != 0) << 1)
    }

    fn tiny_timsk(&self) -> u8 {
        self.io_shadow[0x59]
    }

    fn write_timer1_16(&mut self, addr: u16, v: u8) {
        let full = (u16::from(self.t1.temp) << 8) | u16::from(v);
        match addr {
            0x84 => self.t1.tcnt = full,
            0x86 => self.t1.icr = full,
            0x88 => self.t1.write_ocr(0, full),
            0x8A => self.t1.write_ocr(1, full),
            _ => {}
        }
    }

    fn io_write(&mut self, addr: u16, v: u8) {
        match addr {
            0x5D => {
                self.sp = (self.sp & 0xFF00) | u16::from(v);
                return;
            }
            0x5E => {
                self.sp = (self.sp & 0x00FF) | (u16::from(v) << 8);
                return;
            }
            0x5F => {
                self.sreg = v;
                return;
            }
            _ => {}
        }
        self.irq_dirty = true;
        match self.kind {
            McuKind::Atmega328p => match addr {
                0x23 => self.port_toggle(0, v),
                0x24 => {
                    self.ports[0].ddr = v;
                    self.update_pins();
                }
                0x25 => {
                    self.ports[0].port = v;
                    self.update_pins();
                }
                0x26 => self.port_toggle(1, v & 0x7F),
                0x27 => {
                    self.ports[1].ddr = v & 0x7F;
                    self.update_pins();
                }
                0x28 => {
                    self.ports[1].port = v & 0x7F;
                    self.update_pins();
                }
                0x29 => self.port_toggle(2, v),
                0x2A => {
                    self.ports[2].ddr = v;
                    self.update_pins();
                }
                0x2B => {
                    self.ports[2].port = v;
                    self.update_pins();
                }
                0x35 => self.t0.flags &= !(v & 0x07),
                0x36 => self.t1.flags &= !(v & 0x27),
                0x37 => self.t2.flags &= !(v & 0x07),
                0x3B => self.pcifr &= !v,
                0x3C => self.eifr &= !v,
                0x3D => self.eimsk = v & 3,
                0x3F => self.eecr_write(v),
                0x40 => self.ee.eedr = v,
                0x41 => self.ee.eear = (self.ee.eear & 0xFF00) | u16::from(v),
                0x42 => self.ee.eear = (self.ee.eear & 0x00FF) | (u16::from(v & 3) << 8),
                0x44 => {
                    self.t0.tccra = v;
                    self.update_pins();
                }
                0x45 => {
                    self.t0.tccrb = v & 0x0F;
                    self.update_pins();
                }
                0x46 => self.t0.tcnt = u16::from(v),
                0x47 => self.t0.write_ocr(0, u16::from(v)),
                0x48 => self.t0.write_ocr(1, u16::from(v)),
                0x4C => self.io_shadow[0x4C] = v,
                0x4E => {
                    // SPI stub: transfer completes immediately, reads back 0xFF.
                    self.io_shadow[0x4E] = 0xFF;
                    self.spsr |= 0x80;
                }
                0x4D => self.spsr = (self.spsr & 0x80) | (v & 1),
                0x53 => self.smcr = v & 0x0F,
                0x54 => self.mcusr &= v,
                0x55 => {
                    self.mcucr = v;
                    self.update_pins();
                }
                0x60 => self.wdt_write(v),
                0x68 => self.pcicr = v & 7,
                0x69 => self.eicra = v & 0x0F,
                0x6B => self.pcmsk[0] = v,
                0x6C => self.pcmsk[1] = v & 0x7F,
                0x6D => self.pcmsk[2] = v,
                0x6E => self.t0.mask = v & 7,
                0x6F => self.t1.mask = v & 0x27,
                0x70 => self.t2.mask = v & 7,
                0x7A => self.adcsra_write(v),
                0x7B => self.adc.adcsrb = v,
                0x7C => self.adc.admux = v,
                0x80 => {
                    self.t1.tccra = v;
                    self.update_pins();
                }
                0x81 => {
                    self.t1.tccrb = v;
                    self.update_pins();
                }
                0x85 | 0x87 | 0x89 | 0x8B => self.t1.temp = v,
                0x84 | 0x86 | 0x88 | 0x8A => self.write_timer1_16(addr, v),
                0xB0 => {
                    self.t2.tccra = v;
                    self.update_pins();
                }
                0xB1 => {
                    self.t2.tccrb = v & 0x0F;
                    self.update_pins();
                }
                0xB2 => self.t2.tcnt = u16::from(v),
                0xB3 => self.t2.write_ocr(0, u16::from(v)),
                0xB4 => self.t2.write_ocr(1, u16::from(v)),
                0xB8 => self.twi.twbr = v,
                0xB9 => self.twi.twsr = (self.twi.twsr & 0xF8) | (v & 3),
                0xBA => self.twi.twar = v,
                0xBB => self.twi.twdr = v,
                0xBC => self.twcr_write(v),
                0xC0 => self.usart.ucsra = (self.usart.ucsra & !(TXC | 0x03)) & !(v & TXC) | (v & 0x03) | (self.usart.ucsra & TXC & !v),
                0xC1 => {
                    self.usart.ucsrb = v;
                    self.update_pins();
                }
                0xC2 => self.usart.ucsrc = v,
                0xC4 => self.usart.ubrr = (self.usart.ubrr & 0x0F00) | u16::from(v),
                0xC5 => self.usart.ubrr = (self.usart.ubrr & 0x00FF) | (u16::from(v & 0x0F) << 8),
                0xC6 => self.usart.write_udr(v),
                _ => self.io_shadow[addr as usize] = v,
            },
            McuKind::Attiny85 => match addr {
                0x23 => self.adc.adcsrb = v,
                0x26 => self.adcsra_write(v),
                0x27 => self.adc.admux = v,
                0x35 => self.pcmsk[0] = v & 0x3F,
                0x36 => self.port_toggle(0, v & 0x3F),
                0x37 => {
                    self.ports[0].ddr = v & 0x3F;
                    self.update_pins();
                }
                0x38 => {
                    self.ports[0].port = v & 0x3F;
                    self.update_pins();
                }
                0x3C => self.eecr_write(v),
                0x3D => self.ee.eedr = v,
                0x3E => self.ee.eear = (self.ee.eear & 0xFF00) | u16::from(v),
                0x3F => self.ee.eear = (self.ee.eear & 0x00FF) | (u16::from(v & 1) << 8),
                0x41 => self.wdt_write(v),
                0x48 => self.t0.write_ocr(1, u16::from(v)),
                0x49 => self.t0.write_ocr(0, u16::from(v)),
                0x4A => {
                    self.t0.tccra = v;
                    self.update_pins();
                }
                0x4B => self.tiny_t1.ocr1b = v,
                0x4C => {
                    self.tiny_t1.gtccr = v;
                    self.update_pins();
                }
                0x4D => self.tiny_t1.ocr1c = v,
                0x4E => self.tiny_t1.ocr1a = v,
                0x4F => self.tiny_t1.tcnt = v,
                0x50 => {
                    self.tiny_t1.tccr1 = v;
                    self.update_pins();
                }
                0x52 => self.t0.tcnt = u16::from(v),
                0x53 => {
                    self.t0.tccrb = v & 0x0F;
                    self.update_pins();
                }
                0x54 => self.mcusr &= v,
                0x55 => {
                    self.mcucr = v;
                    self.update_pins();
                }
                0x58 => {
                    if v & 0x40 != 0 {
                        self.tiny_t1.flags &= !OCFA;
                    }
                    if v & 0x20 != 0 {
                        self.tiny_t1.flags &= !OCFB;
                    }
                    if v & 0x10 != 0 {
                        self.t0.flags &= !OCFA;
                    }
                    if v & 0x08 != 0 {
                        self.t0.flags &= !OCFB;
                    }
                    if v & 0x04 != 0 {
                        self.tiny_t1.flags &= !TOV;
                    }
                    if v & 0x02 != 0 {
                        self.t0.flags &= !TOV;
                    }
                }
                0x59 => self.io_shadow[0x59] = v,
                0x5A => self.io_shadow[0x5A] &= !v,
                _ => self.io_shadow[addr as usize] = v,
            },
        }
    }

    fn eecr_write(&mut self, v: u8) {
        let keep = self.ee.eecr & 0x02;
        self.ee.eecr = (v & 0x3C) | keep;
        if v & 0x04 != 0 && v & 0x02 == 0 {
            self.ee.master_write_window = 4;
        }
        if v & 0x02 != 0 && self.ee.master_write_window > 0 && self.ee.write_busy == 0 {
            let a = self.ee.eear as usize % self.eeprom.len();
            let mode = (v >> 4) & 3;
            self.eeprom[a] = match mode {
                1 => 0xFF,
                2 => self.eeprom[a] & self.ee.eedr,
                _ => self.ee.eedr,
            };
            self.ee.write_busy = (self.f_cpu as f64 * 3.4e-3) as u32;
            self.ee.eecr |= 0x02;
            self.ee.eecr &= !0x04;
        }
        if v & 0x01 != 0 && self.ee.write_busy == 0 {
            let a = self.ee.eear as usize % self.eeprom.len();
            self.ee.eedr = self.eeprom[a];
            self.cycles += 4;
        }
    }

    fn wdt_write(&mut self, v: u8) {
        // WDIF is cleared by writing one.
        let wdif = self.wdt.wdtcsr & 0x80 & !(v & 0x80);
        self.wdt.wdtcsr = (v & 0x7F) | wdif;
        self.wdt.counter = 0;
    }

    fn adcsra_write(&mut self, v: u8) {
        let was_running = self.adc.adcsra & ADSC != 0;
        let adif = self.adc.adcsra & ADIF & !(v & ADIF);
        self.adc.adcsra = (v & !ADIF) | adif;
        if v & ADEN == 0 {
            self.adc.adcsra &= !ADSC;
            self.adc.first_conversion = true;
        } else if v & ADSC != 0 && !was_running {
            self.adc.start();
        }
    }

    fn twcr_write(&mut self, v: u8) {
        if v & TWEN == 0 {
            self.twi = Twi { twbr: self.twi.twbr, twsr: (self.twi.twsr & 3) | 0xF8, twar: self.twi.twar, ..Twi::default() };
            self.twi.twcr = v & !TWINT;
            self.update_pins();
            return;
        }
        let clear_int = v & TWINT != 0;
        let int_now = self.twi.twcr & TWINT;
        self.twi.twcr = (v & !TWINT) | if clear_int { 0 } else { int_now };
        if !clear_int {
            return;
        }
        if v & TWSTO != 0 {
            if let Some(i) = self.twi.active_slave.take() {
                self.slaves[i].stop();
            }
            self.twi.bus_owned = false;
            self.twi.twcr &= !TWSTO;
            self.twi.set_status(0xF8);
            if v & TWSTA != 0 {
                self.twi.pending = TwiPending::Start;
                self.twi.countdown = self.twi.scl_cycles();
            }
            return;
        }
        if v & TWSTA != 0 {
            self.twi.pending = TwiPending::Start;
            self.twi.countdown = self.twi.scl_cycles();
        } else if self.twi.bus_owned {
            self.twi.pending = TwiPending::Byte;
            self.twi.countdown = 9 * self.twi.scl_cycles();
        }
    }

    fn twi_complete(&mut self) {
        match self.twi.pending {
            TwiPending::Start => {
                if let Some(i) = self.twi.active_slave.take() {
                    self.slaves[i].stop();
                }
                let status = if self.twi.bus_owned { 0x10 } else { 0x08 };
                self.twi.bus_owned = true;
                self.twi.address_phase = true;
                self.twi.set_status(status);
            }
            TwiPending::Byte => {
                if self.twi.address_phase {
                    self.twi.address_phase = false;
                    let addr = self.twi.twdr >> 1;
                    let read = self.twi.twdr & 1 != 0;
                    self.twi.reading = read;
                    match self.slaves.iter().position(|s| s.address() == addr && s.powered()) {
                        Some(i) => {
                            self.slaves[i].start();
                            self.twi.active_slave = Some(i);
                            self.twi.set_status(if read { 0x40 } else { 0x18 });
                        }
                        None => {
                            self.twi.active_slave = None;
                            self.twi.set_status(if read { 0x48 } else { 0x20 });
                        }
                    }
                } else if !self.twi.reading {
                    let ack = match self.twi.active_slave {
                        Some(i) => self.slaves[i].write(self.twi.twdr),
                        None => false,
                    };
                    self.twi.set_status(if ack { 0x28 } else { 0x30 });
                } else {
                    self.twi.twdr = match self.twi.active_slave {
                        Some(i) => self.slaves[i].read(),
                        None => 0xFF,
                    };
                    let ack = self.twi.twcr & TWEA != 0;
                    self.twi.set_status(if ack { 0x50 } else { 0x58 });
                }
            }
            _ => {}
        }
        self.twi.pending = TwiPending::None;
        self.twi.twcr |= TWINT;
        self.irq_dirty = true;
    }

    fn next_noise(&mut self) -> f64 {
        // Sum of uniforms ~ gaussian.
        let mut acc = 0.0;
        for _ in 0..4 {
            self.noise_state ^= self.noise_state << 13;
            self.noise_state ^= self.noise_state >> 17;
            self.noise_state ^= self.noise_state << 5;
            acc += f64::from(self.noise_state) / f64::from(u32::MAX) - 0.5;
        }
        acc * 1.732
    }

    fn adc_sample(&mut self) -> u16 {
        let admux = self.adc.admux;
        let (vin, vref) = match self.kind {
            McuKind::Atmega328p => {
                let ch = admux & 0x0F;
                let vin = match ch {
                    0..=5 => self.analog_v[8 + ch as usize],
                    6 => self.analog_v[24],
                    7 => self.analog_v[25],
                    8 => 0.314,
                    14 => 1.1,
                    _ => 0.0,
                };
                let vref = match admux >> 6 {
                    3 => 1.1,
                    _ => self.vcc,
                };
                (vin, vref)
            }
            McuKind::Attiny85 => {
                let ch = admux & 0x0F;
                let vin = match ch {
                    0 => self.analog_v[5],
                    1 => self.analog_v[2],
                    2 => self.analog_v[4],
                    3 => self.analog_v[3],
                    12 => 1.1,
                    15 => 0.3,
                    _ => 0.0,
                };
                let refs = ((admux >> 6) & 3) | ((admux >> 2) & 4);
                let vref = match refs {
                    1 => self.analog_v[0],
                    2 => 1.1,
                    6 | 7 => 2.56,
                    _ => self.vcc,
                };
                (vin, vref)
            }
        };
        if vref <= 0.01 {
            return 1023;
        }
        let noise = self.next_noise() * self.adc_noise_lsb;
        let code = (vin / vref * 1024.0 + noise).floor();
        code.clamp(0.0, 1023.0) as u16
    }

    // ---------------------------------------------------------------------------------
    // Interrupts
    // ---------------------------------------------------------------------------------

    fn update_irq(&mut self) {
        let mut p: u32 = 0;
        let mut set = |cond: bool, vec: u32| {
            if cond {
                p |= 1 << vec;
            }
        };
        match self.kind {
            McuKind::Atmega328p => {
                let pd = self.pin_register(2);
                for n in 0..2 {
                    let level_low = (self.eicra >> (2 * n)) & 3 == 0 && pd & (1 << (2 + n)) == 0;
                    set(self.eimsk & (1 << n) != 0 && (self.eifr & (1 << n) != 0 || level_low), 1 + n);
                }
                for n in 0..3 {
                    set(self.pcicr & (1 << n) != 0 && self.pcifr & (1 << n) != 0, 3 + n);
                }
                set(self.wdt.wdtcsr & 0xC0 == 0xC0, 6);
                let t2 = self.t2.flags & self.t2.mask;
                set(t2 & OCFA != 0, 7);
                set(t2 & OCFB != 0, 8);
                set(t2 & TOV != 0, 9);
                let t1 = self.t1.flags & self.t1.mask;
                set(t1 & ICF != 0, 10);
                set(t1 & OCFA != 0, 11);
                set(t1 & OCFB != 0, 12);
                set(t1 & TOV != 0, 13);
                let t0 = self.t0.flags & self.t0.mask;
                set(t0 & OCFA != 0, 14);
                set(t0 & OCFB != 0, 15);
                set(t0 & TOV != 0, 16);
                let ua = self.usart.ucsra;
                let ub = self.usart.ucsrb;
                set(ub & 0x80 != 0 && ua & RXC != 0, 18);
                set(ub & 0x20 != 0 && ua & UDRE != 0, 19);
                set(ub & 0x40 != 0 && ua & TXC != 0, 20);
                set(self.adc.adcsra & (ADIE | ADIF) == (ADIE | ADIF), 21);
                set(self.ee.eecr & 0x08 != 0 && self.ee.eecr & 0x02 == 0, 22);
                set(self.twi.twcr & (TWIE | TWINT) == (TWIE | TWINT) && self.twi.twcr & TWEN != 0, 24);
            }
            McuKind::Attiny85 => {
                let gimsk = self.io_shadow[0x5B];
                let gifr = self.io_shadow[0x5A];
                let level_low = self.mcucr & 3 == 0 && self.pin_register(0) & 0x04 == 0;
                set(gimsk & 0x40 != 0 && (gifr & 0x40 != 0 || level_low), 1);
                set(gimsk & 0x20 != 0 && gifr & 0x20 != 0, 2);
                let timsk = self.io_shadow[0x59];
                let tifr = self.tiny_tifr();
                let en = timsk & tifr;
                set(en & 0x40 != 0, 3);
                set(en & 0x04 != 0, 4);
                set(en & 0x02 != 0, 5);
                set(self.ee.eecr & 0x08 != 0 && self.ee.eecr & 0x02 == 0, 6);
                set(self.adc.adcsra & (ADIE | ADIF) == (ADIE | ADIF), 8);
                set(en & 0x20 != 0, 9);
                set(en & 0x10 != 0, 10);
                set(en & 0x08 != 0, 11);
                set(self.wdt.wdtcsr & 0xC0 == 0xC0, 12);
            }
        }
        self.pending = p;
        self.irq_dirty = false;
    }

    fn acknowledge(&mut self, vec: u32) {
        match self.kind {
            McuKind::Atmega328p => match vec {
                1 | 2 => self.eifr &= !(1 << (vec - 1)),
                3..=5 => self.pcifr &= !(1 << (vec - 3)),
                6 => self.wdt.wdtcsr &= !0x80,
                7 => self.t2.flags &= !OCFA,
                8 => self.t2.flags &= !OCFB,
                9 => self.t2.flags &= !TOV,
                10 => self.t1.flags &= !ICF,
                11 => self.t1.flags &= !OCFA,
                12 => self.t1.flags &= !OCFB,
                13 => self.t1.flags &= !TOV,
                14 => self.t0.flags &= !OCFA,
                15 => self.t0.flags &= !OCFB,
                16 => self.t0.flags &= !TOV,
                20 => self.usart.ucsra &= !TXC,
                21 => self.adc.adcsra &= !ADIF,
                _ => {}
            },
            McuKind::Attiny85 => match vec {
                1 => self.io_shadow[0x5A] &= !0x40,
                2 => self.io_shadow[0x5A] &= !0x20,
                3 => self.tiny_t1.flags &= !OCFA,
                4 => self.tiny_t1.flags &= !TOV,
                5 => self.t0.flags &= !TOV,
                8 => self.adc.adcsra &= !ADIF,
                9 => self.tiny_t1.flags &= !OCFB,
                10 => self.t0.flags &= !OCFA,
                11 => self.t0.flags &= !OCFB,
                12 => self.wdt.wdtcsr &= !0x80,
                _ => {}
            },
        }
    }

    fn service_interrupt(&mut self) {
        let vec = self.pending.trailing_zeros();
        self.acknowledge(vec);
        let ret = self.pc;
        self.push_pc(ret);
        self.sreg &= !0x80;
        self.pc = vec * self.spec.vector_words;
        self.cycles += 4;
        self.tick_peripherals(4);
        self.irq_dirty = true;
    }

    // ---------------------------------------------------------------------------------
    // Run loop
    // ---------------------------------------------------------------------------------

    fn tick_peripherals(&mut self, c: u32) {
        let (f0, f1, f2, ft) = (self.t0.flags, self.t1.flags, self.t2.flags, self.tiny_t1.flags);
        let mut oc_changed = self.t0.tick(c);
        match self.kind {
            McuKind::Atmega328p => {
                oc_changed |= self.t1.tick(c);
                oc_changed |= self.t2.tick(c);
                let (ua, flags_twcr) = (self.usart.ucsra, self.twi.twcr);
                let rx_level = self.input_level[2] & 1 != 0;
                oc_changed |= self.usart.tick(c, rx_level);
                if self.usart.ucsra != ua {
                    self.irq_dirty = true;
                }
                if self.twi.pending != TwiPending::None {
                    if self.twi.countdown > c {
                        self.twi.countdown -= c;
                    } else {
                        self.twi_complete();
                    }
                }
                let _ = flags_twcr;
            }
            McuKind::Attiny85 => {
                oc_changed |= self.tiny_t1.tick(c);
            }
        }
        if self.adc.tick(c) {
            let v = self.adc_sample();
            self.adc.finish(v);
            self.irq_dirty = true;
        }
        if self.ee.master_write_window > 0 {
            self.ee.master_write_window = self.ee.master_write_window.saturating_sub(c);
        }
        if self.ee.write_busy > 0 {
            self.ee.write_busy = self.ee.write_busy.saturating_sub(c);
            if self.ee.write_busy == 0 {
                self.ee.eecr &= !0x02;
                self.irq_dirty = true;
            }
        }
        if self.wdt.wdtcsr & 0x48 != 0 {
            self.wdt.counter += u64::from(c);
            if self.wdt.counter >= self.wdt.timeout_cycles(self.f_cpu) {
                self.wdt.counter = 0;
                if self.wdt.wdtcsr & 0x40 != 0 && self.wdt.wdtcsr & 0x80 == 0 {
                    self.wdt.wdtcsr |= 0x80;
                    self.irq_dirty = true;
                } else if self.wdt.wdtcsr & 0x08 != 0 {
                    self.mcusr |= 0x08;
                    self.reset();
                }
            }
        }
        if (self.t0.flags, self.t1.flags, self.t2.flags, self.tiny_t1.flags) != (f0, f1, f2, ft) {
            self.irq_dirty = true;
        }
        if oc_changed {
            self.update_pins();
        }
    }

    /// Execute up to `max_cycles` CPU cycles. Returns early (after the instruction that
    /// caused it) when a pin configuration changes, so the caller can update the analog
    /// circuit at the exact moment of the edge.
    pub fn run(&mut self, max_cycles: u64) -> StopReason {
        let target = self.cycles + max_cycles;
        self.pins_changed = false;
        if self.in_reset || !self.firmware_loaded {
            self.cycles = target;
            return StopReason::CyclesDone;
        }
        while self.cycles < target {
            if self.irq_dirty {
                self.update_irq();
            }
            if self.sleeping {
                if self.pending != 0 {
                    self.sleeping = false;
                    self.cycles += 4; // wake-up latency
                } else {
                    let chunk = (target - self.cycles).min(64) as u32;
                    if self.power_down() {
                        // Only the watchdog runs in power-down.
                        if self.wdt.wdtcsr & 0x48 != 0 {
                            self.wdt.counter += u64::from(chunk);
                        }
                    } else {
                        self.tick_peripherals(chunk);
                    }
                    self.cycles += u64::from(chunk);
                    if self.pins_changed {
                        return StopReason::PinsChanged;
                    }
                    continue;
                }
            }
            if self.irq_delay {
                self.irq_delay = false;
            } else if self.pending != 0 && self.sreg & 0x80 != 0 {
                self.service_interrupt();
            }
            let c = self.execute();
            self.instructions += 1;
            self.cycles += u64::from(c);
            self.tick_peripherals(c);
            if self.pins_changed {
                return StopReason::PinsChanged;
            }
        }
        StopReason::CyclesDone
    }
}
