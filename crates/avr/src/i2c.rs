//! I²C bus: slave device trait and a pin-level (bit-banged) protocol decoder.

use std::any::Any;
use std::sync::{Arc, Mutex};

use crate::ssd1306::Ssd1306;

/// A device on the I²C bus.
pub trait I2cSlave: Send {
    /// 7-bit address.
    fn address(&self) -> u8;
    /// Whether the device is powered (an unpowered device never ACKs).
    fn powered(&self) -> bool {
        true
    }
    fn start(&mut self) {}
    /// Master wrote a byte; return true to ACK.
    fn write(&mut self, byte: u8) -> bool;
    /// Master reads a byte.
    fn read(&mut self) -> u8 {
        0xFF
    }
    fn stop(&mut self) {}
    fn as_any(&self) -> &dyn Any;
}

/// Shared handle so the GUI can read the display while the simulation thread writes it.
pub type Ssd1306Handle = Arc<Mutex<Ssd1306>>;

/// Adapter registering a shared SSD1306 on the bus.
pub struct SharedSsd1306(pub Ssd1306Handle);

impl I2cSlave for SharedSsd1306 {
    fn address(&self) -> u8 {
        self.0.lock().map(|d| d.address).unwrap_or(0x3C)
    }
    fn powered(&self) -> bool {
        self.0.lock().map(|d| d.powered).unwrap_or(false)
    }
    fn start(&mut self) {
        if let Ok(mut d) = self.0.lock() {
            d.i2c_start();
        }
    }
    fn write(&mut self, byte: u8) -> bool {
        self.0.lock().map(|mut d| d.i2c_write(byte)).unwrap_or(false)
    }
    fn stop(&mut self) {
        if let Ok(mut d) = self.0.lock() {
            d.i2c_stop();
        }
    }
    fn as_any(&self) -> &dyn Any {
        self
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum BbState {
    Idle,
    /// Receiving the address byte.
    Address,
    /// Master writing data to the slave.
    Write,
    /// Master reading data from the slave.
    Read,
    /// Address not acknowledged: ignore until STOP / START.
    Ignore,
}

/// Decodes START/STOP/bytes from SDA/SCL line levels sampled whenever pins change.
#[derive(Debug, Clone)]
pub struct BitBangDecoder {
    pub sda_pin: u8,
    pub scl_pin: u8,
    sda: bool,
    scl: bool,
    state: BbState,
    shift: u8,
    bits: u8,
    /// 9th clock (ACK) in progress.
    in_ack: bool,
    /// The slave is pulling SDA low.
    pub slave_pull_low: bool,
    slave: Option<usize>,
    read_byte: u8,
    master_nack: bool,
}

impl BitBangDecoder {
    pub fn new(sda_pin: u8, scl_pin: u8) -> Self {
        Self { sda_pin, scl_pin, sda: true, scl: true, state: BbState::Idle, shift: 0, bits: 0, in_ack: false, slave_pull_low: false, slave: None, read_byte: 0xFF, master_nack: false }
    }

    /// Feed new line levels as driven by the master (before the slave's pull-down).
    pub fn update(&mut self, sda_master: bool, scl: bool, slaves: &mut [Box<dyn I2cSlave>]) {
        let (prev_m, prev_scl) = (self.sda, self.scl);
        if prev_scl && scl && sda_master != prev_m {
            if !sda_master {
                self.on_start(slaves);
            } else {
                self.on_stop(slaves);
            }
        } else if !prev_scl && scl {
            let line = sda_master && !self.slave_pull_low;
            self.on_scl_rise(line, slaves);
        } else if prev_scl && !scl {
            self.on_scl_fall(slaves);
        }
        self.sda = sda_master;
        self.scl = scl;
    }

    fn on_start(&mut self, slaves: &mut [Box<dyn I2cSlave>]) {
        if let Some(i) = self.slave {
            slaves[i].stop();
        }
        self.state = BbState::Address;
        self.shift = 0;
        self.bits = 0;
        self.in_ack = false;
        self.slave_pull_low = false;
        self.slave = None;
    }

    fn on_stop(&mut self, slaves: &mut [Box<dyn I2cSlave>]) {
        if let Some(i) = self.slave.take() {
            slaves[i].stop();
        }
        self.state = BbState::Idle;
        self.slave_pull_low = false;
        self.in_ack = false;
    }

    fn on_scl_rise(&mut self, sda: bool, _slaves: &mut [Box<dyn I2cSlave>]) {
        if self.state == BbState::Idle || self.state == BbState::Ignore {
            return;
        }
        if self.in_ack {
            if self.state == BbState::Read {
                // Master ACK/NACK after a byte we sent.
                self.master_nack = sda;
            }
            return;
        }
        self.shift = (self.shift << 1) | u8::from(sda);
        self.bits += 1;
    }

    fn on_scl_fall(&mut self, slaves: &mut [Box<dyn I2cSlave>]) {
        match self.state {
            BbState::Idle | BbState::Ignore => {}
            _ if self.in_ack => {
                // End of the ACK clock.
                self.in_ack = false;
                self.slave_pull_low = false;
                self.bits = 0;
                self.shift = 0;
                if self.state == BbState::Read {
                    if self.master_nack {
                        self.state = BbState::Ignore;
                    } else if let Some(i) = self.slave {
                        self.read_byte = slaves[i].read();
                        self.drive_read_bit();
                    }
                }
            }
            BbState::Read => {
                if self.bits >= 8 {
                    self.in_ack = true;
                    self.slave_pull_low = false;
                } else {
                    self.drive_read_bit();
                }
            }
            BbState::Address | BbState::Write if self.bits == 8 => {
                let byte = self.shift;
                let ack = if self.state == BbState::Address {
                    let addr = byte >> 1;
                    let read = byte & 1 != 0;
                    match slaves.iter().position(|s| s.address() == addr && s.powered()) {
                        Some(i) => {
                            slaves[i].start();
                            self.slave = Some(i);
                            self.state = if read { BbState::Read } else { BbState::Write };
                            if read {
                                self.read_byte = slaves[i].read();
                            }
                            true
                        }
                        None => {
                            self.state = BbState::Ignore;
                            false
                        }
                    }
                } else if let Some(i) = self.slave {
                    slaves[i].write(byte)
                } else {
                    false
                };
                self.in_ack = true;
                self.slave_pull_low = ack;
            }
            _ => {}
        }
    }

    fn drive_read_bit(&mut self) {
        let bit = (self.read_byte >> (7 - self.bits.min(7))) & 1;
        self.slave_pull_low = bit == 0;
        self.bits += 1;
    }
}
