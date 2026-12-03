//! # cs_avr
//!
//! AVR 8-bit microcontroller emulator designed for co-simulation with an analog circuit
//! solver. It runs real firmware (Intel HEX produced by avr-gcc / the Arduino IDE
//! "Export compiled binary") instruction by instruction with datasheet cycle counts.
//!
//! Implemented:
//! * Complete AVRe+ instruction set used by avr-gcc (incl. MUL family, LPM, MOVW).
//! * ATmega328P: GPIO B/C/D, Timer0/1/2 (normal, CTC, fast & phase-correct PWM with
//!   output-compare pins), USART0, ADC (with external analog voltages), TWI (I²C master),
//!   EEPROM, external & pin-change interrupts, watchdog, sleep.
//! * ATtiny85: GPIO B, Timer0 (with PWM), Timer1 (basic), ADC, EEPROM, interrupts.
//! * I²C bus with software (bit-banged) decoding on any pin pair and a hardware TWI path.
//! * SSD1306 OLED controller model.
//! * HD44780 16×2 character LCD behind a PCF8574 I²C backpack.

pub mod cpu;
pub mod decode;
pub mod hd44780;
pub mod hex;
pub mod i2c;
pub mod mcu;
pub mod mpu6050;
pub mod peripherals;
pub mod ssd1306;

pub use hd44780::{Lcd1602, Lcd1602Handle, SharedLcd1602};
pub use i2c::{I2cSlave, Ssd1306Handle};
pub use mpu6050::{Mpu6050, Mpu6050Handle};
pub use mcu::{Mcu, McuKind, PinDrive, PinId, StopReason};
pub use ssd1306::Ssd1306;
