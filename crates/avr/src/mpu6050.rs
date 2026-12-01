//! InvenSense MPU-6050 6-axis IMU, register-level model on the I²C bus.
//!
//! The host writes the physical state (specific force and angular rate in the sensor
//! frame) with [`Mpu6050::set_motion`]; the firmware sees it through the usual registers
//! with the configured full-scale ranges, the digital low-pass filter, sleep mode,
//! register auto-increment and WHO_AM_I. Unknown registers read as zero.

use std::any::Any;
use std::sync::{Arc, Mutex};

use crate::i2c::I2cSlave;

pub const WHO_AM_I: u8 = 0x75;
pub const PWR_MGMT_1: u8 = 0x6B;
pub const ACCEL_XOUT_H: u8 = 0x3B;
const SMPLRT_DIV: u8 = 0x19;
const CONFIG: u8 = 0x1A;
const GYRO_CONFIG: u8 = 0x1B;
const ACCEL_CONFIG: u8 = 0x1C;

#[derive(Debug, Clone)]
pub struct Mpu6050 {
    pub address: u8,
    pub powered: bool,
    regs: [u8; 128],
    pointer: u8,
    /// First byte after START+W is the register pointer.
    expect_pointer: bool,
    /// Specific force (m/s², sensor frame) and angular rate (rad/s).
    accel: [f64; 3],
    gyro: [f64; 3],
    /// DLPF state (filtered values).
    accel_f: [f64; 3],
    gyro_f: [f64; 3],
    pub temperature: f64,
    /// Snapshot latched at the start of a burst read (like the real output registers).
    latched: [u8; 14],
    pub reads: u64,
}

impl Mpu6050 {
    pub fn new(address: u8) -> Self {
        let mut regs = [0u8; 128];
        regs[PWR_MGMT_1 as usize] = 0x40; // SLEEP after power-up
        regs[WHO_AM_I as usize] = 0x68;
        Self { address, powered: false, regs, pointer: 0, expect_pointer: false, accel: [0.0, 0.0, 9.81], gyro: [0.0; 3], accel_f: [0.0, 0.0, 9.81], gyro_f: [0.0; 3], temperature: 25.0, latched: [0; 14], reads: 0 }
    }

    pub fn set_powered(&mut self, on: bool) {
        if on && !self.powered {
            *self = Self { powered: true, ..Self::new(self.address) };
        }
        self.powered = on;
    }

    pub fn sleeping(&self) -> bool {
        self.regs[PWR_MGMT_1 as usize] & 0x40 != 0
    }

    /// Feed the physical motion. `dt` is the time since the last call (for the DLPF).
    pub fn set_motion(&mut self, accel: [f64; 3], gyro: [f64; 3], dt: f64) {
        self.accel = accel;
        self.gyro = gyro;
        // DLPF_CFG: 0 = 260 Hz ... 6 = 5 Hz bandwidth (first-order approximation).
        let bw = match self.regs[CONFIG as usize] & 7 {
            0 => 260.0,
            1 => 184.0,
            2 => 94.0,
            3 => 44.0,
            4 => 21.0,
            5 => 10.0,
            _ => 5.0,
        };
        let a = 1.0 - (-2.0 * std::f64::consts::PI * bw * dt).exp();
        for i in 0..3 {
            self.accel_f[i] += a * (self.accel[i] - self.accel_f[i]);
            self.gyro_f[i] += a * (self.gyro[i] - self.gyro_f[i]);
        }
    }

    fn output_registers(&self) -> [u8; 14] {
        let afs = (self.regs[ACCEL_CONFIG as usize] >> 3) & 3;
        let gfs = (self.regs[GYRO_CONFIG as usize] >> 3) & 3;
        let lsb_per_g = 16384.0 / f64::from(1u16 << afs);
        let lsb_per_dps = 131.0 / f64::from(1u16 << gfs);
        let mut out = [0u8; 14];
        let mut put = |i: usize, v: f64| {
            let r = v.round().clamp(-32768.0, 32767.0) as i16;
            out[i] = (r >> 8) as u8;
            out[i + 1] = r as u8;
        };
        if self.sleeping() {
            return out;
        }
        for k in 0..3 {
            put(k * 2, self.accel_f[k] / 9.80665 * lsb_per_g);
            put(8 + k * 2, self.gyro_f[k].to_degrees() * lsb_per_dps);
        }
        put(6, (self.temperature - 36.53) * 340.0);
        out
    }

    fn read_reg(&self, r: u8) -> u8 {
        match r {
            0x3B..=0x48 => self.latched[(r - ACCEL_XOUT_H) as usize],
            _ => self.regs[(r & 0x7F) as usize],
        }
    }

    pub fn i2c_start(&mut self) {
        self.expect_pointer = true;
        self.latched = self.output_registers();
    }

    pub fn i2c_write(&mut self, b: u8) -> bool {
        if !self.powered {
            return false;
        }
        if self.expect_pointer {
            self.pointer = b & 0x7F;
            self.expect_pointer = false;
        } else {
            let r = self.pointer as usize;
            match self.pointer {
                WHO_AM_I | 0x3B..=0x48 => {}
                PWR_MGMT_1 if b & 0x80 != 0 => {
                    // DEVICE_RESET
                    let p = self.powered;
                    *self = Self::new(self.address);
                    self.powered = p;
                }
                SMPLRT_DIV | CONFIG | GYRO_CONFIG | ACCEL_CONFIG | PWR_MGMT_1 => self.regs[r] = b,
                _ => self.regs[r] = b,
            }
            self.pointer = (self.pointer + 1) & 0x7F;
        }
        true
    }

    pub fn i2c_read(&mut self) -> u8 {
        let v = self.read_reg(self.pointer);
        self.pointer = (self.pointer + 1) & 0x7F;
        self.reads += 1;
        v
    }
}

pub type Mpu6050Handle = Arc<Mutex<Mpu6050>>;

/// Adapter registering a shared MPU-6050 on a bus.
pub struct SharedMpu6050(pub Mpu6050Handle);

impl I2cSlave for SharedMpu6050 {
    fn address(&self) -> u8 {
        self.0.lock().map(|d| d.address).unwrap_or(0x68)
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
    fn read(&mut self) -> u8 {
        self.0.lock().map(|mut d| d.i2c_read()).unwrap_or(0xFF)
    }
    fn as_any(&self) -> &dyn Any {
        self
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn registers() {
        let mut m = Mpu6050::new(0x68);
        m.set_powered(true);
        m.i2c_start();
        m.i2c_write(WHO_AM_I);
        m.i2c_start();
        assert_eq!(m.i2c_read(), 0x68);
        // Wake up, ±500 °/s, read 1 g on Z.
        m.i2c_start();
        m.i2c_write(PWR_MGMT_1);
        m.i2c_write(0x00);
        m.i2c_start();
        m.i2c_write(GYRO_CONFIG);
        m.i2c_write(0x08);
        for _ in 0..200 {
            m.set_motion([0.0, 0.0, 9.80665], [0.0, 0.0, 1.0f64.to_radians() * 100.0], 1e-3);
        }
        m.i2c_start();
        m.i2c_write(ACCEL_XOUT_H);
        m.i2c_start();
        let b: Vec<u8> = (0..14).map(|_| m.i2c_read()).collect();
        let az = i16::from_be_bytes([b[4], b[5]]);
        let gz = i16::from_be_bytes([b[12], b[13]]);
        assert!((az - 16384).abs() < 50, "az {az}");
        assert!((gz as f64 - 6550.0).abs() < 60.0, "gz {gz}");
    }
}
