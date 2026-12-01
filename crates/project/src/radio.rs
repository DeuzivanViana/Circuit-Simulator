//! Radio links between modules: 433 MHz ASK pairs and the RC (PPM) receiver.
//!
//! The RF path itself is not solved as an electromagnetic field: a transmitter keys a
//! carrier on its frequency, and every powered receiver tuned to it demodulates that
//! carrier into its output stage, with the bandwidth limit and AGC noise of a real
//! superregenerative receiver. The electrical sides (supply, data input, output driver)
//! are ordinary circuit devices.

use cs_engine::devices::{DigitalIoBank, PinDrive};
use cs_engine::{DeviceId, NodeId, Simulator};

use crate::model::Id;

/// Shortest pulse the receiver passes (≈ 10 kbit/s data rate limit).
const RX_MIN_PULSE: f64 = 40e-6;
/// AGC recovery: after this long without carrier the gain is high enough for noise.
const AGC_TIME: f64 = 6e-3;
/// Mean interval between noise transitions.
const NOISE_MEAN: f64 = 180e-6;

pub struct RfTx {
    pub part: Id,
    pub data: NodeId,
    pub vcc: NodeId,
    pub gnd: NodeId,
    pub mhz: f64,
    pub keyed: bool,
    pub packets_on: f64,
}

pub struct RfRx {
    pub part: Id,
    pub bank: DeviceId,
    pub vcc: NodeId,
    pub gnd: NodeId,
    pub mhz: f64,
    pub noise: bool,
    out: bool,
    applied: PinDrive,
    pending_since: Option<f64>,
    last_carrier: f64,
    noise_level: bool,
    next_noise: f64,
    rng: u64,
    pub carrier: bool,
}

impl RfRx {
    pub fn new(part: Id, bank: DeviceId, vcc: NodeId, gnd: NodeId, mhz: f64, noise: bool) -> Self {
        Self { part, bank, vcc, gnd, mhz, noise, out: false, applied: PinDrive::Input, pending_since: None, last_carrier: -1.0, noise_level: false, next_noise: 0.0, rng: 0x9E37_79B9_7F4A_7C15 ^ u64::from(part), carrier: false }
    }

    fn random(&mut self) -> f64 {
        // xorshift64*
        self.rng ^= self.rng >> 12;
        self.rng ^= self.rng << 25;
        self.rng ^= self.rng >> 27;
        (self.rng.wrapping_mul(0x2545_F491_4F6C_DD1D) >> 11) as f64 / (1u64 << 53) as f64
    }
}

/// Update every link at time `now` (called after each analog step).
/// Returns true when a receiver output changed.
pub fn update(sim: &mut Simulator, txs: &mut [RfTx], rxs: &mut [RfRx], now: f64) -> bool {
    let mut changed = false;
    for t in txs.iter_mut() {
        let vs = sim.voltage(t.vcc) - sim.voltage(t.gnd);
        let vd = sim.voltage(t.data) - sim.voltage(t.gnd);
        let keyed = vs > 2.5 && vd > 1.2;
        if keyed && !t.keyed {
            t.packets_on += 1.0;
        }
        t.keyed = keyed;
    }
    for r in rxs.iter_mut() {
        let powered = sim.voltage(r.vcc) - sim.voltage(r.gnd) > 3.0;
        let carrier = txs.iter().any(|t| t.keyed && (t.mhz - r.mhz).abs() < 1.0);
        r.carrier = carrier;
        if carrier {
            r.last_carrier = now;
        }
        let input = if carrier {
            true
        } else if r.noise && now - r.last_carrier > AGC_TIME {
            if now >= r.next_noise {
                r.noise_level = !r.noise_level;
                let u = r.random().max(1e-9);
                r.next_noise = now + RX_MIN_PULSE + (-u.ln()) * NOISE_MEAN;
            }
            r.noise_level
        } else {
            false
        };
        // Bandwidth: the output only follows levels that last at least RX_MIN_PULSE.
        if input != r.out {
            match r.pending_since {
                None => r.pending_since = Some(now),
                Some(s) if now - s >= RX_MIN_PULSE * 0.5 => {
                    r.out = input;
                    r.pending_since = None;
                }
                _ => {}
            }
        } else {
            r.pending_since = None;
        }
        let drive = if !powered {
            PinDrive::Input
        } else if r.out {
            PinDrive::OutputHigh
        } else {
            PinDrive::OutputLow
        };
        if drive != r.applied {
            if let Some(b) = sim.device_mut::<DigitalIoBank>(r.bank) {
                b.set_drive(0, drive);
            }
            r.applied = drive;
            changed = true;
        }
    }
    changed
}

/// Stick positions of the RC transmitter, each -1..1 (throttle 0..1).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Sticks {
    pub throttle: f64,
    pub roll: f64,
    pub pitch: f64,
    pub yaw: f64,
    /// Arm switch (channel 5).
    pub arm: bool,
    /// Flight mode switch (channel 6): false = angle (self-levelling), true = acro.
    pub acro: bool,
}

impl Sticks {
    /// Channel pulse widths (µs), AETR order + AUX1/AUX2, 8 channels.
    pub fn channels(&self) -> [f64; 8] {
        let c = |v: f64| 1500.0 + 500.0 * v.clamp(-1.0, 1.0);
        [
            c(self.roll),
            c(self.pitch),
            1000.0 + 1000.0 * self.throttle.clamp(0.0, 1.0),
            c(self.yaw),
            if self.arm { 2000.0 } else { 1000.0 },
            if self.acro { 2000.0 } else { 1000.0 },
            1500.0,
            1500.0,
        ]
    }
}

/// PPM sum generator: each channel starts with a 300 µs low separator; the line is high
/// for the rest of the channel time; a long sync gap closes the 22.5 ms frame.
pub struct RcRx {
    pub part: Id,
    pub bank: DeviceId,
    pub vcc: NodeId,
    pub gnd: NodeId,
    frame_start: f64,
    /// Edge times (relative to the frame start) and the level after each edge.
    edges: Vec<(f64, bool)>,
    next: usize,
    applied: PinDrive,
    pub sticks: Sticks,
    pending: Sticks,
}

const PPM_FRAME: f64 = 22.5e-3;
const PPM_SEP: f64 = 300e-6;

impl RcRx {
    pub fn new(part: Id, bank: DeviceId, vcc: NodeId, gnd: NodeId) -> Self {
        let mut r = Self { part, bank, vcc, gnd, frame_start: 0.0, edges: Vec::new(), next: 0, applied: PinDrive::Input, sticks: Sticks::default(), pending: Sticks::default() };
        r.build_frame();
        r
    }

    pub fn set_sticks(&mut self, s: Sticks) {
        self.pending = s;
    }

    fn build_frame(&mut self) {
        self.sticks = self.pending;
        self.edges.clear();
        let mut t = 0.0;
        for w in self.sticks.channels() {
            self.edges.push((t, false));
            self.edges.push((t + PPM_SEP, true));
            t += w * 1e-6;
        }
        // Final separator, then high until the next frame.
        self.edges.push((t, false));
        self.edges.push((t + PPM_SEP, true));
        self.next = 0;
    }

    /// Time of the next edge (the caller makes the analog solver stop there).
    pub fn next_edge(&self) -> f64 {
        match self.edges.get(self.next) {
            Some((t, _)) => self.frame_start + t,
            None => self.frame_start + PPM_FRAME,
        }
    }

    /// Returns true when the output level changed.
    pub fn update(&mut self, sim: &mut Simulator, now: f64) -> bool {
        let powered = sim.voltage(self.vcc) - sim.voltage(self.gnd) > 3.0;
        loop {
            if self.next >= self.edges.len() {
                if now + 1e-9 >= self.frame_start + PPM_FRAME {
                    self.frame_start += PPM_FRAME;
                    if now - self.frame_start > PPM_FRAME {
                        self.frame_start = now;
                    }
                    self.build_frame();
                    continue;
                }
                break;
            }
            if now + 1e-9 >= self.frame_start + self.edges[self.next].0 {
                self.next += 1;
            } else {
                break;
            }
        }
        let level = if self.next == 0 { true } else { self.edges[self.next - 1].1 };
        let drive = if !powered {
            PinDrive::Input
        } else if level {
            PinDrive::OutputHigh
        } else {
            PinDrive::OutputLow
        };
        if drive != self.applied {
            if let Some(b) = sim.device_mut::<DigitalIoBank>(self.bank) {
                b.set_drive(0, drive);
            }
            self.applied = drive;
            return true;
        }
        false
    }
}
