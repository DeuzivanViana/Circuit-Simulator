//! Mixed-signal bridge between a digital model (MCU emulator, logic IC) and the analog
//! solver.
//!
//! A [`DigitalIoBank`] represents the I/O structure of a CMOS chip: every pin has
//! push-pull output drivers with realistic on-resistance, an optional pull-up, input
//! leakage and ESD clamp diodes to both rails; the chip also draws supply current.
//! The digital side changes pin modes between analog steps and reads back voltages.

use super::junction::{pnjlim, safe_exp, vcrit};
use crate::circuit::NodeId;
use crate::device::{Device, DeviceReport};
use crate::impl_any;
use crate::simulator::Solution;
use crate::stamp::{AcceptInfo, Stamper};
use crate::{thermal_voltage, NOMINAL_TEMP_K};

/// Electrical configuration of one pin, as decided by the digital model.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, serde::Serialize, serde::Deserialize)]
pub enum PinDrive {
    /// High impedance input.
    #[default]
    Input,
    /// Input with the internal pull-up enabled.
    InputPullUp,
    OutputHigh,
    OutputLow,
    /// Open drain output pulling low (I²C style); high-Z when released.
    OpenDrainLow,
}

/// Electrical parameters of a chip's I/O structure.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct IoElectrical {
    pub r_out_high: f64,
    pub r_out_low: f64,
    pub r_pullup: f64,
    pub r_input_leak: f64,
    /// Supply current when running (A).
    pub supply_current: f64,
    pub clamp_is: f64,
}

impl IoElectrical {
    /// ATmega328P / ATtiny85 at 5 V (datasheet VOH/VOL curves ≈ 25 Ω, pull-up 20-50 kΩ).
    pub fn avr_5v() -> Self {
        Self { r_out_high: 25.0, r_out_low: 22.0, r_pullup: 35e3, r_input_leak: 1e9, supply_current: 9e-3, clamp_is: 1e-15 }
    }
    /// ESP32 class 3.3 V I/O (weaker drivers, ~40 Ω, 45 kΩ pull-ups).
    pub fn esp32() -> Self {
        Self { r_out_high: 40.0, r_out_low: 35.0, r_pullup: 45e3, r_input_leak: 1e9, supply_current: 45e-3, clamp_is: 1e-15 }
    }
}

/// Pin bank device. Terminals: VCC, GND, pin0, pin1, ...
#[derive(Debug, Clone)]
pub struct DigitalIoBank {
    pub name: String,
    nodes: Vec<NodeId>,
    pub drives: Vec<PinDrive>,
    pub electrical: IoElectrical,
    /// Scale of the supply current (1.0 = active, ~0.01 = sleep, 0 = held in reset).
    pub activity: f64,
    vt: f64,
    clamp_last: Vec<(f64, f64)>,
}

impl DigitalIoBank {
    pub fn new(name: impl Into<String>, vcc: NodeId, gnd: NodeId, pins: &[NodeId], electrical: IoElectrical) -> Self {
        let mut nodes = vec![vcc, gnd];
        nodes.extend_from_slice(pins);
        Self {
            name: name.into(),
            nodes,
            drives: vec![PinDrive::Input; pins.len()],
            electrical,
            activity: 1.0,
            vt: thermal_voltage(NOMINAL_TEMP_K),
            clamp_last: vec![(0.0, 0.0); pins.len()],
        }
    }

    pub fn pin_count(&self) -> usize {
        self.drives.len()
    }

    pub fn pin_node(&self, pin: usize) -> NodeId {
        self.nodes[2 + pin]
    }

    /// Change one pin; returns true if it actually changed.
    pub fn set_drive(&mut self, pin: usize, drive: PinDrive) -> bool {
        if self.drives[pin] != drive {
            self.drives[pin] = drive;
            true
        } else {
            false
        }
    }

    fn clamp(&self, v: f64) -> (f64, f64) {
        let (e, de) = safe_exp(v / self.vt);
        (self.electrical.clamp_is * (e - 1.0), self.electrical.clamp_is * de / self.vt)
    }

    fn pin_current(&self, pin: usize, vpin: f64, vcc: f64, vgnd: f64) -> f64 {
        let e = &self.electrical;
        let mut i = (vpin - vgnd) / e.r_input_leak;
        match self.drives[pin] {
            PinDrive::Input => {}
            PinDrive::InputPullUp => i += (vpin - vcc) / e.r_pullup,
            PinDrive::OutputHigh => i += (vpin - vcc) / e.r_out_high,
            PinDrive::OutputLow | PinDrive::OpenDrainLow => i += (vpin - vgnd) / e.r_out_low,
        }
        i + self.clamp(vpin - vcc).0 - self.clamp(vgnd - vpin).0
    }
}

impl Device for DigitalIoBank {
    fn name(&self) -> &str {
        &self.name
    }
    fn terminals(&self) -> &[NodeId] {
        &self.nodes
    }
    fn is_nonlinear(&self) -> bool {
        true
    }
    fn stamp(&mut self, s: &mut Stamper) {
        let vcc = self.nodes[0];
        let gnd = self.nodes[1];
        let e = self.electrical.clone();
        let nvt = self.vt;
        let vc = vcrit(nvt, e.clamp_is);
        for pin in 0..self.drives.len() {
            let node = self.nodes[2 + pin];
            s.conductance(node, gnd, 1.0 / e.r_input_leak);
            match self.drives[pin] {
                PinDrive::Input => {}
                PinDrive::InputPullUp => s.conductance(node, vcc, 1.0 / e.r_pullup),
                PinDrive::OutputHigh => s.conductance(node, vcc, 1.0 / e.r_out_high),
                PinDrive::OutputLow | PinDrive::OpenDrainLow => s.conductance(node, gnd, 1.0 / e.r_out_low),
            }
            // ESD clamp diodes: pin -> VCC and GND -> pin.
            let (last_hi, last_lo) = self.clamp_last[pin];
            let vhi_raw = s.v(node) - s.v(vcc);
            let vlo_raw = s.v(gnd) - s.v(node);
            let (mut vhi, mut vlo) = (vhi_raw, vlo_raw);
            if s.iteration > 0 || !s.is_dc() {
                vhi = pnjlim(vhi, last_hi, nvt, vc);
                vlo = pnjlim(vlo, last_lo, nvt, vc);
                if (vhi - vhi_raw).abs() > 1e-6 || (vlo - vlo_raw).abs() > 1e-6 {
                    s.flag_state_change();
                }
            }
            self.clamp_last[pin] = (vhi, vlo);
            let (ih, gh) = self.clamp(vhi);
            s.nonlinear_current(node, vcc, vhi, ih, gh + s.gmin);
            let (il, gl) = self.clamp(vlo);
            s.nonlinear_current(gnd, node, vlo, il, gl + s.gmin);
        }
        // Supply current.
        let v = s.v(vcc) - s.v(gnd);
        let t = (v / 0.6).tanh();
        let i = e.supply_current * self.activity;
        s.nonlinear_current(vcc, gnd, v, i * t, i * (1.0 - t * t) / 0.6 + 1e-12);
    }
    fn accept(&mut self, info: &AcceptInfo) {
        let vcc = info.v(self.nodes[0]);
        let gnd = info.v(self.nodes[1]);
        for pin in 0..self.drives.len() {
            let v = info.v(self.nodes[2 + pin]);
            self.clamp_last[pin] = (v - vcc, gnd - v);
        }
    }
    fn reset(&mut self) {
        self.clamp_last.iter_mut().for_each(|c| *c = (0.0, 0.0));
    }
    fn report(&self, sol: &Solution) -> DeviceReport {
        let vcc = sol.voltage(self.nodes[0]);
        let vgnd = sol.voltage(self.nodes[1]);
        let mut currents = vec![0.0, 0.0];
        let mut sum_pins = 0.0;
        let mut into_vcc = self.electrical.supply_current * self.activity * ((vcc - vgnd) / 0.6).tanh();
        for pin in 0..self.drives.len() {
            let vp = sol.voltage(self.nodes[2 + pin]);
            let i = self.pin_current(pin, vp, vcc, vgnd);
            currents.push(i);
            sum_pins += i;
            // Current sourced by a high output comes from VCC.
            if i < 0.0 {
                into_vcc += -i;
            }
        }
        currents[0] = into_vcc;
        currents[1] = -(into_vcc + sum_pins);
        crate::device::report_from_currents(sol, &self.nodes, currents)
    }
    impl_any!();
}
