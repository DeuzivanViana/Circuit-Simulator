//! Electromechanical devices: brushed DC motor, hobby servo and ESC + brushless motor.
//!
//! Each device integrates its own rotor dynamics by default. When an external rigid-body
//! engine (Box3D) drives the mechanics, set `external_mechanics = true`, read the motor
//! torque after each step and write back the angular velocity.

use std::f64::consts::PI;

use crate::circuit::NodeId;
use crate::device::{report_from_currents, Device, DeviceReport};
use crate::impl_any;
use crate::simulator::Solution;
use crate::stamp::{AcceptInfo, Stamper};

/// Brushed DC motor parameters.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct DcMotorModel {
    /// Armature resistance (Ω).
    pub resistance: f64,
    /// Armature inductance (H).
    pub inductance: f64,
    /// Back-EMF / torque constant (V·s/rad = N·m/A).
    pub k: f64,
    /// Rotor inertia (kg·m²).
    pub inertia: f64,
    /// Viscous friction (N·m·s/rad).
    pub viscous: f64,
    /// Coulomb (static) friction torque (N·m).
    pub friction: f64,
}

impl DcMotorModel {
    /// Common "130" size toy motor (3-6 V).
    pub fn motor_130() -> Self {
        Self { resistance: 1.6, inductance: 150e-6, k: 0.0029, inertia: 1.5e-7, viscous: 1.5e-7, friction: 2.5e-4 }
    }
    /// N20 micro gear motor (6 V, motor side).
    pub fn n20() -> Self {
        Self { resistance: 18.0, inductance: 300e-6, k: 0.0024, inertia: 2e-8, viscous: 2e-8, friction: 5e-5 }
    }
}

/// Brushed DC motor. Terminals: +, -.
#[derive(Debug, Clone)]
pub struct DcMotor {
    pub name: String,
    nodes: [NodeId; 2],
    pub model: DcMotorModel,
    /// Additional load torque applied by the outside world (N·m).
    pub load_torque: f64,
    pub external_mechanics: bool,
    pub omega: f64,
    pub angle: f64,
    branch: usize,
    i_prev: f64,
    v_prev: f64,
}

impl DcMotor {
    pub fn new(name: impl Into<String>, a: NodeId, b: NodeId, model: DcMotorModel) -> Self {
        Self { name: name.into(), nodes: [a, b], model, load_torque: 0.0, external_mechanics: false, omega: 0.0, angle: 0.0, branch: 0, i_prev: 0.0, v_prev: 0.0 }
    }
    pub fn current(&self) -> f64 {
        self.i_prev
    }
    /// Electromagnetic torque at the last accepted step (N·m).
    pub fn torque(&self) -> f64 {
        self.model.k * self.i_prev
    }
    pub fn rpm(&self) -> f64 {
        self.omega * 60.0 / (2.0 * PI)
    }
}

impl Device for DcMotor {
    fn name(&self) -> &str {
        &self.name
    }
    fn terminals(&self) -> &[NodeId] {
        &self.nodes
    }
    fn branch_count(&self) -> usize {
        1
    }
    fn assign_indices(&mut self, _n: NodeId, b: usize) {
        self.branch = b;
    }
    fn is_reactive(&self) -> bool {
        true
    }
    fn stamp(&mut self, s: &mut Stamper) {
        use crate::stamp::{AnalysisMode, IntegrationMethod};
        let k = Some(s.branch_index(self.branch));
        let (a, b) = (s.node_row(self.nodes[0]), s.node_row(self.nodes[1]));
        s.add_matrix(a, k, 1.0);
        s.add_matrix(b, k, -1.0);
        s.add_matrix(k, a, 1.0);
        s.add_matrix(k, b, -1.0);
        let r = self.model.resistance;
        let emf = self.model.k * self.omega;
        let (req, rhs) = match s.mode {
            AnalysisMode::Dc { .. } => (0.0, 0.0),
            AnalysisMode::Transient { dt, method, .. } => match method {
                IntegrationMethod::BackwardEuler => {
                    let q = self.model.inductance / dt;
                    (q, -q * self.i_prev)
                }
                IntegrationMethod::Trapezoidal => {
                    let q = 2.0 * self.model.inductance / dt;
                    (q, -q * self.i_prev - (self.v_prev - r * self.i_prev - emf))
                }
            },
        };
        s.add_matrix(k, k, -(req + r));
        s.add_rhs(k, rhs + emf);
    }
    fn accept(&mut self, info: &AcceptInfo) {
        self.i_prev = info.branch_current(self.branch);
        self.v_prev = info.v(self.nodes[0]) - info.v(self.nodes[1]);
        if let Some(dt) = info.dt() {
            if !self.external_mechanics {
                let m = &self.model;
                let drive = m.k * self.i_prev - m.viscous * self.omega - self.load_torque;
                if self.omega.abs() < 1e-3 && drive.abs() <= m.friction {
                    // Static friction holds the rotor.
                    self.omega = 0.0;
                } else {
                    let dir = if self.omega.abs() > 1e-3 { self.omega.signum() } else { drive.signum() };
                    self.omega += (drive - m.friction * dir) / m.inertia * dt;
                }
            }
            self.angle = (self.angle + self.omega * dt) % (2.0 * PI);
        }
    }
    fn reset(&mut self) {
        self.i_prev = 0.0;
        self.v_prev = 0.0;
        self.omega = 0.0;
    }
    fn report(&self, sol: &Solution) -> DeviceReport {
        let i = sol.branch_current(self.branch);
        let mut r = report_from_currents(sol, &self.nodes, vec![i, -i]);
        r.extra.push(("rpm", self.rpm()));
        r.extra.push(("torque", self.torque()));
        r
    }
    impl_any!();
}

/// Measures servo-style pulse widths on a signal pin from accepted solutions.
#[derive(Debug, Clone, Default)]
pub struct PulseMeter {
    high: bool,
    rise_time: f64,
    /// Last measured high pulse width (s).
    pub last_width: Option<f64>,
    /// Time of the last completed pulse.
    pub last_pulse_time: f64,
}

impl PulseMeter {
    pub fn update(&mut self, level_volts: f64, threshold: f64, time: f64) {
        let hyst = 0.1;
        if !self.high && level_volts > threshold + hyst {
            self.high = true;
            self.rise_time = time;
        } else if self.high && level_volts < threshold - hyst {
            self.high = false;
            let w = time - self.rise_time;
            if (100e-6..=3e-3).contains(&w) {
                self.last_width = Some(w);
                self.last_pulse_time = time;
            }
        }
    }
    /// True if no valid pulse was seen recently (signal lost).
    pub fn timed_out(&self, time: f64) -> bool {
        self.last_width.is_none() || time - self.last_pulse_time > 0.1
    }
}

/// Hobby servo (SG90 / MG996R). Terminals: signal, V+, GND.
#[derive(Debug, Clone)]
pub struct Servo {
    pub name: String,
    nodes: [NodeId; 3],
    /// Pulse width for 0° and 180° (s).
    pub min_pulse: f64,
    pub max_pulse: f64,
    /// Speed at nominal voltage (deg/s).
    pub speed_dps: f64,
    pub nominal_voltage: f64,
    pub idle_current: f64,
    pub moving_current: f64,
    pub signal_resistance: f64,
    pub angle_deg: f64,
    pub target_deg: f64,
    /// Stall torque at nominal voltage (N·m).
    pub stall_torque: f64,
    /// When true the horn angle is integrated by an external rigid-body solver which
    /// writes it back with [`Servo::set_mechanics`].
    pub external_mechanics: bool,
    meter: PulseMeter,
    moving: bool,
}

impl Servo {
    pub fn sg90(name: impl Into<String>, signal: NodeId, vcc: NodeId, gnd: NodeId) -> Self {
        Self {
            name: name.into(),
            nodes: [signal, vcc, gnd],
            min_pulse: 544e-6,
            max_pulse: 2400e-6,
            speed_dps: 600.0,
            nominal_voltage: 4.8,
            idle_current: 6e-3,
            moving_current: 220e-3,
            signal_resistance: 47e3,
            angle_deg: 90.0,
            target_deg: 90.0,
            stall_torque: 0.18,
            external_mechanics: false,
            meter: PulseMeter::default(),
            moving: false,
        }
    }
    pub fn mg996r(name: impl Into<String>, signal: NodeId, vcc: NodeId, gnd: NodeId) -> Self {
        let mut s = Self::sg90(name, signal, vcc, gnd);
        s.speed_dps = 315.0;
        s.idle_current = 10e-3;
        s.moving_current = 500e-3;
        s.stall_torque = 0.94;
        s
    }
    /// Write back the horn state computed by an external mechanics solver.
    pub fn set_mechanics(&mut self, angle_deg: f64, moving: bool) {
        self.angle_deg = angle_deg;
        self.moving = moving;
    }
    pub fn is_moving(&self) -> bool {
        self.moving
    }
    fn supply_current(&self) -> f64 {
        if self.moving {
            self.moving_current
        } else {
            self.idle_current
        }
    }
}

impl Device for Servo {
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
        let [sig, vcc, gnd] = self.nodes;
        s.conductance(sig, gnd, 1.0 / self.signal_resistance);
        let v = s.v(vcc) - s.v(gnd);
        let t = (v / 0.6).tanh();
        let i = self.supply_current();
        s.nonlinear_current(vcc, gnd, v, i * t, i * (1.0 - t * t) / 0.6 + 1e-12);
    }
    fn accept(&mut self, info: &AcceptInfo) {
        let [sig, vcc, gnd] = self.nodes;
        let time = info.time();
        let vsup = info.v(vcc) - info.v(gnd);
        self.meter.update(info.v(sig) - info.v(gnd), 1.4, time);
        if let Some(w) = self.meter.last_width {
            if !self.meter.timed_out(time) {
                let frac = ((w - self.min_pulse) / (self.max_pulse - self.min_pulse)).clamp(0.0, 1.0);
                self.target_deg = frac * 180.0;
            }
        }
        if self.external_mechanics {
            return;
        }
        if let Some(dt) = info.dt() {
            let powered = vsup > 3.0;
            let err = self.target_deg - self.angle_deg;
            self.moving = powered && err.abs() > 1.0;
            if self.moving {
                let speed = self.speed_dps * (vsup / self.nominal_voltage).min(1.5);
                let step = (speed * dt).min(err.abs());
                self.angle_deg += step * err.signum();
            }
        }
    }
    fn reset(&mut self) {
        self.meter = PulseMeter::default();
        self.moving = false;
    }
    fn is_settled(&self) -> bool {
        !self.moving || self.external_mechanics
    }
    fn report(&self, sol: &Solution) -> DeviceReport {
        let [sig, vcc, gnd] = self.nodes;
        let isig = (sol.voltage(sig) - sol.voltage(gnd)) / self.signal_resistance;
        let isup = self.supply_current() * ((sol.voltage(vcc) - sol.voltage(gnd)) / 0.6).tanh();
        let mut r = report_from_currents(sol, &self.nodes, vec![isig, isup, -isig - isup]);
        r.extra.push(("angle", self.angle_deg));
        r
    }
    impl_any!();
}

/// Brushless motor + propeller parameters (driven through an ESC).
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct BldcModel {
    /// Velocity constant (rpm/V).
    pub kv: f64,
    /// Phase-to-phase winding resistance (Ω).
    pub resistance: f64,
    /// No-load current (A).
    pub no_load_current: f64,
    /// Rotor + propeller inertia (kg·m²).
    pub inertia: f64,
    /// Propeller thrust coefficient: thrust = ct·ω² (N).
    pub thrust_coeff: f64,
    /// Propeller torque coefficient: drag torque = cq·ω² (N·m).
    pub torque_coeff: f64,
}

impl BldcModel {
    /// 2204 2300 KV quad motor with a 5045 propeller.
    pub fn quad_2204_2300kv_5045() -> Self {
        Self { kv: 2300.0, resistance: 0.1, no_load_current: 0.5, inertia: 1.2e-5, thrust_coeff: 1.35e-6, torque_coeff: 1.37e-8 }
    }
    /// 2207 1750 KV with 5" tri-blade.
    pub fn quad_2207_1750kv() -> Self {
        Self { kv: 1750.0, resistance: 0.06, no_load_current: 1.1, inertia: 1.6e-5, thrust_coeff: 2.1e-6, torque_coeff: 2.4e-8 }
    }
    /// 1104 7500 KV with 2" prop (tiny whoop / toothpick class).
    pub fn micro_1104_7500kv() -> Self {
        Self { kv: 7500.0, resistance: 0.28, no_load_current: 0.3, inertia: 4e-7, thrust_coeff: 4.5e-8, torque_coeff: 3.6e-10 }
    }
    pub fn ke(&self) -> f64 {
        60.0 / (2.0 * PI * self.kv)
    }
}

/// ESC with attached brushless motor. Terminals: BAT+, BAT-, SIGNAL.
///
/// The three phase commutation is averaged (an ESC switches at 24-48 kHz, which would
/// waste CPU for no visible difference on the DC side). The battery sees the correct
/// average current for the requested throttle, back-EMF and propeller load.
#[derive(Debug, Clone)]
pub struct EscMotor {
    pub name: String,
    nodes: [NodeId; 3],
    pub motor: Option<BldcModel>,
    pub external_mechanics: bool,
    pub omega: f64,
    pub angle: f64,
    pub throttle: f64,
    pub armed: bool,
    pub idle_current: f64,
    meter: PulseMeter,
    motor_current: f64,
}

impl EscMotor {
    pub fn new(name: impl Into<String>, bat_p: NodeId, bat_n: NodeId, signal: NodeId, motor: Option<BldcModel>) -> Self {
        Self { name: name.into(), nodes: [bat_p, bat_n, signal], motor, external_mechanics: false, omega: 0.0, angle: 0.0, throttle: 0.0, armed: false, idle_current: 0.03, meter: PulseMeter::default(), motor_current: 0.0 }
    }

    /// Battery current and its derivative w.r.t. battery voltage.
    fn battery_current(&self, vbat: f64) -> (f64, f64, f64) {
        let Some(m) = &self.motor else { return (0.0, 0.0, 0.0) };
        if !self.armed || self.throttle <= 0.0 || vbat <= 0.0 {
            return (0.0, 0.0, 0.0);
        }
        let d = self.throttle;
        let emf = m.ke() * self.omega;
        let im = (d * vbat - emf) / m.resistance;
        if im <= 0.0 {
            return (0.0, 0.0, 0.0);
        }
        (d * im, d * d / m.resistance, im)
    }

    pub fn thrust(&self) -> f64 {
        self.motor.as_ref().map_or(0.0, |m| m.thrust_coeff * self.omega * self.omega)
    }
    pub fn rpm(&self) -> f64 {
        self.omega * 60.0 / (2.0 * PI)
    }
    pub fn motor_current(&self) -> f64 {
        self.motor_current
    }
    /// Electromagnetic torque (N·m).
    pub fn torque(&self) -> f64 {
        self.motor.as_ref().map_or(0.0, |m| m.ke() * (self.motor_current - m.no_load_current).max(0.0))
    }
}

impl Device for EscMotor {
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
        let [bp, bn, sig] = self.nodes;
        s.conductance(sig, bn, 1.0 / 10e3);
        let v = s.v(bp) - s.v(bn);
        let (i, g, _) = self.battery_current(v);
        let t = (v / 0.6).tanh();
        let iidle = self.idle_current * t;
        let gidle = self.idle_current * (1.0 - t * t) / 0.6;
        s.nonlinear_current(bp, bn, v, i + iidle, g + gidle + 1e-12);
    }
    fn accept(&mut self, info: &AcceptInfo) {
        let [bp, bn, sig] = self.nodes;
        let time = info.time();
        let vbat = info.v(bp) - info.v(bn);
        self.meter.update(info.v(sig) - info.v(bn), 1.4, time);
        let powered = vbat > 5.0;
        if !powered {
            self.armed = false;
            self.throttle = 0.0;
        } else if self.meter.timed_out(time) {
            self.throttle = 0.0;
        } else if let Some(w) = self.meter.last_width {
            let t = ((w - 1.0e-3) / 1.0e-3).clamp(0.0, 1.0);
            if !self.armed && t < 0.05 {
                self.armed = true;
            }
            self.throttle = if self.armed { t } else { 0.0 };
        }
        let (_, _, im) = self.battery_current(vbat);
        self.motor_current = im;
        if let (Some(dt), Some(m)) = (info.dt(), self.motor.clone()) {
            if !self.external_mechanics {
                let torque = m.ke() * (im - m.no_load_current).max(0.0) * f64::from(u8::from(im > 0.0));
                let drag = m.torque_coeff * self.omega * self.omega + 1e-6 * self.omega;
                self.omega = (self.omega + (torque - drag) / m.inertia * dt).max(0.0);
            }
            self.angle = (self.angle + self.omega * dt) % (2.0 * PI);
        }
    }
    fn is_settled(&self) -> bool {
        self.throttle == 0.0 && (self.omega == 0.0 || self.external_mechanics)
    }
    fn reset(&mut self) {
        self.omega = 0.0;
        self.throttle = 0.0;
        self.armed = false;
        self.meter = PulseMeter::default();
        self.motor_current = 0.0;
    }
    fn report(&self, sol: &Solution) -> DeviceReport {
        let [bp, bn, sig] = self.nodes;
        let v = sol.voltage(bp) - sol.voltage(bn);
        let (i, _, _) = self.battery_current(v);
        let i = i + self.idle_current * (v / 0.6).tanh();
        let isig = (sol.voltage(sig) - sol.voltage(bn)) / 10e3;
        let mut r = report_from_currents(sol, &self.nodes, vec![i, -i - isig, isig]);
        r.extra.push(("rpm", self.rpm()));
        r.extra.push(("thrust_n", self.thrust()));
        r.extra.push(("throttle", self.throttle));
        r
    }
    impl_any!();
}
