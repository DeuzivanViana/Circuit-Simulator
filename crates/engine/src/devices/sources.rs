//! Independent sources, batteries, bench supplies and loads.

use crate::circuit::NodeId;
use crate::device::{report_from_currents, Device, DeviceReport};
use crate::impl_any;
use crate::simulator::Solution;
use crate::stamp::{AcceptInfo, Stamper};

/// Time dependent value of an independent source (SPICE syntax equivalents).
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum Waveform {
    Dc(f64),
    /// PULSE(v1 v2 delay rise fall width period)
    Pulse { v1: f64, v2: f64, delay: f64, rise: f64, fall: f64, width: f64, period: f64 },
    /// SIN(offset amplitude freq delay damping)
    Sine { offset: f64, amplitude: f64, freq: f64, delay: f64, damping: f64 },
    /// Piece-wise linear (time, value) pairs.
    Pwl(Vec<(f64, f64)>),
}

impl Waveform {
    pub fn value(&self, t: f64) -> f64 {
        match self {
            Waveform::Dc(v) => *v,
            Waveform::Pulse { v1, v2, delay, rise, fall, width, period } => {
                if t < *delay {
                    return *v1;
                }
                let mut tt = t - delay;
                if *period > 0.0 {
                    tt %= period;
                }
                let rise = rise.max(1e-12);
                let fall = fall.max(1e-12);
                if tt < rise {
                    v1 + (v2 - v1) * tt / rise
                } else if tt < rise + width {
                    *v2
                } else if tt < rise + width + fall {
                    v2 + (v1 - v2) * (tt - rise - width) / fall
                } else {
                    *v1
                }
            }
            Waveform::Sine { offset, amplitude, freq, delay, damping } => {
                if t < *delay {
                    *offset
                } else {
                    let tt = t - delay;
                    offset + amplitude * (-tt * damping).exp() * (2.0 * std::f64::consts::PI * freq * tt).sin()
                }
            }
            Waveform::Pwl(points) => {
                if points.is_empty() {
                    return 0.0;
                }
                if t <= points[0].0 {
                    return points[0].1;
                }
                for w in points.windows(2) {
                    let (t0, v0) = w[0];
                    let (t1, v1) = w[1];
                    if t <= t1 {
                        return if t1 > t0 { v0 + (v1 - v0) * (t - t0) / (t1 - t0) } else { v1 };
                    }
                }
                points.last().unwrap().1
            }
        }
    }

    pub fn dc_value(&self) -> f64 {
        self.value(0.0)
    }

    pub fn is_constant(&self) -> bool {
        matches!(self, Waveform::Dc(_))
    }

    /// Next corner of the waveform after `t`.
    pub fn next_breakpoint(&self, t: f64) -> Option<f64> {
        match self {
            Waveform::Pulse { delay, rise, fall, width, period, .. } => {
                let corners = [0.0, rise.max(1e-12), rise.max(1e-12) + width, rise.max(1e-12) + width + fall.max(1e-12)];
                if t < *delay {
                    return Some(*delay);
                }
                let tt = t - delay;
                let (cycle_start, local) = if *period > 0.0 {
                    let n = (tt / period).floor();
                    (n * period, tt - n * period)
                } else {
                    (0.0, tt)
                };
                for c in corners {
                    if c > local + 1e-15 {
                        return Some(delay + cycle_start + c);
                    }
                }
                if *period > 0.0 {
                    Some(delay + cycle_start + period)
                } else {
                    None
                }
            }
            Waveform::Pwl(points) => points.iter().map(|p| p.0).find(|pt| *pt > t + 1e-15),
            _ => None,
        }
    }
}

/// Independent voltage source with optional internal (series) resistance.
#[derive(Debug, Clone)]
pub struct VoltageSource {
    pub name: String,
    nodes: [NodeId; 2],
    pub waveform: Waveform,
    /// Series resistance (Ω). Batteries use this for their internal resistance.
    pub internal_resistance: f64,
    pub enabled: bool,
    branch: usize,
    internal: NodeId,
}

impl VoltageSource {
    pub fn new(name: impl Into<String>, p: NodeId, n: NodeId, waveform: Waveform) -> Self {
        Self { name: name.into(), nodes: [p, n], waveform, internal_resistance: 0.0, enabled: true, branch: 0, internal: 0 }
    }
    pub fn dc(name: impl Into<String>, p: NodeId, n: NodeId, volts: f64) -> Self {
        Self::new(name, p, n, Waveform::Dc(volts))
    }
    pub fn with_internal_resistance(mut self, r: f64) -> Self {
        self.internal_resistance = r;
        self
    }
    fn source_node(&self) -> NodeId {
        if self.internal_resistance > 0.0 {
            self.internal
        } else {
            self.nodes[0]
        }
    }
    /// Current delivered out of the positive terminal into the circuit.
    pub fn output_current(&self, sol: &Solution) -> f64 {
        -sol.branch_current(self.branch)
    }
}

impl Device for VoltageSource {
    fn name(&self) -> &str {
        &self.name
    }
    fn terminals(&self) -> &[NodeId] {
        &self.nodes
    }
    fn branch_count(&self) -> usize {
        1
    }
    fn internal_node_count(&self) -> usize {
        usize::from(self.internal_resistance > 0.0)
    }
    fn assign_indices(&mut self, first_node: NodeId, first_branch: usize) {
        self.internal = first_node;
        self.branch = first_branch;
    }
    fn is_time_varying(&self) -> bool {
        !self.waveform.is_constant()
    }
    fn stamp(&mut self, s: &mut Stamper) {
        let v = if self.enabled { self.waveform.value(s.time()) * s.source_factor() } else { 0.0 };
        let sn = self.source_node();
        if self.internal_resistance > 0.0 {
            s.conductance(sn, self.nodes[0], 1.0 / self.internal_resistance);
        }
        if self.enabled {
            s.voltage_source(self.branch, sn, self.nodes[1], v);
        } else {
            // Disconnected: keep the branch unknown defined with i = 0.
            let k = Some(s.branch_index(self.branch));
            s.add_matrix(k, k, 1.0);
        }
    }
    fn next_breakpoint(&self, t: f64) -> Option<f64> {
        self.waveform.next_breakpoint(t)
    }
    fn report(&self, sol: &Solution) -> DeviceReport {
        let i = sol.branch_current(self.branch);
        report_from_currents(sol, &self.nodes, vec![i, -i])
    }
    impl_any!();
}

/// Independent current source: current flows from `from` through the source into `to`.
#[derive(Debug, Clone)]
pub struct CurrentSource {
    pub name: String,
    nodes: [NodeId; 2],
    pub waveform: Waveform,
}

impl CurrentSource {
    pub fn new(name: impl Into<String>, from: NodeId, to: NodeId, waveform: Waveform) -> Self {
        Self { name: name.into(), nodes: [from, to], waveform }
    }
}

impl Device for CurrentSource {
    fn name(&self) -> &str {
        &self.name
    }
    fn terminals(&self) -> &[NodeId] {
        &self.nodes
    }
    fn is_time_varying(&self) -> bool {
        !self.waveform.is_constant()
    }
    fn stamp(&mut self, s: &mut Stamper) {
        let i = self.waveform.value(s.time()) * s.source_factor();
        s.current(self.nodes[0], self.nodes[1], i);
    }
    fn next_breakpoint(&self, t: f64) -> Option<f64> {
        self.waveform.next_breakpoint(t)
    }
    fn report(&self, sol: &Solution) -> DeviceReport {
        let i = self.waveform.value(sol.time);
        report_from_currents(sol, &self.nodes, vec![i, -i])
    }
    impl_any!();
}

/// Laboratory bench power supply with constant-voltage / constant-current regulation.
/// When the load demands more than `current_limit`, the output becomes a current source
/// and the voltage collapses, exactly like a real CV/CC supply.
#[derive(Debug, Clone)]
pub struct BenchSupply {
    pub name: String,
    nodes: [NodeId; 2],
    pub voltage: f64,
    pub current_limit: f64,
    pub enabled: bool,
    /// Output resistance in CV mode (Ω).
    pub r_out: f64,
    cc_mode: bool,
}

impl BenchSupply {
    pub fn new(name: impl Into<String>, p: NodeId, n: NodeId, voltage: f64, current_limit: f64) -> Self {
        Self { name: name.into(), nodes: [p, n], voltage, current_limit, enabled: true, r_out: 0.005, cc_mode: false }
    }
    pub fn in_current_limit(&self) -> bool {
        self.cc_mode
    }
    fn output_current_at(&self, v_out: f64) -> f64 {
        if !self.enabled {
            return 0.0;
        }
        if self.cc_mode {
            self.current_limit
        } else {
            (self.voltage - v_out) / self.r_out
        }
    }
}

impl Device for BenchSupply {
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
        let (p, n) = (self.nodes[0], self.nodes[1]);
        if !self.enabled {
            s.conductance(p, n, 1e-9);
            return;
        }
        let v = s.v(p) - s.v(n);
        let vset = self.voltage * s.source_factor();
        // CV <-> CC hand-over with hysteresis to avoid chattering.
        let i_cv = (vset - v) / self.r_out;
        if !self.cc_mode && i_cv > self.current_limit * 1.0005 {
            self.cc_mode = true;
            s.flag_state_change();
        } else if self.cc_mode && v > vset {
            self.cc_mode = false;
            s.flag_state_change();
        }
        if self.cc_mode {
            // Current source with a tiny conductance for stability.
            s.conductance(p, n, 1e-6);
            s.current(n, p, self.current_limit * s.source_factor());
        } else {
            let g = 1.0 / self.r_out;
            s.conductance(p, n, g);
            s.current(n, p, vset * g);
        }
    }
    fn report(&self, sol: &Solution) -> DeviceReport {
        let v = sol.voltage(self.nodes[0]) - sol.voltage(self.nodes[1]);
        let i_out = if self.cc_mode && self.enabled { self.current_limit - v * 1e-6 } else { self.output_current_at(v) };
        let mut r = report_from_currents(sol, &self.nodes, vec![-i_out, i_out]);
        r.extra.push(("cc_mode", f64::from(u8::from(self.cc_mode))));
        r.extra.push(("output_current", i_out));
        r
    }
    impl_any!();
}

/// Smooth "constant current above a knee voltage" load, used to model the supply
/// current of ICs and modules (MCUs, OLED, radio modules...). `I = I_set·tanh(V/V_knee)`.
#[derive(Debug, Clone)]
pub struct SupplyLoad {
    pub name: String,
    nodes: [NodeId; 2],
    pub current: f64,
    pub knee: f64,
}

impl SupplyLoad {
    pub fn new(name: impl Into<String>, vcc: NodeId, gnd: NodeId, current: f64) -> Self {
        Self { name: name.into(), nodes: [vcc, gnd], current, knee: 0.6 }
    }
    fn eval(&self, v: f64) -> (f64, f64) {
        let x = v / self.knee;
        let t = x.tanh();
        (self.current * t, self.current * (1.0 - t * t) / self.knee)
    }
}

impl Device for SupplyLoad {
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
        let v = s.v(self.nodes[0]) - s.v(self.nodes[1]);
        let (i, g) = self.eval(v);
        s.nonlinear_current(self.nodes[0], self.nodes[1], v, i, g.max(1e-12));
    }
    fn accept(&mut self, _info: &AcceptInfo) {}
    fn report(&self, sol: &Solution) -> DeviceReport {
        let v = sol.voltage(self.nodes[0]) - sol.voltage(self.nodes[1]);
        let (i, _) = self.eval(v);
        report_from_currents(sol, &self.nodes, vec![i, -i])
    }
    impl_any!();
}
