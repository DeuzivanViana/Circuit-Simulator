//! Linear passive elements and user-operated switching elements.

use crate::circuit::NodeId;
use crate::device::{report_from_currents, Device, DeviceReport};
use crate::impl_any;
use crate::simulator::Solution;
use crate::stamp::{AcceptInfo, Stamper};

/// Ideal resistor.
#[derive(Debug, Clone)]
pub struct Resistor {
    pub name: String,
    nodes: [NodeId; 2],
    pub resistance: f64,
}

impl Resistor {
    pub fn new(name: impl Into<String>, a: NodeId, b: NodeId, resistance: f64) -> Self {
        Self { name: name.into(), nodes: [a, b], resistance: resistance.max(1e-9) }
    }
}

impl Device for Resistor {
    fn name(&self) -> &str {
        &self.name
    }
    fn terminals(&self) -> &[NodeId] {
        &self.nodes
    }
    fn stamp(&mut self, s: &mut Stamper) {
        s.conductance(self.nodes[0], self.nodes[1], 1.0 / self.resistance);
    }
    fn report(&self, sol: &Solution) -> DeviceReport {
        let i = (sol.voltage(self.nodes[0]) - sol.voltage(self.nodes[1])) / self.resistance;
        report_from_currents(sol, &self.nodes, vec![i, -i])
    }
    impl_any!();
}

/// Externally adjustable resistor (LDR, thermistor, slider). Resistance can be changed
/// between steps through `Simulator::device_mut`.
pub type VariableResistor = Resistor;

/// Capacitor with optional equivalent series resistance (ESR) and parallel leakage.
#[derive(Debug, Clone)]
pub struct Capacitor {
    pub name: String,
    nodes: [NodeId; 2],
    pub capacitance: f64,
    /// Equivalent series resistance (Ω); 0 = ideal.
    pub esr: f64,
    /// Leakage resistance (Ω); infinite when `None`.
    pub leakage: Option<f64>,
    /// Initial voltage at power-on.
    pub initial_voltage: f64,
    internal: NodeId,
    v_prev: f64,
    i_prev: f64,
}

impl Capacitor {
    pub fn new(name: impl Into<String>, a: NodeId, b: NodeId, capacitance: f64) -> Self {
        Self {
            name: name.into(),
            nodes: [a, b],
            capacitance,
            esr: 0.0,
            leakage: None,
            initial_voltage: 0.0,
            internal: 0,
            v_prev: 0.0,
            i_prev: 0.0,
        }
    }

    pub fn with_esr(mut self, esr: f64) -> Self {
        self.esr = esr;
        self
    }

    pub fn with_leakage(mut self, r: f64) -> Self {
        self.leakage = Some(r);
        self
    }

    /// Node at the "plate" side of the ESR.
    fn plate(&self) -> NodeId {
        if self.esr > 0.0 {
            self.internal
        } else {
            self.nodes[0]
        }
    }

    /// Voltage across the ideal capacitance at the last accepted step.
    pub fn voltage(&self) -> f64 {
        self.v_prev
    }
}

impl Device for Capacitor {
    fn name(&self) -> &str {
        &self.name
    }
    fn terminals(&self) -> &[NodeId] {
        &self.nodes
    }
    fn internal_node_count(&self) -> usize {
        usize::from(self.esr > 0.0)
    }
    fn assign_indices(&mut self, first: NodeId, _b: usize) {
        self.internal = first;
    }
    fn is_reactive(&self) -> bool {
        true
    }
    fn stamp(&mut self, s: &mut Stamper) {
        let p = self.plate();
        if self.esr > 0.0 {
            s.conductance(self.nodes[0], p, 1.0 / self.esr);
        }
        if let Some(r) = self.leakage {
            s.conductance(p, self.nodes[1], 1.0 / r);
        }
        s.capacitor(p, self.nodes[1], self.capacitance, self.v_prev, self.i_prev);
    }
    fn accept(&mut self, info: &AcceptInfo) {
        let v = info.v(self.plate()) - info.v(self.nodes[1]);
        self.i_prev = info.capacitor_current(self.capacitance, v, self.v_prev, self.i_prev);
        self.v_prev = v;
    }
    fn reset(&mut self) {
        self.v_prev = self.initial_voltage;
        self.i_prev = 0.0;
    }
    fn report(&self, sol: &Solution) -> DeviceReport {
        let leak = self.leakage.map_or(0.0, |r| self.v_prev / r);
        let i = self.i_prev + leak;
        let mut r = report_from_currents(sol, &self.nodes, vec![i, -i]);
        r.extra.push(("voltage", self.v_prev));
        r
    }
    impl_any!();
}

/// Inductor with optional DC resistance, using a branch current unknown.
#[derive(Debug, Clone)]
pub struct Inductor {
    pub name: String,
    nodes: [NodeId; 2],
    pub inductance: f64,
    pub dcr: f64,
    branch: usize,
    i_prev: f64,
    v_prev: f64,
}

impl Inductor {
    pub fn new(name: impl Into<String>, a: NodeId, b: NodeId, inductance: f64) -> Self {
        Self { name: name.into(), nodes: [a, b], inductance, dcr: 0.0, branch: 0, i_prev: 0.0, v_prev: 0.0 }
    }
    pub fn with_dcr(mut self, dcr: f64) -> Self {
        self.dcr = dcr;
        self
    }
    pub fn current(&self) -> f64 {
        self.i_prev
    }
}

impl Device for Inductor {
    fn name(&self) -> &str {
        &self.name
    }
    fn terminals(&self) -> &[NodeId] {
        &self.nodes
    }
    fn branch_count(&self) -> usize {
        1
    }
    fn assign_indices(&mut self, _n: NodeId, first_branch: usize) {
        self.branch = first_branch;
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
        // V(a) - V(b) - (Req + dcr)·i = rhs
        let (req, rhs) = match s.mode {
            AnalysisMode::Dc { .. } => (0.0, 0.0),
            AnalysisMode::Transient { dt, method, .. } => match method {
                IntegrationMethod::BackwardEuler => {
                    let r = self.inductance / dt;
                    (r, -r * self.i_prev)
                }
                IntegrationMethod::Trapezoidal => {
                    let r = 2.0 * self.inductance / dt;
                    // v_L(n) = r·(i - i_prev) - v_L(n-1); v_L excludes the DCR drop.
                    (r, -r * self.i_prev - (self.v_prev - self.dcr * self.i_prev))
                }
            },
        };
        s.add_matrix(k, k, -(req + self.dcr));
        s.add_rhs(k, rhs);
    }
    fn accept(&mut self, info: &AcceptInfo) {
        self.i_prev = info.branch_current(self.branch);
        self.v_prev = info.v(self.nodes[0]) - info.v(self.nodes[1]);
    }
    fn reset(&mut self) {
        self.i_prev = 0.0;
        self.v_prev = 0.0;
    }
    fn report(&self, sol: &Solution) -> DeviceReport {
        let i = sol.branch_current(self.branch);
        report_from_currents(sol, &self.nodes, vec![i, -i])
    }
    impl_any!();
}

/// Two-terminal switch (push button, slide switch, relay contact...).
#[derive(Debug, Clone)]
pub struct Switch {
    pub name: String,
    nodes: [NodeId; 2],
    pub closed: bool,
    pub r_on: f64,
    pub r_off: f64,
}

impl Switch {
    pub fn new(name: impl Into<String>, a: NodeId, b: NodeId, closed: bool) -> Self {
        Self { name: name.into(), nodes: [a, b], closed, r_on: 0.05, r_off: 1e9 }
    }
    fn resistance(&self) -> f64 {
        if self.closed {
            self.r_on
        } else {
            self.r_off
        }
    }
}

impl Device for Switch {
    fn name(&self) -> &str {
        &self.name
    }
    fn terminals(&self) -> &[NodeId] {
        &self.nodes
    }
    fn stamp(&mut self, s: &mut Stamper) {
        s.conductance(self.nodes[0], self.nodes[1], 1.0 / self.resistance());
    }
    fn report(&self, sol: &Solution) -> DeviceReport {
        let i = (sol.voltage(self.nodes[0]) - sol.voltage(self.nodes[1])) / self.resistance();
        report_from_currents(sol, &self.nodes, vec![i, -i])
    }
    impl_any!();
}

/// Three terminal potentiometer: `a` and `b` are the track ends, `w` is the wiper.
/// `position` ranges 0.0 (wiper at `a`) to 1.0 (wiper at `b`).
#[derive(Debug, Clone)]
pub struct Potentiometer {
    pub name: String,
    nodes: [NodeId; 3],
    pub resistance: f64,
    pub position: f64,
    /// Logarithmic ("audio") taper when true.
    pub log_taper: bool,
}

impl Potentiometer {
    pub fn new(name: impl Into<String>, a: NodeId, w: NodeId, b: NodeId, resistance: f64) -> Self {
        Self { name: name.into(), nodes: [a, w, b], resistance, position: 0.5, log_taper: false }
    }
    fn split(&self) -> (f64, f64) {
        let p = self.position.clamp(0.0, 1.0);
        let frac = if self.log_taper { (10f64.powf(2.0 * p) - 1.0) / 99.0 } else { p };
        let min = 0.5; // end resistance (Ω)
        (self.resistance * frac + min, self.resistance * (1.0 - frac) + min)
    }
}

impl Device for Potentiometer {
    fn name(&self) -> &str {
        &self.name
    }
    fn terminals(&self) -> &[NodeId] {
        &self.nodes
    }
    fn stamp(&mut self, s: &mut Stamper) {
        let (r1, r2) = self.split();
        s.conductance(self.nodes[0], self.nodes[1], 1.0 / r1);
        s.conductance(self.nodes[1], self.nodes[2], 1.0 / r2);
    }
    fn report(&self, sol: &Solution) -> DeviceReport {
        let (r1, r2) = self.split();
        let (va, vw, vb) = (sol.voltage(self.nodes[0]), sol.voltage(self.nodes[1]), sol.voltage(self.nodes[2]));
        let i1 = (va - vw) / r1;
        let i2 = (vw - vb) / r2;
        report_from_currents(sol, &self.nodes, vec![i1, i2 - i1, -i2])
    }
    impl_any!();
}

/// Fuse: low resistance until its I²t melting integral is exceeded, then open.
#[derive(Debug, Clone)]
pub struct Fuse {
    pub name: String,
    nodes: [NodeId; 2],
    pub rated_current: f64,
    pub resistance: f64,
    /// Melting integral (A²s).
    pub i2t: f64,
    accumulated: f64,
    pub blown: bool,
    event: bool,
    heating: bool,
}

impl Fuse {
    pub fn new(name: impl Into<String>, a: NodeId, b: NodeId, rated_current: f64) -> Self {
        Self {
            name: name.into(),
            nodes: [a, b],
            rated_current,
            resistance: 0.05 / rated_current.max(0.01),
            i2t: 0.5 * rated_current * rated_current,
            accumulated: 0.0,
            blown: false,
            event: false, heating: false,
        }
    }
    fn r(&self) -> f64 {
        if self.blown {
            1e10
        } else {
            self.resistance
        }
    }
}

impl Device for Fuse {
    fn name(&self) -> &str {
        &self.name
    }
    fn terminals(&self) -> &[NodeId] {
        &self.nodes
    }
    fn stamp(&mut self, s: &mut Stamper) {
        s.conductance(self.nodes[0], self.nodes[1], 1.0 / self.r());
    }
    fn accept(&mut self, info: &AcceptInfo) {
        if self.blown {
            return;
        }
        if let Some(dt) = info.dt() {
            let i = (info.v(self.nodes[0]) - info.v(self.nodes[1])) / self.r();
            // Only current above the rating heats the element enough to melt it.
            let excess = (i * i - self.rated_current * self.rated_current).max(0.0);
            self.accumulated += excess * dt;
            self.heating = excess > 0.0;
            if self.accumulated > self.i2t {
                self.blown = true;
                self.event = true;
            }
        }
    }
    fn take_event(&mut self) -> bool {
        std::mem::take(&mut self.event)
    }
    fn is_settled(&self) -> bool {
        !self.heating
    }
    fn reset(&mut self) {
        self.accumulated = 0.0;
        self.heating = false;
    }
    fn report(&self, sol: &Solution) -> DeviceReport {
        let i = (sol.voltage(self.nodes[0]) - sol.voltage(self.nodes[1])) / self.r();
        let mut r = report_from_currents(sol, &self.nodes, vec![i, -i]);
        r.extra.push(("blown", f64::from(u8::from(self.blown))));
        r
    }
    impl_any!();
}
