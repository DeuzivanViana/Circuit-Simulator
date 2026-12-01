//! Behavioural (macro) models of integrated circuits.
//!
//! These are not transistor-level netlists; they reproduce the datasheet-level behaviour
//! that matters on a board: gain/bandwidth/slew/output swing for op-amps, dropout and
//! current limit for regulators, thresholds and output drive for the 555, etc.

use crate::circuit::{NodeId, GROUND};
use crate::device::{report_from_currents, Device, DeviceReport};
use crate::impl_any;
use crate::simulator::Solution;
use crate::stamp::{AcceptInfo, Stamper};

/// Numerically stable softplus `w·ln(1 + e^(x/w))` and its derivative.
#[inline]
pub fn softplus(x: f64, w: f64) -> (f64, f64) {
    let z = x / w;
    if z > 30.0 {
        (x, 1.0)
    } else if z < -30.0 {
        (w * z.exp(), z.exp())
    } else {
        let e = z.exp();
        (w * (1.0 + e).ln(), e / (1.0 + e))
    }
}

/// Logistic function of `x/w`.
#[inline]
pub fn sigmoid(x: f64, w: f64) -> f64 {
    let z = (x / w).clamp(-60.0, 60.0);
    1.0 / (1.0 + (-z).exp())
}

/// Operational amplifier parameters.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct OpAmpModel {
    /// Open loop DC gain (V/V).
    pub gain: f64,
    /// Gain-bandwidth product (Hz).
    pub gbw: f64,
    /// Slew rate (V/s).
    pub slew_rate: f64,
    /// Output resistance (Ω).
    pub r_out: f64,
    /// Output swing limits measured from the rails (V): (from V+, from V-).
    pub headroom_high: f64,
    pub headroom_low: f64,
    /// Short circuit output current (A).
    pub i_short: f64,
    /// Quiescent supply current (A).
    pub iq: f64,
    /// Input offset voltage (V).
    pub vos: f64,
}

impl OpAmpModel {
    pub fn lm358() -> Self {
        Self { gain: 1e5, gbw: 1.0e6, slew_rate: 0.3e6, r_out: 60.0, headroom_high: 1.5, headroom_low: 0.005, i_short: 0.04, iq: 0.5e-3, vos: 2e-3 }
    }
    pub fn lm741() -> Self {
        Self { gain: 2e5, gbw: 1.0e6, slew_rate: 0.5e6, r_out: 75.0, headroom_high: 1.0, headroom_low: 1.0, i_short: 0.025, iq: 1.7e-3, vos: 1e-3 }
    }
    pub fn tl072() -> Self {
        Self { gain: 2e5, gbw: 3.0e6, slew_rate: 13e6, r_out: 100.0, headroom_high: 1.5, headroom_low: 1.5, i_short: 0.04, iq: 1.4e-3, vos: 3e-3 }
    }
    pub fn mcp6002() -> Self {
        Self { gain: 1.1e5, gbw: 1.0e6, slew_rate: 0.6e6, r_out: 200.0, headroom_high: 0.025, headroom_low: 0.025, i_short: 0.02, iq: 100e-6, vos: 2e-3 }
    }
    pub fn ideal() -> Self {
        Self { gain: 1e7, gbw: 1e9, slew_rate: 1e12, r_out: 1e-3, headroom_high: 0.0, headroom_low: 0.0, i_short: 10.0, iq: 0.0, vos: 0.0 }
    }
}

const R1: f64 = 1e9;
const CLAMP_G: f64 = 1e-3;

/// Op-amp macro model. Terminals: in+, in-, out, V+, V-.
///
/// Stage 1: slew limited transconductance into an RC (dominant pole) referenced to V-.
/// Stage 2: rail limited output buffer with output resistance and current limit; its
/// current is drawn from the proper supply pin so supply currents are realistic.
#[derive(Debug, Clone)]
pub struct OpAmp {
    pub name: String,
    nodes: [NodeId; 5],
    pub model: OpAmpModel,
    p: NodeId,
    vp_prev: f64,
    ic_prev: f64,
}

impl OpAmp {
    pub fn new(name: impl Into<String>, inp: NodeId, inn: NodeId, out: NodeId, vcc: NodeId, vee: NodeId, model: OpAmpModel) -> Self {
        Self { name: name.into(), nodes: [inp, inn, out, vcc, vee], model, p: 0, vp_prev: 0.0, ic_prev: 0.0 }
    }

    fn c1(&self) -> f64 {
        self.model.gain / (2.0 * std::f64::consts::PI * self.model.gbw * R1)
    }

    /// Returns (vt, dvt/dvp, dvt/dvcc, dvt/dvee).
    fn output_target(&self, vp: f64, vcc: f64, vee: f64) -> (f64, f64, f64, f64) {
        let hi = vcc - self.model.headroom_high;
        let lo = vee + self.model.headroom_low;
        if hi <= lo {
            let mid = 0.5 * (vcc + vee);
            return (mid, 0.0, 0.5, 0.5);
        }
        let w = 0.01;
        let (sp_lo, s_lo) = softplus(vp - lo, w);
        let (sp_hi, s_hi) = softplus(vp - hi, w);
        let vt = lo + sp_lo - sp_hi;
        (vt, s_lo - s_hi, s_hi, 1.0 - s_lo)
    }
}

impl Device for OpAmp {
    fn name(&self) -> &str {
        &self.name
    }
    fn terminals(&self) -> &[NodeId] {
        &self.nodes
    }
    fn internal_node_count(&self) -> usize {
        1
    }
    fn assign_indices(&mut self, first: NodeId, _b: usize) {
        self.p = first;
    }
    fn is_nonlinear(&self) -> bool {
        true
    }
    fn is_reactive(&self) -> bool {
        true
    }
    fn stamp(&mut self, s: &mut Stamper) {
        let [inp, inn, out, vcc, vee] = self.nodes;
        let p = self.p;
        let m = self.model.clone();
        // ---- stage 1 ----
        let vd = s.v(inp) - s.v(inn) + m.vos;
        let gm = m.gain / R1;
        let imax = m.slew_rate * self.c1();
        let t = (gm * vd / imax).tanh();
        let i1 = imax * t;
        let g1 = gm * (1.0 - t * t);
        // Current i1 pushed into p, returned through V-.
        s.terminal_current(p, -i1, &[(inp, inn, -g1, vd - m.vos)]);
        s.terminal_current(vee, i1, &[(inp, inn, g1, vd - m.vos)]);
        s.conductance(p, vee, 1.0 / R1);
        s.capacitor(p, vee, self.c1(), self.vp_prev, self.ic_prev);
        // Keep the internal node near the rails (fast saturation recovery).
        let (vpp, vcc_v, vee_v) = (s.v(p), s.v(vcc), s.v(vee));
        let (sp_h, d_h) = softplus(vpp - (vcc_v + 0.2), 0.01);
        let (sp_l, d_l) = softplus((vee_v - 0.2) - vpp, 0.01);
        let ic_h = CLAMP_G * sp_h; // flows from p to vcc
        let ic_l = CLAMP_G * sp_l; // flows from vee to p
        s.terminal_current(p, ic_h - ic_l, &[(p, GROUND, CLAMP_G * (d_h + d_l), vpp), (vcc, GROUND, -CLAMP_G * d_h, vcc_v), (vee, GROUND, -CLAMP_G * d_l, vee_v)]);
        s.terminal_current(vcc, -ic_h, &[(p, GROUND, -CLAMP_G * d_h, vpp), (vcc, GROUND, CLAMP_G * d_h, vcc_v)]);
        s.terminal_current(vee, ic_l, &[(p, GROUND, -CLAMP_G * d_l, vpp), (vee, GROUND, CLAMP_G * d_l, vee_v)]);
        // ---- stage 2 ----
        let vo = s.v(out);
        let (vt, dvp, dvcc, dvee) = self.output_target(vpp, vcc_v, vee_v);
        let go = 1.0 / m.r_out;
        let iraw = go * (vt - vo);
        let tl = (iraw / m.i_short).tanh();
        let iout = m.i_short * tl; // flows out of the output pin
        let di = go * (1.0 - tl * tl);
        let terms = [(p, GROUND, di * dvp, vpp), (vcc, GROUND, di * dvcc, vcc_v), (vee, GROUND, di * dvee, vee_v), (out, GROUND, -di, vo)];
        let neg = |t: &[(NodeId, NodeId, f64, f64)]| -> Vec<(NodeId, NodeId, f64, f64)> { t.iter().map(|&(a, b, g, v)| (a, b, -g, v)).collect() };
        s.terminal_current(out, -iout, &neg(&terms));
        // Sourcing comes from V+, sinking goes to V-.
        if iout >= 0.0 {
            s.terminal_current(vcc, iout, &terms);
        } else {
            s.terminal_current(vee, iout, &terms);
        }
        // Quiescent current.
        let vs = vcc_v - vee_v;
        let tq = (vs / 0.5).tanh();
        let iq = m.iq * tq;
        let gq = m.iq * (1.0 - tq * tq) / 0.5;
        s.nonlinear_current(vcc, vee, vs, iq, gq + 1e-12);
    }
    fn accept(&mut self, info: &AcceptInfo) {
        let v = info.v(self.p) - info.v(self.nodes[4]);
        self.ic_prev = info.capacitor_current(self.c1(), v, self.vp_prev, self.ic_prev);
        self.vp_prev = v;
    }
    fn reset(&mut self) {
        self.vp_prev = 0.0;
        self.ic_prev = 0.0;
    }
    fn report(&self, sol: &Solution) -> DeviceReport {
        let [_, _, out, vcc, vee] = self.nodes;
        let (vt, ..) = self.output_target(sol.voltage(self.p), sol.voltage(vcc), sol.voltage(vee));
        let iout = self.model.i_short * ((vt - sol.voltage(out)) / self.model.r_out / self.model.i_short).tanh();
        let iq = self.model.iq * ((sol.voltage(vcc) - sol.voltage(vee)) / 0.5).tanh();
        let (ivcc, ivee) = if iout >= 0.0 { (iout + iq, -iq) } else { (iq, iout - iq) };
        report_from_currents(sol, &self.nodes, vec![0.0, 0.0, -iout, ivcc, ivee])
    }
    impl_any!();
}

/// Open-collector comparator (LM393 / LM339 style). Terminals: in+, in-, out, V+, GND.
#[derive(Debug, Clone)]
pub struct Comparator {
    pub name: String,
    nodes: [NodeId; 5],
    pub i_sink: f64,
    pub r_on: f64,
    pub iq: f64,
}

impl Comparator {
    pub fn new(name: impl Into<String>, inp: NodeId, inn: NodeId, out: NodeId, vcc: NodeId, gnd: NodeId) -> Self {
        Self { name: name.into(), nodes: [inp, inn, out, vcc, gnd], i_sink: 0.016, r_on: 15.0, iq: 0.4e-3 }
    }
    fn eval(&self, vd: f64, vout: f64) -> (f64, f64, f64) {
        let w = 0.5e-3;
        let s = sigmoid(-vd, w);
        let ds = s * (1.0 - s) / w; // d s / d(-vd)
        let x = vout / (self.i_sink * self.r_on);
        let t = x.tanh();
        let isat = self.i_sink * t;
        let di_dvout = self.i_sink * (1.0 - t * t) / (self.i_sink * self.r_on);
        (s * isat, -ds * isat, s * di_dvout)
    }
}

impl Device for Comparator {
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
        let [inp, inn, out, vcc, gnd] = self.nodes;
        let vd = s.v(inp) - s.v(inn);
        let vout = s.v(out) - s.v(gnd);
        let (i, di_dvd, di_dvo) = self.eval(vd, vout);
        let terms = [(inp, inn, di_dvd, vd), (out, gnd, di_dvo + 1e-9, vout)];
        s.terminal_current(out, i + 1e-9 * vout, &terms);
        let neg: Vec<_> = terms.iter().map(|&(a, b, g, v)| (a, b, -g, v)).collect();
        s.terminal_current(gnd, -(i + 1e-9 * vout), &neg);
        let vs = s.v(vcc) - s.v(gnd);
        let tq = (vs / 0.5).tanh();
        s.nonlinear_current(vcc, gnd, vs, self.iq * tq, self.iq * (1.0 - tq * tq) / 0.5 + 1e-12);
    }
    fn report(&self, sol: &Solution) -> DeviceReport {
        let [inp, inn, out, _vcc, gnd] = self.nodes;
        let (i, _, _) = self.eval(sol.voltage(inp) - sol.voltage(inn), sol.voltage(out) - sol.voltage(gnd));
        report_from_currents(sol, &self.nodes, vec![0.0, 0.0, i, self.iq, -i - self.iq])
    }
    impl_any!();
}

/// Linear regulator parameters (fixed 78xx / AMS1117 or adjustable LM317).
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct RegulatorModel {
    /// Output voltage above the reference pin (5.0 for 7805, 1.25 for LM317).
    pub v_ref: f64,
    pub dropout: f64,
    pub r_out: f64,
    pub i_limit: f64,
    /// Current flowing out of the reference pin (ground current or ADJ current).
    pub i_ref: f64,
}

impl RegulatorModel {
    pub fn lm7805() -> Self {
        Self { v_ref: 5.0, dropout: 2.0, r_out: 0.015, i_limit: 1.5, i_ref: 5e-3 }
    }
    pub fn lm7812() -> Self {
        Self { v_ref: 12.0, dropout: 2.0, r_out: 0.018, i_limit: 1.5, i_ref: 5e-3 }
    }
    pub fn ams1117(vout: f64) -> Self {
        Self { v_ref: vout, dropout: 1.1, r_out: 0.01, i_limit: 1.1, i_ref: 5e-3 }
    }
    pub fn lm317() -> Self {
        Self { v_ref: 1.25, dropout: 1.5, r_out: 0.005, i_limit: 1.5, i_ref: 50e-6 }
    }
    pub fn mcp1700(vout: f64) -> Self {
        Self { v_ref: vout, dropout: 0.178, r_out: 0.1, i_limit: 0.25, i_ref: 1.6e-6 }
    }
}

/// Linear regulator. Terminals: input, reference (GND or ADJ), output.
#[derive(Debug, Clone)]
pub struct LinearRegulator {
    pub name: String,
    nodes: [NodeId; 3],
    pub model: RegulatorModel,
}

struct RegOp {
    /// Pass-element current, drawn from the input (>= 0).
    isrc: f64,
    dsrc: [f64; 3],
    /// Small error-amplifier sink/source path between output and reference.
    ilin: f64,
    dlin: [f64; 3],
    iref: f64,
    diref_dvin: f64,
    diref_dvref: f64,
}

impl LinearRegulator {
    pub fn new(name: impl Into<String>, input: NodeId, reference: NodeId, output: NodeId, model: RegulatorModel) -> Self {
        Self { name: name.into(), nodes: [input, reference, output], model }
    }

    fn eval(&self, vin: f64, vref: f64, vout: f64) -> RegOp {
        let m = &self.model;
        let u = vin - vref - m.dropout;
        let (spm, sm) = softplus(m.v_ref - u, 0.05);
        let mval = m.v_ref - spm; // smooth min(v_ref, u): dropout region
        let dm_du = sm;
        let (vt_rel, s2) = softplus(mval, 0.02);
        let dvt_dvin = s2 * dm_du;
        let dvt_dvref = 1.0 - s2 * dm_du;
        let d = vref + vt_rel - vout;
        // The pass transistor only sources current (from a higher input potential); the
        // hand-over to "off" is smooth so Newton-Raphson sees a continuous derivative.
        let g_lo = 1e-5;
        let (sp, sg) = softplus(d, 2e-3);
        let t = ((1.0 / m.r_out - g_lo) * sp / m.i_limit).tanh();
        let isrc = m.i_limit * t;
        let ds = (1.0 - t * t) * (1.0 / m.r_out - g_lo) * sg;
        let ilin = g_lo * d;
        let vs = vin - vref;
        let tq = (vs / 0.5).tanh();
        let iref = m.i_ref * tq.max(0.0);
        let diref = if tq > 0.0 { m.i_ref * (1.0 - tq * tq) / 0.5 } else { 0.0 };
        RegOp {
            isrc,
            dsrc: [ds * dvt_dvin, ds * dvt_dvref, -ds],
            ilin,
            dlin: [g_lo * dvt_dvin, g_lo * dvt_dvref, -g_lo],
            iref,
            diref_dvin: diref,
            diref_dvref: -diref,
        }
    }
}

impl Device for LinearRegulator {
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
        let [inp, rf, out] = self.nodes;
        let (vin, vref, vout) = (s.v(inp), s.v(rf), s.v(out));
        let op = self.eval(vin, vref, vout);
        let v = [(inp, vin), (rf, vref), (out, vout)];
        let terms = |d: [f64; 3], sign: f64| -> Vec<(NodeId, NodeId, f64, f64)> { (0..3).map(|k| (v[k].0, GROUND, sign * d[k], v[k].1)).collect() };
        let iref_d = [op.diref_dvin, op.diref_dvref, 0.0];
        // KCL (currents into the device): in = isrc + iref, out = -(isrc + ilin),
        // ref = ilin - iref.
        let sum = |a: [f64; 3], b: [f64; 3], sb: f64| [a[0] + sb * b[0], a[1] + sb * b[1], a[2] + sb * b[2]];
        s.terminal_current(inp, op.isrc + op.iref, &terms(sum(op.dsrc, iref_d, 1.0), 1.0));
        s.terminal_current(out, -(op.isrc + op.ilin), &terms(sum(op.dsrc, op.dlin, 1.0), -1.0));
        s.terminal_current(rf, op.ilin - op.iref, &terms(sum(op.dlin, iref_d, -1.0), 1.0));
        // Tiny leakage keeps an unloaded output defined; the bias network defines an
        // unconnected input (1 MΩ).
        s.conductance(out, rf, 1e-7);
        s.conductance(inp, rf, 1e-6);
    }
    fn report(&self, sol: &Solution) -> DeviceReport {
        let [inp, rf, out] = self.nodes;
        let op = self.eval(sol.voltage(inp), sol.voltage(rf), sol.voltage(out));
        report_from_currents(sol, &self.nodes, vec![op.isrc + op.iref, op.ilin - op.iref, -(op.isrc + op.ilin)])
    }
    impl_any!();
}

/// NE555 / TLC555 timer. Terminals in datasheet pin order:
/// GND, TRIG, OUT, RESET, CTRL, THRES, DISCH, VCC.
#[derive(Debug, Clone)]
pub struct Timer555 {
    pub name: String,
    nodes: [NodeId; 8],
    /// Output high level below VCC (1.7 V for bipolar NE555, ~0 for CMOS).
    pub high_drop: f64,
    pub r_out: f64,
    pub r_discharge: f64,
    pub iq: f64,
    pub output_high: bool,
    lower: NodeId,
    event: bool,
}

impl Timer555 {
    pub fn new(name: impl Into<String>, pins: [NodeId; 8], cmos: bool) -> Self {
        Self {
            name: name.into(),
            nodes: pins,
            high_drop: if cmos { 0.05 } else { 1.7 },
            r_out: if cmos { 30.0 } else { 10.0 },
            r_discharge: if cmos { 15.0 } else { 10.0 },
            iq: if cmos { 170e-6 } else { 3e-3 },
            output_high: false,
            lower: 0,
            event: false,
        }
    }
}

impl Device for Timer555 {
    fn name(&self) -> &str {
        &self.name
    }
    fn terminals(&self) -> &[NodeId] {
        &self.nodes
    }
    fn internal_node_count(&self) -> usize {
        1
    }
    fn assign_indices(&mut self, first: NodeId, _b: usize) {
        self.lower = first;
    }
    fn is_nonlinear(&self) -> bool {
        true
    }
    fn stamp(&mut self, s: &mut Stamper) {
        let [gnd, _trig, out, _reset, ctrl, _thr, dis, vcc] = self.nodes;
        let g5k = 1.0 / 5000.0;
        s.conductance(vcc, ctrl, g5k);
        s.conductance(ctrl, self.lower, g5k);
        s.conductance(self.lower, gnd, g5k);
        let go = 1.0 / self.r_out;
        if self.output_high {
            // Source from VCC through r_out, offset by the high-level drop.
            s.conductance(vcc, out, go);
            s.current(out, vcc, self.high_drop * go);
            s.conductance(dis, gnd, 1e-9);
        } else {
            s.conductance(out, gnd, go);
            s.conductance(dis, gnd, 1.0 / self.r_discharge);
        }
        let vs = s.v(vcc) - s.v(gnd);
        let tq = (vs / 0.5).tanh();
        s.nonlinear_current(vcc, gnd, vs, self.iq * tq, self.iq * (1.0 - tq * tq) / 0.5 + 1e-12);
    }
    fn accept(&mut self, info: &AcceptInfo) {
        let [gnd, trig, _out, reset, ctrl, thr, _dis, vcc] = self.nodes;
        let vg = info.v(gnd);
        let powered = info.v(vcc) - vg > 1.5;
        let v_ctrl = info.v(ctrl);
        let v_low = info.v(self.lower);
        let mut q = self.output_high;
        if !powered || info.v(reset) - vg < 0.7 {
            q = false;
        } else if info.v(trig) < v_low {
            q = true;
        } else if info.v(thr) > v_ctrl {
            q = false;
        }
        if q != self.output_high {
            self.output_high = q;
            self.event = true;
        }
    }
    fn take_event(&mut self) -> bool {
        std::mem::take(&mut self.event)
    }
    fn reset(&mut self) {
        self.output_high = false;
    }
    fn report(&self, sol: &Solution) -> DeviceReport {
        let [gnd, _trig, out, _reset, _ctrl, _thr, dis, vcc] = self.nodes;
        let vo = sol.voltage(out);
        let iout = if self.output_high {
            (sol.voltage(vcc) - self.high_drop - vo) / self.r_out
        } else {
            -(vo - sol.voltage(gnd)) / self.r_out
        };
        let idis = if self.output_high { 0.0 } else { (sol.voltage(dis) - sol.voltage(gnd)) / self.r_discharge };
        let mut currents = vec![0.0; 8];
        currents[2] = -iout;
        currents[6] = idis;
        currents[7] = iout.max(0.0) + self.iq + (sol.voltage(vcc) - sol.voltage(gnd)) / 15000.0;
        currents[0] = -(currents[2] + currents[6] + currents[7]);
        let mut r = report_from_currents(sol, &self.nodes, currents);
        r.extra.push(("output_high", f64::from(u8::from(self.output_high))));
        r
    }
    impl_any!();
}

/// Electromechanical relay. Terminals: coil+, coil-, COM, NO, NC.
#[derive(Debug, Clone)]
pub struct Relay {
    pub name: String,
    nodes: [NodeId; 5],
    pub coil_resistance: f64,
    pub coil_inductance: f64,
    pub pull_in_current: f64,
    pub drop_out_current: f64,
    pub contact_resistance: f64,
    pub energized: bool,
    branch: usize,
    i_prev: f64,
    v_prev: f64,
    event: bool,
}

impl Relay {
    /// SRD-05VDC-SL-C style 5 V relay (70 Ω coil).
    pub fn new(name: impl Into<String>, pins: [NodeId; 5], coil_voltage: f64, coil_resistance: f64) -> Self {
        let inom = coil_voltage / coil_resistance;
        Self {
            name: name.into(),
            nodes: pins,
            coil_resistance,
            coil_inductance: 0.2,
            pull_in_current: 0.75 * inom,
            drop_out_current: 0.1 * inom,
            contact_resistance: 0.1,
            energized: false,
            branch: 0,
            i_prev: 0.0,
            v_prev: 0.0,
            event: false,
        }
    }
    pub fn coil_current(&self) -> f64 {
        self.i_prev
    }
}

impl Device for Relay {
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
        let [c1, c2, com, no, nc] = self.nodes;
        let k = Some(s.branch_index(self.branch));
        let (a, b) = (s.node_row(c1), s.node_row(c2));
        s.add_matrix(a, k, 1.0);
        s.add_matrix(b, k, -1.0);
        s.add_matrix(k, a, 1.0);
        s.add_matrix(k, b, -1.0);
        let r = self.coil_resistance;
        let (req, rhs) = match s.mode {
            AnalysisMode::Dc { .. } => (0.0, 0.0),
            AnalysisMode::Transient { dt, method, .. } => match method {
                IntegrationMethod::BackwardEuler => {
                    let q = self.coil_inductance / dt;
                    (q, -q * self.i_prev)
                }
                IntegrationMethod::Trapezoidal => {
                    let q = 2.0 * self.coil_inductance / dt;
                    (q, -q * self.i_prev - (self.v_prev - r * self.i_prev))
                }
            },
        };
        s.add_matrix(k, k, -(req + r));
        s.add_rhs(k, rhs);
        let (g_on, g_off) = (1.0 / self.contact_resistance, 1e-10);
        s.conductance(com, no, if self.energized { g_on } else { g_off });
        s.conductance(com, nc, if self.energized { g_off } else { g_on });
    }
    fn accept(&mut self, info: &AcceptInfo) {
        self.i_prev = info.branch_current(self.branch);
        self.v_prev = info.v(self.nodes[0]) - info.v(self.nodes[1]);
        let i = self.i_prev.abs();
        let new_state = if self.energized { i > self.drop_out_current } else { i > self.pull_in_current };
        if new_state != self.energized {
            self.energized = new_state;
            self.event = true;
        }
    }
    fn take_event(&mut self) -> bool {
        std::mem::take(&mut self.event)
    }
    fn reset(&mut self) {
        self.i_prev = 0.0;
        self.v_prev = 0.0;
        self.energized = false;
    }
    fn report(&self, sol: &Solution) -> DeviceReport {
        let [_c1, _c2, com, no, nc] = self.nodes;
        let i = sol.branch_current(self.branch);
        let (g_on, g_off) = (1.0 / self.contact_resistance, 1e-10);
        let gno = if self.energized { g_on } else { g_off };
        let gnc = if self.energized { g_off } else { g_on };
        let ino = (sol.voltage(com) - sol.voltage(no)) * gno;
        let inc = (sol.voltage(com) - sol.voltage(nc)) * gnc;
        let mut r = report_from_currents(sol, &self.nodes, vec![i, -i, ino + inc, -ino, -inc]);
        r.extra.push(("energized", f64::from(u8::from(self.energized))));
        r
    }
    impl_any!();
}
