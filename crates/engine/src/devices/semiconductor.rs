//! Semiconductor device models: diode (also LED and zener), BJT and MOSFET.

use super::junction::{depletion_capacitance, fetlim, limvds, pnjlim, safe_exp, vcrit};
use crate::circuit::NodeId;
use crate::device::{report_from_currents, Device, DeviceReport};
use crate::impl_any;
use crate::simulator::Solution;
use crate::stamp::{AcceptInfo, Stamper};
use crate::{thermal_voltage, NOMINAL_TEMP_K};

/// SPICE diode model parameters.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct DiodeModel {
    /// Saturation current (A).
    pub is: f64,
    /// Emission coefficient.
    pub n: f64,
    /// Series resistance (Ω).
    pub rs: f64,
    /// Reverse breakdown voltage (V), `None` = no breakdown modelled.
    pub bv: Option<f64>,
    /// Current at breakdown voltage (A).
    pub ibv: f64,
    /// Zero-bias junction capacitance (F).
    pub cj0: f64,
    pub vj: f64,
    pub m: f64,
    /// Transit time (s) for diffusion capacitance.
    pub tt: f64,
}

impl Default for DiodeModel {
    fn default() -> Self {
        Self { is: 1e-14, n: 1.0, rs: 0.0, bv: None, ibv: 1e-3, cj0: 0.0, vj: 0.7, m: 0.5, tt: 0.0 }
    }
}

impl DiodeModel {
    /// 1N4148 small signal switching diode.
    pub fn d1n4148() -> Self {
        Self { is: 2.52e-9, n: 1.752, rs: 0.568, bv: Some(100.0), ibv: 100e-6, cj0: 4e-12, vj: 0.5, m: 0.333, tt: 20e-9 }
    }
    /// 1N4007 general purpose rectifier.
    pub fn d1n4007() -> Self {
        Self { is: 7.0e-9, n: 1.8, rs: 0.042, bv: Some(1000.0), ibv: 5e-6, cj0: 10e-12, vj: 0.7, m: 0.333, tt: 4.3e-6 }
    }
    /// 1N5819 Schottky rectifier.
    pub fn d1n5819() -> Self {
        Self { is: 3.1e-5, n: 1.373, rs: 0.051, bv: Some(40.0), ibv: 1e-3, cj0: 150e-12, vj: 0.35, m: 0.5, tt: 0.0 }
    }
    /// Zener diode with breakdown at `vz` (e.g. 5.1 V, 1N4733A style).
    pub fn zener(vz: f64) -> Self {
        Self { is: 1e-12, n: 1.1, rs: 1.0, bv: Some(vz), ibv: 1e-3, cj0: 100e-12, vj: 0.75, m: 0.33, tt: 50e-9 }
    }
    /// LED parameters fitted so that it drops `vf` at `if_nominal`, with series resistance
    /// `rs` (typical datasheet I-V slope).
    pub fn led(vf: f64, if_nominal: f64, n: f64, rs: f64) -> Self {
        let vt = thermal_voltage(NOMINAL_TEMP_K);
        let vj = vf - if_nominal * rs;
        let is = if_nominal / ((vj / (n * vt)).exp() - 1.0);
        Self { is, n, rs, bv: Some(5.0), ibv: 10e-6, cj0: 20e-12, vj: 2.0, m: 0.4, tt: 0.0 }
    }
}

/// PN junction diode.
#[derive(Debug, Clone)]
pub struct Diode {
    pub name: String,
    nodes: [NodeId; 2],
    pub model: DiodeModel,
    internal: NodeId,
    vt: f64,
    v_last: f64,
    v_prev: f64,
    i_cap_prev: f64,
}

impl Diode {
    pub fn new(name: impl Into<String>, anode: NodeId, cathode: NodeId, model: DiodeModel) -> Self {
        Self {
            name: name.into(),
            nodes: [anode, cathode],
            model,
            internal: 0,
            vt: thermal_voltage(NOMINAL_TEMP_K),
            v_last: 0.0,
            v_prev: 0.0,
            i_cap_prev: 0.0,
        }
    }

    fn junction_anode(&self) -> NodeId {
        if self.model.rs > 0.0 {
            self.internal
        } else {
            self.nodes[0]
        }
    }

    /// Junction current and conductance at junction voltage `vd`.
    pub fn eval(&self, vd: f64, gmin: f64) -> (f64, f64) {
        let m = &self.model;
        let nvt = m.n * self.vt;
        let (e, de) = safe_exp(vd / nvt);
        let mut id = m.is * (e - 1.0) + gmin * vd;
        let mut gd = m.is * de / nvt + gmin;
        if let Some(bv) = m.bv {
            let (eb, deb) = safe_exp(-(vd + bv) / self.vt);
            id -= m.ibv * eb;
            gd += m.ibv * deb / self.vt;
        }
        (id, gd)
    }

    /// Junction voltage at the last accepted solution.
    pub fn junction_voltage(&self) -> f64 {
        self.v_prev
    }
}

impl Device for Diode {
    fn name(&self) -> &str {
        &self.name
    }
    fn terminals(&self) -> &[NodeId] {
        &self.nodes
    }
    fn internal_node_count(&self) -> usize {
        usize::from(self.model.rs > 0.0)
    }
    fn assign_indices(&mut self, first: NodeId, _b: usize) {
        self.internal = first;
    }
    fn is_nonlinear(&self) -> bool {
        true
    }
    fn is_reactive(&self) -> bool {
        self.model.cj0 > 0.0 || self.model.tt > 0.0
    }
    fn stamp(&mut self, s: &mut Stamper) {
        let a = self.junction_anode();
        let k = self.nodes[1];
        if self.model.rs > 0.0 {
            s.conductance(self.nodes[0], a, 1.0 / self.model.rs);
        }
        let nvt = self.model.n * self.vt;
        let vd_raw = s.v(a) - s.v(k);
        let mut vd = vd_raw;
        if s.iteration > 0 || !s.is_dc() {
            vd = pnjlim(vd, self.v_last, nvt, vcrit(nvt, self.model.is));
            if let Some(bv) = self.model.bv {
                // Mirror limiting in breakdown.
                let vr = -(vd + bv);
                let vr_old = -(self.v_last + bv);
                let lim = pnjlim(vr, vr_old, self.vt, vcrit(self.vt, self.model.ibv));
                vd = -(lim + bv);
            }
        }
        if (vd - vd_raw).abs() > 1e-6 {
            s.flag_state_change();
        }
        self.v_last = vd;
        let (id, gd) = self.eval(vd, s.gmin);
        s.nonlinear_current(a, k, vd, id, gd);
        if self.is_reactive() && !s.is_dc() {
            let c = depletion_capacitance(self.v_prev, self.model.cj0, self.model.vj, self.model.m)
                + self.model.tt * self.eval(self.v_prev, 0.0).1;
            s.capacitor(a, k, c, self.v_prev, self.i_cap_prev);
        }
    }
    fn accept(&mut self, info: &AcceptInfo) {
        let v = info.v(self.junction_anode()) - info.v(self.nodes[1]);
        if self.is_reactive() {
            let c = depletion_capacitance(self.v_prev, self.model.cj0, self.model.vj, self.model.m)
                + self.model.tt * self.eval(self.v_prev, 0.0).1;
            self.i_cap_prev = info.capacitor_current(c, v, self.v_prev, self.i_cap_prev);
        }
        self.v_prev = v;
        self.v_last = v;
    }
    fn reset(&mut self) {
        self.v_prev = 0.0;
        self.v_last = 0.0;
        self.i_cap_prev = 0.0;
    }
    fn report(&self, sol: &Solution) -> DeviceReport {
        let vd = sol.voltage(self.junction_anode()) - sol.voltage(self.nodes[1]);
        let (id, _) = self.eval(vd, 0.0);
        let i = id + self.i_cap_prev;
        report_from_currents(sol, &self.nodes, vec![i, -i])
    }
    impl_any!();
}

/// Transistor polarity.
#[derive(Debug, Clone, Copy, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Polarity {
    N,
    P,
}

impl Polarity {
    fn sign(self) -> f64 {
        match self {
            Polarity::N => 1.0,
            Polarity::P => -1.0,
        }
    }
}

/// Bipolar transistor model parameters (Gummel-Poon subset).
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct BjtModel {
    pub polarity: Polarity,
    pub is: f64,
    pub bf: f64,
    pub br: f64,
    pub nf: f64,
    pub nr: f64,
    /// Forward Early voltage (V); `f64::INFINITY` disables.
    pub vaf: f64,
    /// Forward knee current for high injection roll-off (A); infinite disables.
    pub ikf: f64,
    pub cje: f64,
    pub cjc: f64,
    pub tf: f64,
}

impl BjtModel {
    pub fn npn_2n2222() -> Self {
        Self { polarity: Polarity::N, is: 14.34e-15, bf: 255.9, br: 6.092, nf: 1.0, nr: 1.0, vaf: 74.03, ikf: 0.2847, cje: 22.01e-12, cjc: 7.306e-12, tf: 411.1e-12 }
    }
    pub fn npn_2n3904() -> Self {
        Self { polarity: Polarity::N, is: 6.734e-15, bf: 416.4, br: 0.7371, nf: 1.0, nr: 1.0, vaf: 74.03, ikf: 0.06678, cje: 4.493e-12, cjc: 3.638e-12, tf: 301.2e-12 }
    }
    pub fn pnp_2n3906() -> Self {
        Self { polarity: Polarity::P, is: 1.41e-15, bf: 180.7, br: 4.977, nf: 1.0, nr: 1.0, vaf: 18.7, ikf: 0.08, cje: 8.063e-12, cjc: 4.017e-12, tf: 513.0e-12 }
    }
    pub fn npn_bc547() -> Self {
        Self { polarity: Polarity::N, is: 7.049e-15, bf: 378.6, br: 1.0, nf: 1.0, nr: 1.0, vaf: 63.2, ikf: 0.1, cje: 11.5e-12, cjc: 5.25e-12, tf: 410e-12 }
    }
    pub fn pnp_bc557() -> Self {
        Self { polarity: Polarity::P, is: 3.83e-14, bf: 344.4, br: 14.8, nf: 1.008, nr: 1.005, vaf: 21.11, ikf: 0.08039, cje: 12.4e-12, cjc: 9.8e-12, tf: 600e-12 }
    }
    pub fn npn_s8050() -> Self {
        Self { polarity: Polarity::N, is: 1e-14, bf: 200.0, br: 5.0, nf: 1.0, nr: 1.0, vaf: 100.0, ikf: 0.8, cje: 30e-12, cjc: 12e-12, tf: 500e-12 }
    }
    pub fn npn_tip120_effective() -> Self {
        // Darlington approximated as a single high-gain device with doubled Vbe slope.
        Self { polarity: Polarity::N, is: 1e-12, bf: 1000.0, br: 2.0, nf: 2.0, nr: 2.0, vaf: 100.0, ikf: 8.0, cje: 200e-12, cjc: 100e-12, tf: 10e-9 }
    }
}

/// Bipolar junction transistor. Terminals: collector, base, emitter.
#[derive(Debug, Clone)]
pub struct Bjt {
    pub name: String,
    nodes: [NodeId; 3],
    pub model: BjtModel,
    vt: f64,
    vbe_last: f64,
    vbc_last: f64,
    vbe_prev: f64,
    vbc_prev: f64,
    icbe_prev: f64,
    icbc_prev: f64,
}

struct BjtOp {
    ic: f64,
    ib: f64,
    dic_dvbe: f64,
    dic_dvbc: f64,
    dib_dvbe: f64,
    dib_dvbc: f64,
    gif: f64,
}

impl Bjt {
    pub fn new(name: impl Into<String>, c: NodeId, b: NodeId, e: NodeId, model: BjtModel) -> Self {
        Self {
            name: name.into(),
            nodes: [c, b, e],
            model,
            vt: thermal_voltage(NOMINAL_TEMP_K),
            vbe_last: 0.0,
            vbc_last: 0.0,
            vbe_prev: 0.0,
            vbc_prev: 0.0,
            icbe_prev: 0.0,
            icbc_prev: 0.0,
        }
    }

    /// Evaluate in "NPN space" (voltages already multiplied by polarity).
    fn eval(&self, vbe: f64, vbc: f64, gmin: f64) -> BjtOp {
        let m = &self.model;
        let (ef, def) = safe_exp(vbe / (m.nf * self.vt));
        let (er, der) = safe_exp(vbc / (m.nr * self.vt));
        let i_f = m.is * (ef - 1.0);
        let gif = m.is * def / (m.nf * self.vt);
        let i_r = m.is * (er - 1.0);
        let gir = m.is * der / (m.nr * self.vt);
        // Base charge: Early effect (q1) and high injection (q2).
        let q1_inv = if m.vaf.is_finite() { 1.0 - vbc / m.vaf } else { 1.0 };
        let q1_inv = q1_inv.max(0.05);
        let (qb_inv, dqbinv_dvbe, dqbinv_dvbc) = if m.ikf.is_finite() {
            let q1 = 1.0 / q1_inv;
            let q2 = i_f / m.ikf;
            let sq = (1.0 + 4.0 * q2).max(1e-12).sqrt();
            let qb = q1 * (1.0 + sq) / 2.0;
            let dq2 = gif / m.ikf;
            let dqb_dvbe = q1 * dq2 / sq;
            let dq1_dvbc = if m.vaf.is_finite() { q1 * q1 / m.vaf } else { 0.0 };
            let dqb_dvbc = dq1_dvbc * (1.0 + sq) / 2.0;
            (1.0 / qb, -dqb_dvbe / (qb * qb), -dqb_dvbc / (qb * qb))
        } else {
            (q1_inv, 0.0, if m.vaf.is_finite() { -1.0 / m.vaf } else { 0.0 })
        };
        let it = (i_f - i_r) * qb_inv;
        let ic = it - i_r / m.br - gmin * vbc;
        let ib = i_f / m.bf + i_r / m.br + gmin * (vbe + vbc);
        let dit_dvbe = gif * qb_inv + (i_f - i_r) * dqbinv_dvbe;
        let dit_dvbc = -gir * qb_inv + (i_f - i_r) * dqbinv_dvbc;
        BjtOp {
            ic,
            ib,
            dic_dvbe: dit_dvbe,
            dic_dvbc: dit_dvbc - gir / m.br - gmin,
            dib_dvbe: gif / m.bf + gmin,
            dib_dvbc: gir / m.br + gmin,
            gif,
        }
    }

    /// (Ic, Ib) at the last accepted point, with the real polarity sign.
    pub fn currents(&self) -> (f64, f64) {
        let op = self.eval(self.vbe_prev, self.vbc_prev, 0.0);
        let p = self.model.polarity.sign();
        (p * op.ic, p * op.ib)
    }
}

impl Device for Bjt {
    fn name(&self) -> &str {
        &self.name
    }
    fn terminals(&self) -> &[NodeId] {
        &self.nodes
    }
    fn is_nonlinear(&self) -> bool {
        true
    }
    fn is_reactive(&self) -> bool {
        self.model.cje > 0.0 || self.model.cjc > 0.0 || self.model.tf > 0.0
    }
    fn stamp(&mut self, s: &mut Stamper) {
        let [c, b, e] = self.nodes;
        let p = self.model.polarity.sign();
        let vbe_raw = p * (s.v(b) - s.v(e));
        let vbc_raw = p * (s.v(b) - s.v(c));
        let (mut vbe, mut vbc) = (vbe_raw, vbc_raw);
        if s.iteration > 0 || !s.is_dc() {
            let nvt = self.model.nf * self.vt;
            let vc = vcrit(nvt, self.model.is);
            vbe = pnjlim(vbe, self.vbe_last, nvt, vc);
            vbc = pnjlim(vbc, self.vbc_last, self.model.nr * self.vt, vcrit(self.model.nr * self.vt, self.model.is));
        }
        if (vbe - vbe_raw).abs() > 1e-6 || (vbc - vbc_raw).abs() > 1e-6 {
            s.flag_state_change();
        }
        self.vbe_last = vbe;
        self.vbc_last = vbc;
        let op = self.eval(vbe, vbc, s.gmin);
        // Real-space controlling voltages; conductances are polarity invariant.
        let (vbe_r, vbc_r) = (p * vbe, p * vbc);
        let ic = p * op.ic;
        let ib = p * op.ib;
        let ie = -(ic + ib);
        s.terminal_current(c, ic, &[(b, e, op.dic_dvbe, vbe_r), (b, c, op.dic_dvbc, vbc_r)]);
        s.terminal_current(b, ib, &[(b, e, op.dib_dvbe, vbe_r), (b, c, op.dib_dvbc, vbc_r)]);
        s.terminal_current(
            e,
            ie,
            &[(b, e, -(op.dic_dvbe + op.dib_dvbe), vbe_r), (b, c, -(op.dic_dvbc + op.dib_dvbc), vbc_r)],
        );
        if self.is_reactive() && !s.is_dc() {
            let cbe = depletion_capacitance(self.vbe_prev, self.model.cje, 0.75, 0.33) + self.model.tf * op.gif;
            let cbc = depletion_capacitance(self.vbc_prev, self.model.cjc, 0.75, 0.33);
            s.capacitor(b, e, cbe, p * self.vbe_prev, self.icbe_prev);
            s.capacitor(b, c, cbc, p * self.vbc_prev, self.icbc_prev);
        }
    }
    fn accept(&mut self, info: &AcceptInfo) {
        let [c, b, e] = self.nodes;
        let p = self.model.polarity.sign();
        let vbe = p * (info.v(b) - info.v(e));
        let vbc = p * (info.v(b) - info.v(c));
        if self.is_reactive() {
            let op = self.eval(self.vbe_prev, self.vbc_prev, 0.0);
            let cbe = depletion_capacitance(self.vbe_prev, self.model.cje, 0.75, 0.33) + self.model.tf * op.gif;
            let cbc = depletion_capacitance(self.vbc_prev, self.model.cjc, 0.75, 0.33);
            self.icbe_prev = info.capacitor_current(cbe, p * vbe, p * self.vbe_prev, self.icbe_prev);
            self.icbc_prev = info.capacitor_current(cbc, p * vbc, p * self.vbc_prev, self.icbc_prev);
        }
        self.vbe_prev = vbe;
        self.vbc_prev = vbc;
        self.vbe_last = vbe;
        self.vbc_last = vbc;
    }
    fn reset(&mut self) {
        self.vbe_prev = 0.0;
        self.vbc_prev = 0.0;
        self.vbe_last = 0.0;
        self.vbc_last = 0.0;
        self.icbe_prev = 0.0;
        self.icbc_prev = 0.0;
    }
    fn report(&self, sol: &Solution) -> DeviceReport {
        let [c, b, e] = self.nodes;
        let p = self.model.polarity.sign();
        let op = self.eval(p * (sol.voltage(b) - sol.voltage(e)), p * (sol.voltage(b) - sol.voltage(c)), 0.0);
        let ic = p * op.ic;
        let ib = p * op.ib;
        report_from_currents(sol, &self.nodes, vec![ic, ib, -(ic + ib)])
    }
    impl_any!();
}

/// MOSFET level 1 (Shichman-Hodges) parameters.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct MosfetModel {
    pub polarity: Polarity,
    /// Threshold voltage magnitude (V).
    pub vto: f64,
    /// Transconductance parameter β = KP·W/L (A/V²).
    pub beta: f64,
    /// Channel length modulation (1/V).
    pub lambda: f64,
    pub cgs: f64,
    pub cgd: f64,
}

impl MosfetModel {
    /// Derive β from a datasheet R_DS(on) measured at `vgs`.
    pub fn from_rds_on(polarity: Polarity, vto: f64, rds_on: f64, vgs: f64, lambda: f64, cgs: f64, cgd: f64) -> Self {
        let beta = 1.0 / (rds_on * (vgs - vto).max(0.1));
        Self { polarity, vto, beta, lambda, cgs, cgd }
    }
    pub fn n_2n7000() -> Self {
        Self::from_rds_on(Polarity::N, 2.1, 1.8, 10.0, 0.02, 20e-12, 5e-12)
    }
    pub fn n_irlz44n() -> Self {
        Self::from_rds_on(Polarity::N, 1.5, 0.022, 5.0, 0.005, 1700e-12, 150e-12)
    }
    pub fn n_irf540n() -> Self {
        Self::from_rds_on(Polarity::N, 3.0, 0.044, 10.0, 0.005, 1900e-12, 100e-12)
    }
    pub fn n_ao3400() -> Self {
        Self::from_rds_on(Polarity::N, 1.05, 0.028, 4.5, 0.01, 600e-12, 60e-12)
    }
    pub fn p_ao3401() -> Self {
        Self::from_rds_on(Polarity::P, 0.9, 0.044, 4.5, 0.01, 600e-12, 80e-12)
    }
    pub fn n_bss138() -> Self {
        Self::from_rds_on(Polarity::N, 1.3, 2.0, 4.5, 0.02, 30e-12, 6e-12)
    }
}

/// Field effect transistor. Terminals: drain, gate, source (body tied to source).
#[derive(Debug, Clone)]
pub struct Mosfet {
    pub name: String,
    nodes: [NodeId; 3],
    pub model: MosfetModel,
    vgs_last: f64,
    vds_last: f64,
    vgs_prev: f64,
    vgd_prev: f64,
    icgs_prev: f64,
    icgd_prev: f64,
}

impl Mosfet {
    pub fn new(name: impl Into<String>, d: NodeId, g: NodeId, s: NodeId, model: MosfetModel) -> Self {
        Self { name: name.into(), nodes: [d, g, s], model, vgs_last: 0.0, vds_last: 0.0, vgs_prev: 0.0, vgd_prev: 0.0, icgs_prev: 0.0, icgd_prev: 0.0 }
    }

    /// Drain current (into drain, N-space) with gm and gds, for vds >= 0.
    fn eval_forward(&self, vgs: f64, vds: f64) -> (f64, f64, f64) {
        let m = &self.model;
        let vov = vgs - m.vto;
        if vov <= 0.0 {
            return (0.0, 0.0, 0.0);
        }
        let clm = 1.0 + m.lambda * vds;
        if vds < vov {
            let id = m.beta * (vov * vds - 0.5 * vds * vds) * clm;
            let gm = m.beta * vds * clm;
            let gds = m.beta * (vov - vds) * clm + m.beta * (vov * vds - 0.5 * vds * vds) * m.lambda;
            (id, gm, gds)
        } else {
            let id = 0.5 * m.beta * vov * vov * clm;
            let gm = m.beta * vov * clm;
            let gds = 0.5 * m.beta * vov * vov * m.lambda;
            (id, gm, gds)
        }
    }

    /// Full evaluation handling source/drain swap. Returns (id, dId/dVgs, dId/dVds).
    fn eval(&self, vgs: f64, vds: f64) -> (f64, f64, f64) {
        if vds >= 0.0 {
            self.eval_forward(vgs, vds)
        } else {
            // Reverse mode: roles of drain and source exchanged. vgd = vgs - vds.
            let (id, gm, gds) = self.eval_forward(vgs - vds, -vds);
            // id_rev(vgs, vds) = -id(vgs - vds, -vds)
            (-id, -gm, gm + gds)
        }
    }

    pub fn drain_current(&self) -> f64 {
        let p = self.model.polarity.sign();
        p * self.eval(self.vgs_prev, self.vgs_prev - self.vgd_prev).0
    }
}

impl Device for Mosfet {
    fn name(&self) -> &str {
        &self.name
    }
    fn terminals(&self) -> &[NodeId] {
        &self.nodes
    }
    fn is_nonlinear(&self) -> bool {
        true
    }
    fn is_reactive(&self) -> bool {
        self.model.cgs > 0.0 || self.model.cgd > 0.0
    }
    fn stamp(&mut self, s: &mut Stamper) {
        let [d, g, src] = self.nodes;
        let p = self.model.polarity.sign();
        let vgs_raw = p * (s.v(g) - s.v(src));
        let vds_raw = p * (s.v(d) - s.v(src));
        let (mut vgs, mut vds) = (vgs_raw, vds_raw);
        if s.iteration > 0 || !s.is_dc() {
            vgs = fetlim(vgs, self.vgs_last, self.model.vto);
            vds = limvds(vds, self.vds_last);
        }
        if (vgs - vgs_raw).abs() > 1e-6 || (vds - vds_raw).abs() > 1e-6 {
            s.flag_state_change();
        }
        self.vgs_last = vgs;
        self.vds_last = vds;
        let (id, gm, gds) = self.eval(vgs, vds);
        let gmin = s.gmin;
        let id_r = p * id + gmin * p * vds;
        let (vgs_r, vds_r) = (p * vgs, p * vds);
        s.terminal_current(d, id_r, &[(g, src, gm, vgs_r), (d, src, gds + gmin, vds_r)]);
        s.terminal_current(src, -id_r, &[(g, src, -gm, vgs_r), (d, src, -(gds + gmin), vds_r)]);
        if self.is_reactive() && !s.is_dc() {
            s.capacitor(g, src, self.model.cgs, p * self.vgs_prev, self.icgs_prev);
            s.capacitor(g, d, self.model.cgd, p * self.vgd_prev, self.icgd_prev);
        }
    }
    fn accept(&mut self, info: &AcceptInfo) {
        let [d, g, src] = self.nodes;
        let p = self.model.polarity.sign();
        let vgs = p * (info.v(g) - info.v(src));
        let vgd = p * (info.v(g) - info.v(d));
        if self.is_reactive() {
            self.icgs_prev = info.capacitor_current(self.model.cgs, p * vgs, p * self.vgs_prev, self.icgs_prev);
            self.icgd_prev = info.capacitor_current(self.model.cgd, p * vgd, p * self.vgd_prev, self.icgd_prev);
        }
        self.vgs_prev = vgs;
        self.vgd_prev = vgd;
        self.vgs_last = vgs;
        self.vds_last = vgs - vgd;
    }
    fn reset(&mut self) {
        self.vgs_prev = 0.0;
        self.vgd_prev = 0.0;
        self.vgs_last = 0.0;
        self.vds_last = 0.0;
        self.icgs_prev = 0.0;
        self.icgd_prev = 0.0;
    }
    fn report(&self, sol: &Solution) -> DeviceReport {
        let [d, g, src] = self.nodes;
        let p = self.model.polarity.sign();
        let vgs = p * (sol.voltage(g) - sol.voltage(src));
        let vds = p * (sol.voltage(d) - sol.voltage(src));
        let id = p * self.eval(vgs, vds).0;
        let ig = self.icgs_prev + self.icgd_prev;
        report_from_currents(sol, &self.nodes, vec![id - self.icgd_prev, ig, -id - self.icgs_prev])
    }
    impl_any!();
}
