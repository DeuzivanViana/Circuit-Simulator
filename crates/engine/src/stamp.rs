//! The [`Stamper`] gives devices a safe, ground-aware API to add their linearised
//! contribution ("stamp") to the MNA matrix and right-hand side.

use crate::circuit::{NodeId, GROUND};
use crate::matrix::DenseMatrix;

/// Numerical integration method used for reactive elements.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum IntegrationMethod {
    BackwardEuler,
    Trapezoidal,
}

/// What kind of solution is being computed.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum AnalysisMode {
    /// DC operating point. Capacitors are open, inductors are shorts. `source_factor`
    /// scales independent sources during source stepping (1.0 = full value).
    Dc { source_factor: f64 },
    /// One transient time step from `time - dt` to `time`.
    Transient { time: f64, dt: f64, method: IntegrationMethod },
}

/// Accumulates device stamps for one Newton-Raphson iteration.
pub struct Stamper<'a> {
    pub(crate) a: &'a mut DenseMatrix,
    pub(crate) b: &'a mut [f64],
    pub(crate) x: &'a [f64],
    pub(crate) num_nodes: usize,
    pub mode: AnalysisMode,
    /// Minimum conductance placed across nonlinear junctions.
    pub gmin: f64,
    /// Iteration index inside the current Newton solve (0 = first).
    pub iteration: usize,
    /// Set by devices whose internal state (e.g. supply CV/CC mode) changed this iteration;
    /// prevents the solver from declaring convergence.
    pub(crate) state_changed: bool,
}

impl<'a> Stamper<'a> {
    /// Matrix row/column of a node, `None` for ground.
    #[inline]
    fn idx(&self, node: NodeId) -> Option<usize> {
        if node == GROUND {
            None
        } else {
            Some(node - 1)
        }
    }

    /// Matrix row/column of a branch current unknown.
    #[inline]
    pub fn branch_index(&self, branch: usize) -> usize {
        self.num_nodes - 1 + branch
    }

    /// Voltage of `node` in the current Newton iterate.
    #[inline]
    pub fn v(&self, node: NodeId) -> f64 {
        match self.idx(node) {
            Some(i) => self.x[i],
            None => 0.0,
        }
    }

    /// Branch current in the current iterate.
    #[inline]
    pub fn branch_current(&self, branch: usize) -> f64 {
        self.x[self.branch_index(branch)]
    }

    pub fn is_dc(&self) -> bool {
        matches!(self.mode, AnalysisMode::Dc { .. })
    }

    /// Scale factor for independent sources (source stepping), 1.0 in transient.
    pub fn source_factor(&self) -> f64 {
        match self.mode {
            AnalysisMode::Dc { source_factor } => source_factor,
            AnalysisMode::Transient { .. } => 1.0,
        }
    }

    /// Simulation time at the end of the step being solved (0 in DC).
    pub fn time(&self) -> f64 {
        match self.mode {
            AnalysisMode::Dc { .. } => 0.0,
            AnalysisMode::Transient { time, .. } => time,
        }
    }

    /// Ask the solver for another iteration because a discrete device state changed.
    pub fn flag_state_change(&mut self) {
        self.state_changed = true;
    }

    /// Raw matrix access with ground filtering.
    #[inline]
    pub fn add_matrix(&mut self, row: Option<usize>, col: Option<usize>, value: f64) {
        if let (Some(r), Some(c)) = (row, col) {
            self.a.add(r, c, value);
        }
    }

    #[inline]
    pub fn node_row(&self, node: NodeId) -> Option<usize> {
        self.idx(node)
    }

    #[inline]
    pub fn add_rhs(&mut self, row: Option<usize>, value: f64) {
        if let Some(r) = row {
            self.b[r] += value;
        }
    }

    /// Conductance `g` between nodes `n1` and `n2`.
    #[inline]
    pub fn conductance(&mut self, n1: NodeId, n2: NodeId, g: f64) {
        let (i, j) = (self.idx(n1), self.idx(n2));
        self.add_matrix(i, i, g);
        self.add_matrix(j, j, g);
        self.add_matrix(i, j, -g);
        self.add_matrix(j, i, -g);
    }

    /// Independent current `i` flowing from `from` through the device into `to`.
    #[inline]
    pub fn current(&mut self, from: NodeId, to: NodeId, i: f64) {
        let (f, t) = (self.idx(from), self.idx(to));
        self.add_rhs(f, -i);
        self.add_rhs(t, i);
    }

    /// Voltage-controlled current source: current `gm·(V(cp)-V(cn))` flowing from `op`
    /// through the device into `on`.
    #[inline]
    pub fn transconductance(&mut self, op: NodeId, on: NodeId, cp: NodeId, cn: NodeId, gm: f64) {
        let (op, on, cp, cn) = (self.idx(op), self.idx(on), self.idx(cp), self.idx(cn));
        self.add_matrix(op, cp, gm);
        self.add_matrix(op, cn, -gm);
        self.add_matrix(on, cp, -gm);
        self.add_matrix(on, cn, gm);
    }

    /// Ideal voltage source `V(p) - V(n) = value` using branch unknown `branch`.
    /// The branch current is the current flowing into the `p` terminal, through the source,
    /// out of `n` (positive when the source absorbs power).
    pub fn voltage_source(&mut self, branch: usize, p: NodeId, n: NodeId, value: f64) {
        let k = Some(self.branch_index(branch));
        let (pi, ni) = (self.idx(p), self.idx(n));
        self.add_matrix(pi, k, 1.0);
        self.add_matrix(ni, k, -1.0);
        self.add_matrix(k, pi, 1.0);
        self.add_matrix(k, ni, -1.0);
        self.add_rhs(k, value);
    }

    /// Linearised nonlinear current `i(v)` flowing from `a` to `b` where `v = V(a)-V(b)`,
    /// given its value and derivative at the present iterate.
    #[inline]
    pub fn nonlinear_current(&mut self, a: NodeId, b: NodeId, v: f64, i: f64, g: f64) {
        self.conductance(a, b, g);
        self.current(a, b, i - g * v);
    }

    /// Stamp the linearisation of a current flowing *into the device* at `node`, where the
    /// current depends on several controlling voltages. Each term is
    /// `(ctrl_p, ctrl_n, dI/dVctrl, Vctrl_at_linearisation_point)`; `i0` is the current at
    /// that point. Used by multi-terminal nonlinear devices (BJT, MOSFET, op-amp...).
    pub fn terminal_current(&mut self, node: NodeId, i0: f64, terms: &[(NodeId, NodeId, f64, f64)]) {
        let row = self.idx(node);
        if row.is_none() {
            return;
        }
        let mut rhs = -i0;
        for &(p, n, g, v0) in terms {
            rhs += g * v0;
            let (pi, ni) = (self.idx(p), self.idx(n));
            self.add_matrix(row, pi, g);
            self.add_matrix(row, ni, -g);
        }
        self.add_rhs(row, rhs);
    }

    /// Companion model of a capacitor for the current step.
    /// Returns `(geq, ieq)` such that `i = geq·v - ieq` (current from + to -).
    pub fn capacitor_companion(&self, c: f64, v_prev: f64, i_prev: f64) -> (f64, f64) {
        match self.mode {
            AnalysisMode::Dc { .. } => (0.0, 0.0),
            AnalysisMode::Transient { dt, method, .. } => match method {
                IntegrationMethod::BackwardEuler => {
                    let g = c / dt;
                    (g, g * v_prev)
                }
                IntegrationMethod::Trapezoidal => {
                    let g = 2.0 * c / dt;
                    (g, g * v_prev + i_prev)
                }
            },
        }
    }

    /// Stamp a (possibly nonlinear) capacitor between `p` and `n` with capacitance `c`.
    pub fn capacitor(&mut self, p: NodeId, n: NodeId, c: f64, v_prev: f64, i_prev: f64) {
        let (g, ieq) = self.capacitor_companion(c, v_prev, i_prev);
        if g != 0.0 {
            self.conductance(p, n, g);
            self.current(n, p, ieq);
        }
    }
}

/// Information passed to devices when a step is accepted.
pub struct AcceptInfo<'a> {
    pub x: &'a [f64],
    pub num_nodes: usize,
    pub mode: AnalysisMode,
}

impl<'a> AcceptInfo<'a> {
    #[inline]
    pub fn v(&self, node: NodeId) -> f64 {
        if node == GROUND {
            0.0
        } else {
            self.x[node - 1]
        }
    }
    #[inline]
    pub fn branch_current(&self, branch: usize) -> f64 {
        self.x[self.num_nodes - 1 + branch]
    }
    pub fn dt(&self) -> Option<f64> {
        match self.mode {
            AnalysisMode::Transient { dt, .. } => Some(dt),
            _ => None,
        }
    }
    pub fn time(&self) -> f64 {
        match self.mode {
            AnalysisMode::Transient { time, .. } => time,
            _ => 0.0,
        }
    }
    /// Current through a capacitor at the accepted solution given its companion data.
    pub fn capacitor_current(&self, c: f64, v_now: f64, v_prev: f64, i_prev: f64) -> f64 {
        match self.mode {
            AnalysisMode::Dc { .. } => 0.0,
            AnalysisMode::Transient { dt, method, .. } => match method {
                IntegrationMethod::BackwardEuler => c / dt * (v_now - v_prev),
                IntegrationMethod::Trapezoidal => 2.0 * c / dt * (v_now - v_prev) - i_prev,
            },
        }
    }
}
