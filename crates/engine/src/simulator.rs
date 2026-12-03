//! Analysis driver: Newton-Raphson solver, DC operating point and transient stepping.

use crate::circuit::{Circuit, DeviceId, NodeId, GROUND};
use crate::device::{Device, DeviceReport};
use crate::matrix::{DenseLu, DenseMatrix, LinearSolver};
use crate::stamp::{AcceptInfo, AnalysisMode, IntegrationMethod, Stamper};

/// Tolerances and limits (names follow SPICE `.options`).
#[derive(Debug, Clone)]
pub struct SimulatorOptions {
    pub reltol: f64,
    /// Absolute voltage tolerance (V).
    pub vntol: f64,
    /// Absolute current tolerance (A).
    pub abstol: f64,
    /// Conductance from every node to ground; keeps floating nets solvable.
    pub gmin_node: f64,
    /// Conductance across nonlinear junctions.
    pub gmin: f64,
    pub max_iter_dc: usize,
    pub max_iter_tran: usize,
    pub method: IntegrationMethod,
    /// Smallest step the transient driver may take before giving up (s).
    pub min_step: f64,
    /// Once a dynamic circuit has settled, [`Simulator::advance_to`] stops solving and
    /// catches up with one step of at most this length (s). Slow drifts are therefore
    /// still integrated, just with larger steps.
    pub max_quiet_step: f64,
}

impl Default for SimulatorOptions {
    fn default() -> Self {
        Self {
            reltol: 1e-3,
            vntol: 1e-6,
            abstol: 1e-12,
            gmin_node: 1e-12,
            gmin: 1e-12,
            max_iter_dc: 150,
            max_iter_tran: 60,
            method: IntegrationMethod::Trapezoidal,
            min_step: 1e-15,
            max_quiet_step: 1e-3,
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub enum SimError {
    /// Matrix singular at the given unknown (usually a loop of voltage sources or an
    /// inductor/voltage-source loop).
    Singular { unknown: String },
    /// Newton-Raphson did not converge.
    NoConvergence { time: f64 },
    /// Step size underflow in transient analysis.
    TimestepTooSmall { time: f64 },
}

impl std::fmt::Display for SimError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            SimError::Singular { unknown } => write!(f, "singular matrix at {unknown} (check for floating sources or source loops)"),
            SimError::NoConvergence { time } => write!(f, "Newton-Raphson failed to converge at t = {time:e} s"),
            SimError::TimestepTooSmall { time } => write!(f, "time step too small at t = {time:e} s"),
        }
    }
}

impl std::error::Error for SimError {}

/// A solved operating point: node voltages followed by branch currents.
#[derive(Debug, Clone, Default)]
pub struct Solution {
    pub x: Vec<f64>,
    pub num_nodes: usize,
    pub time: f64,
}

impl Solution {
    #[inline]
    pub fn voltage(&self, node: NodeId) -> f64 {
        if node == GROUND || node > self.x.len() {
            0.0
        } else {
            self.x[node - 1]
        }
    }

    #[inline]
    pub fn branch_current(&self, branch: usize) -> f64 {
        self.x.get(self.num_nodes - 1 + branch).copied().unwrap_or(0.0)
    }
}

/// Owns a [`Circuit`] and advances its state.
pub struct Simulator {
    circuit: Circuit,
    options: SimulatorOptions,
    num_nodes: usize,
    num_branches: usize,
    matrix: DenseMatrix,
    rhs: Vec<f64>,
    solver: Box<dyn LinearSolver>,
    solution: Solution,
    discontinuity: bool,
    nonlinear: bool,
    dynamic: bool,
    time_varying: bool,
    /// An external input changed smoothly (knob, rotor speed): solve, keep the method.
    touched: bool,
    /// Consecutive accepted steps whose solution did not move (steady state detection).
    quiet_steps: u32,
    last_solve_time: f64,
    /// Statistics: total Newton iterations performed.
    pub newton_iterations: u64,
    /// Statistics: accepted transient steps.
    pub accepted_steps: u64,
    /// First branch and branch count of every device (for disabling it).
    branch_ranges: Vec<(usize, usize)>,
    /// Devices taken out of the circuit (a component that failed open).
    disabled: Vec<bool>,
    /// Extra resistances between nodes (a component that failed short).
    shorts: Vec<(NodeId, NodeId, f64)>,
}

impl Simulator {
    pub fn new(mut circuit: Circuit, options: SimulatorOptions) -> Self {
        let mut next_node = circuit.node_count();
        let mut next_branch = 0;
        let mut branch_ranges = Vec::with_capacity(circuit.devices.len());
        for d in circuit.devices.iter_mut() {
            d.assign_indices(next_node, next_branch);
            next_node += d.internal_node_count();
            branch_ranges.push((next_branch, d.branch_count()));
            next_branch += d.branch_count();
        }
        let device_count = circuit.devices.len();
        // Internal nodes need names too.
        let external = circuit.node_count();
        for i in external..next_node {
            circuit.add_node(format!("#int{i}"));
        }
        let num_nodes = circuit.node_count();
        let n = num_nodes - 1 + next_branch;
        let nonlinear = circuit.devices.iter().any(|d| d.is_nonlinear());
        let dynamic = circuit.devices.iter().any(|d| d.is_reactive() || d.is_time_varying());
        let time_varying = circuit.devices.iter().any(|d| d.is_time_varying());
        Self {
            circuit,
            options,
            num_nodes,
            num_branches: next_branch,
            matrix: DenseMatrix::new(n),
            rhs: vec![0.0; n],
            solver: Box::new(DenseLu::default()),
            solution: Solution { x: vec![0.0; n], num_nodes, time: 0.0 },
            discontinuity: true,
            nonlinear,
            dynamic,
            time_varying,
            touched: true,
            quiet_steps: 0,
            last_solve_time: 0.0,
            newton_iterations: 0,
            accepted_steps: 0,
            branch_ranges,
            disabled: vec![false; device_count],
            shorts: Vec::new(),
        }
    }

    /// Take a device out of the circuit, as if it had failed open (burnt resistor, LED
    /// with a broken bond wire, dead chip). Its branch currents are forced to zero.
    pub fn disable_device(&mut self, id: DeviceId) {
        if let Some(d) = self.disabled.get_mut(id.0) {
            *d = true;
            self.discontinuity = true;
        }
    }

    pub fn is_disabled(&self, id: DeviceId) -> bool {
        self.disabled.get(id.0).copied().unwrap_or(false)
    }

    /// Add a resistance between two nodes, as if a component had failed short (punched
    /// through electrolytic, shorted transistor junction).
    pub fn add_short(&mut self, a: NodeId, b: NodeId, ohms: f64) {
        self.shorts.push((a, b, ohms.max(1e-3)));
        self.discontinuity = true;
    }

    pub fn circuit(&self) -> &Circuit {
        &self.circuit
    }

    pub fn options(&self) -> &SimulatorOptions {
        &self.options
    }

    pub fn solution(&self) -> &Solution {
        &self.solution
    }

    pub fn time(&self) -> f64 {
        self.solution.time
    }

    pub fn unknown_count(&self) -> usize {
        self.matrix.size()
    }

    pub fn branch_count(&self) -> usize {
        self.num_branches
    }

    pub fn voltage(&self, node: NodeId) -> f64 {
        self.solution.voltage(node)
    }

    /// Typed mutable access to a device (e.g. to flip a switch). Marks a discontinuity.
    pub fn device_mut<T: Device>(&mut self, id: DeviceId) -> Option<&mut T> {
        self.discontinuity = true;
        self.circuit.devices.get_mut(id.0)?.as_any_mut().downcast_mut::<T>()
    }

    /// Typed mutable access for smooth changes (knob position, rotor speed written by a
    /// mechanics solver). Forces a solve but keeps the integration method.
    pub fn device_mut_smooth<T: Device>(&mut self, id: DeviceId) -> Option<&mut T> {
        self.touched = true;
        self.quiet_steps = 0;
        self.circuit.devices.get_mut(id.0)?.as_any_mut().downcast_mut::<T>()
    }

    /// Typed mutable access for state that does not affect the electrical stamp (a servo
    /// horn angle written back by a mechanics solver). Does not force a solve.
    pub fn device_mut_quiet<T: Device>(&mut self, id: DeviceId) -> Option<&mut T> {
        self.circuit.devices.get_mut(id.0)?.as_any_mut().downcast_mut::<T>()
    }

    pub fn device<T: Device>(&self, id: DeviceId) -> Option<&T> {
        self.circuit.devices.get(id.0)?.as_any().downcast_ref::<T>()
    }

    pub fn report(&self, id: DeviceId) -> DeviceReport {
        let d = &self.circuit.devices[id.0];
        if self.disabled[id.0] {
            return DeviceReport { terminal_currents: vec![0.0; d.terminals().len()], power: 0.0, extra: Vec::new() };
        }
        d.report(&self.solution)
    }

    /// Tell the solver that an external input changed abruptly (switch, MCU pin...).
    /// The next step uses backward Euler, which does not ring on discontinuities.
    pub fn mark_discontinuity(&mut self) {
        self.discontinuity = true;
    }

    /// True when the next transient step could produce a different solution.
    pub fn needs_solve(&self) -> bool {
        self.discontinuity || self.touched || (self.dynamic && !self.is_settled())
    }

    /// Steady state reached: the last accepted steps did not change the solution, no
    /// source varies with time and every device reports no hidden internal motion.
    /// Stepping such a circuit reproduces the same solution, so it can be skipped.
    pub fn is_settled(&self) -> bool {
        self.quiet_steps >= 3 && !self.time_varying && !self.discontinuity && !self.touched && self.circuit.devices.iter().all(|d| d.is_settled())
    }

    /// Reset all device states and the solution to the power-off condition (t = 0).
    pub fn reset(&mut self) {
        for d in self.circuit.devices.iter_mut() {
            d.reset();
        }
        self.solution.x.iter_mut().for_each(|v| *v = 0.0);
        self.solution.time = 0.0;
        self.discontinuity = true;
        self.quiet_steps = 0;
        self.accepted_steps = 0;
    }

    fn unknown_name(&self, index: usize) -> String {
        if index < self.num_nodes - 1 {
            format!("node '{}'", self.circuit.node_name(index + 1))
        } else {
            format!("branch #{}", index - (self.num_nodes - 1))
        }
    }

    /// Newton-Raphson iteration. Returns the converged unknown vector.
    fn newton(&mut self, mode: AnalysisMode, max_iter: usize, extra_gmin: f64) -> Result<Vec<f64>, SimError> {
        let mut x = self.solution.x.clone();
        let n = x.len();
        let time = match mode {
            AnalysisMode::Transient { time, .. } => time,
            _ => 0.0,
        };
        for iteration in 0..max_iter {
            self.matrix.clear();
            self.rhs.iter_mut().for_each(|v| *v = 0.0);
            let state_changed;
            {
                let mut st = Stamper {
                    a: &mut self.matrix,
                    b: &mut self.rhs,
                    x: &x,
                    num_nodes: self.num_nodes,
                    mode,
                    gmin: self.options.gmin + extra_gmin,
                    iteration,
                    state_changed: false,
                };
                for (i, d) in self.circuit.devices.iter_mut().enumerate() {
                    if self.disabled[i] {
                        // Open circuit: no stamp, its branch currents pinned to zero.
                        let (first, count) = self.branch_ranges[i];
                        for b in first..first + count {
                            let r = st.branch_index(b);
                            st.add_matrix(Some(r), Some(r), 1.0);
                        }
                        continue;
                    }
                    d.stamp(&mut st);
                }
                for &(a, b, r) in &self.shorts {
                    st.conductance(a, b, 1.0 / r);
                }
                state_changed = st.state_changed;
            }
            let g_node = self.options.gmin_node + extra_gmin;
            for i in 0..(self.num_nodes - 1) {
                self.matrix.add(i, i, g_node);
            }
            let mut new_x = self.rhs.clone();
            self.solver
                .solve(&self.matrix, &mut new_x)
                .map_err(|e| SimError::Singular { unknown: self.unknown_name(e.column) })?;
            self.newton_iterations += 1;
            if new_x.iter().any(|v| !v.is_finite()) {
                return Err(SimError::NoConvergence { time });
            }
            let mut converged = true;
            for i in 0..n {
                let tol_abs = if i < self.num_nodes - 1 { self.options.vntol } else { self.options.abstol };
                let tol = self.options.reltol * new_x[i].abs().max(x[i].abs()) + tol_abs;
                if (new_x[i] - x[i]).abs() > tol {
                    converged = false;
                    break;
                }
            }
            x = new_x;
            if !self.nonlinear && !state_changed {
                return Ok(x);
            }
            if converged && iteration > 0 && !state_changed {
                return Ok(x);
            }
        }
        Err(SimError::NoConvergence { time })
    }

    fn accept(&mut self, x: Vec<f64>, mode: AnalysisMode) {
        {
            let info = AcceptInfo { x: &x, num_nodes: self.num_nodes, mode };
            for d in self.circuit.devices.iter_mut() {
                d.accept(&info);
            }
        }
        for d in self.circuit.devices.iter_mut() {
            if d.take_event() {
                self.discontinuity = true;
            }
        }
        if let AnalysisMode::Transient { .. } = mode {
            let nn = self.num_nodes - 1;
            let quiet = x.iter().zip(&self.solution.x).enumerate().all(|(i, (a, b))| {
                let abs = if i < nn { self.options.vntol } else { 1e-9 };
                (a - b).abs() <= 0.05 * (self.options.reltol * a.abs().max(b.abs()) + abs)
            });
            self.quiet_steps = if quiet { self.quiet_steps.saturating_add(1) } else { 0 };
            self.touched = false;
        }
        self.solution.x = x;
        if let AnalysisMode::Transient { time, .. } = mode {
            self.solution.time = time;
        }
        self.last_solve_time = self.solution.time;
    }

    /// Compute the DC operating point (capacitors open, inductors shorted) and make it
    /// the initial condition for a following transient analysis.
    pub fn dc_operating_point(&mut self) -> Result<&Solution, SimError> {
        let max_iter = self.options.max_iter_dc;
        let full = AnalysisMode::Dc { source_factor: 1.0 };
        let result = match self.newton(full, max_iter, 0.0) {
            Ok(x) => Ok(x),
            Err(SimError::Singular { unknown }) => return Err(SimError::Singular { unknown }),
            Err(_) => self.gmin_stepping().or_else(|_| self.source_stepping()),
        };
        let x = result?;
        self.accept(x, full);
        self.discontinuity = true;
        Ok(&self.solution)
    }

    fn gmin_stepping(&mut self) -> Result<Vec<f64>, SimError> {
        let saved = self.solution.x.clone();
        let mut gmin = 1e-2;
        while gmin > 1e-13 {
            let x = self.newton(AnalysisMode::Dc { source_factor: 1.0 }, self.options.max_iter_dc, gmin)?;
            self.solution.x = x;
            gmin /= 10.0;
        }
        let r = self.newton(AnalysisMode::Dc { source_factor: 1.0 }, self.options.max_iter_dc, 0.0);
        if r.is_err() {
            self.solution.x = saved;
        }
        r
    }

    fn source_stepping(&mut self) -> Result<Vec<f64>, SimError> {
        self.solution.x.iter_mut().for_each(|v| *v = 0.0);
        let mut factor: f64 = 0.0;
        let mut step: f64 = 0.05;
        while factor < 1.0 {
            let next = (factor + step).min(1.0);
            match self.newton(AnalysisMode::Dc { source_factor: next }, self.options.max_iter_dc, 0.0) {
                Ok(x) => {
                    self.solution.x = x;
                    factor = next;
                    step = (step * 1.5).min(0.25);
                }
                Err(e) => {
                    step /= 4.0;
                    if step < 1e-6 {
                        return Err(e);
                    }
                }
            }
        }
        Ok(self.solution.x.clone())
    }

    /// Earliest device breakpoint after the current time.
    fn next_breakpoint(&self) -> Option<f64> {
        let t = self.solution.time;
        self.circuit.devices.iter().filter_map(|d| d.next_breakpoint(t)).filter(|bp| *bp > t).reduce(f64::min)
    }

    /// Advance the transient solution by up to `dt` seconds. Returns the step actually taken
    /// (smaller if a breakpoint was hit or the step had to be reduced to converge).
    pub fn step(&mut self, dt: f64) -> Result<f64, SimError> {
        let mut h = dt;
        let mut hit_breakpoint = false;
        if let Some(bp) = self.next_breakpoint() {
            let until = bp - self.solution.time;
            if until <= h * (1.0 + 1e-9) {
                h = until.max(self.options.min_step);
                hit_breakpoint = true;
            }
        }
        let mut retries = 0;
        loop {
            let method = if self.discontinuity { IntegrationMethod::BackwardEuler } else { self.options.method };
            let mode = AnalysisMode::Transient { time: self.solution.time + h, dt: h, method };
            match self.newton(mode, self.options.max_iter_tran, 0.0) {
                Ok(x) => {
                    self.discontinuity = hit_breakpoint;
                    self.accept(x, mode);
                    self.accepted_steps += 1;
                    return Ok(h);
                }
                Err(SimError::Singular { unknown }) => return Err(SimError::Singular { unknown }),
                Err(_) => {
                    h /= 8.0;
                    hit_breakpoint = false;
                    retries += 1;
                    self.discontinuity = true;
                    if h < self.options.min_step || retries > 30 {
                        return Err(SimError::TimestepTooSmall { time: self.solution.time });
                    }
                }
            }
        }
    }

    /// Advance exactly to `t_end` using steps no larger than `max_step`.
    /// `on_step` is invoked after every accepted step.
    pub fn run_until(
        &mut self,
        t_end: f64,
        max_step: f64,
        mut on_step: impl FnMut(&Simulator),
    ) -> Result<(), SimError> {
        while self.solution.time < t_end - 1e-15 {
            let remaining = t_end - self.solution.time;
            let h = max_step.min(remaining);
            self.step(h)?;
            on_step(self);
        }
        Ok(())
    }

    /// Advance to `t_end`, skipping work while nothing can change: a static circuit
    /// with no new input is not solved at all, and a settled dynamic circuit is caught
    /// up with one larger step every `max_quiet_step` (which also verifies that it is
    /// still settled).
    pub fn advance_to(&mut self, t_end: f64, max_step: f64) -> Result<(), SimError> {
        let idle = !self.discontinuity && !self.touched && (!self.dynamic || self.is_settled());
        if idle && self.accepted_steps > 0 && self.next_breakpoint().map_or(true, |bp| bp > t_end) {
            if !self.dynamic || t_end - self.last_solve_time < self.options.max_quiet_step {
                self.solution.time = t_end.max(self.solution.time);
                return Ok(());
            }
            self.solution.time = self.last_solve_time;
            self.step(t_end - self.last_solve_time)?;
        }
        self.run_until(t_end, max_step, |_| {})
    }
}
