//! The [`Device`] trait implemented by every component model.

use std::any::Any;

use crate::circuit::NodeId;
use crate::simulator::Solution;
use crate::stamp::{AcceptInfo, Stamper};

/// Electrical summary of a device at a solution point.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct DeviceReport {
    /// Current flowing *into* the device at each external terminal (A).
    pub terminal_currents: Vec<f64>,
    /// Power dissipated (positive) or delivered (negative) by the device (W).
    pub power: f64,
    /// Optional device specific quantities, e.g. ("brightness", 0.8).
    pub extra: Vec<(&'static str, f64)>,
}

/// A circuit element that can stamp itself into the MNA system.
///
/// Lifecycle per analysis point:
/// 1. `stamp` is called once per Newton iteration with the present iterate.
/// 2. After convergence `accept` is called so the device can update its history
///    (capacitor voltage, inductor current, digital state...).
pub trait Device: Send + Any {
    fn name(&self) -> &str;

    /// External terminals in a device specific order (e.g. diode: anode, cathode).
    fn terminals(&self) -> &[NodeId];

    /// Number of private nodes this device needs (e.g. a diode's series resistance).
    fn internal_node_count(&self) -> usize {
        0
    }

    /// Number of extra current unknowns (voltage sources, inductors, ...).
    fn branch_count(&self) -> usize {
        0
    }

    /// Called once before analysis with the first internal node id and first branch index.
    fn assign_indices(&mut self, _first_internal_node: NodeId, _first_branch: usize) {}

    /// True if the stamp depends on the solution (requires Newton iterations).
    fn is_nonlinear(&self) -> bool {
        false
    }

    /// True if the device has memory (capacitance, inductance).
    fn is_reactive(&self) -> bool {
        false
    }

    /// True if the device output changes with time by itself (e.g. sine source).
    fn is_time_varying(&self) -> bool {
        false
    }

    /// Add the linearised contribution for the present Newton iterate.
    fn stamp(&mut self, s: &mut Stamper);

    /// Called after a converged solution was accepted.
    fn accept(&mut self, _info: &AcceptInfo) {}

    /// Polled after `accept`: return true (once) if a discrete internal state changed
    /// (relay contact, 555 flip-flop, fuse blown...). The next step then restarts the
    /// integrator with backward Euler.
    fn take_event(&mut self) -> bool {
        false
    }

    /// Earliest time strictly after `time` at which the device has a discontinuity
    /// (pulse edge, ...). The transient driver will not step across it.
    fn next_breakpoint(&self, _time: f64) -> Option<f64> {
        None
    }

    /// False while the device changes internal state that is not visible in the node
    /// voltages (a servo horn travelling at constant current, a fuse heating up...).
    /// Used by steady-state detection to decide whether steps can be skipped.
    fn is_settled(&self) -> bool {
        true
    }

    /// Reset dynamic state to power-on conditions.
    fn reset(&mut self) {}

    /// Terminal currents / power at a solution.
    fn report(&self, solution: &Solution) -> DeviceReport;

    fn as_any(&self) -> &dyn Any;
    fn as_any_mut(&mut self) -> &mut dyn Any;
}

/// Implements `as_any` / `as_any_mut` boilerplate.
#[macro_export]
macro_rules! impl_any {
    () => {
        fn as_any(&self) -> &dyn std::any::Any {
            self
        }
        fn as_any_mut(&mut self) -> &mut dyn std::any::Any {
            self
        }
    };
}

/// Helper to build a report from terminal currents and node voltages.
pub fn report_from_currents(solution: &Solution, terminals: &[NodeId], currents: Vec<f64>) -> DeviceReport {
    let power = terminals.iter().zip(&currents).map(|(n, i)| solution.voltage(*n) * i).sum();
    DeviceReport { terminal_currents: currents, power, extra: Vec::new() }
}
