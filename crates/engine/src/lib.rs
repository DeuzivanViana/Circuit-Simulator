//! # cs_engine
//!
//! A SPICE-like analog circuit simulation engine based on Modified Nodal Analysis (MNA).
//!
//! * DC operating point with Newton-Raphson, junction voltage limiting, gmin stepping
//!   and source stepping as convergence aids.
//! * Transient analysis using trapezoidal integration (backward Euler on the first step
//!   after every discontinuity) with automatic step halving on convergence failure.
//! * An open [`Device`] trait: every component model (resistor, BJT, MCU pin bank, ...)
//!   only has to know how to *stamp* its linearised contribution into the MNA system.
//!
//! Node `0` is always ground ([`GROUND`]).

pub mod circuit;
pub mod device;
pub mod devices;
pub mod matrix;
pub mod simulator;
pub mod spice;
pub mod stamp;
pub mod units;

pub use circuit::{Circuit, DeviceId, NodeId, GROUND};
pub use device::{Device, DeviceReport};
pub use simulator::{SimError, Simulator, SimulatorOptions, Solution};
pub use stamp::{AnalysisMode, IntegrationMethod, Stamper};

/// Thermal voltage kT/q at the given temperature in Kelvin.
pub fn thermal_voltage(temp_k: f64) -> f64 {
    const K_BOLTZMANN: f64 = 1.380_649e-23;
    const Q_ELECTRON: f64 = 1.602_176_634e-19;
    K_BOLTZMANN * temp_k / Q_ELECTRON
}

/// Nominal simulation temperature (27 °C, the SPICE default).
pub const NOMINAL_TEMP_K: f64 = 300.15;
