//! # cs_project
//!
//! The bench model (boards as simulation groups, parts, traces, wires), netlist
//! extraction, the real-time co-simulation runtime and its worker thread.

pub mod assembly;
pub mod drc;
pub mod examples;
pub mod mechanics;
pub mod model;
pub mod netlist;
pub mod radio;
pub mod router;
pub mod runtime;
pub mod worker;

pub use model::*;
pub use runtime::{DisplayFrame, FirmwareStore, Layout, PartState, SimRuntime, Snapshot};
pub use worker::{Command, SimWorker};
