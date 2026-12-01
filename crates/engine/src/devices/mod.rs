//! Built-in device models.
//!
//! * [`passive`]: resistor, capacitor (with ESR), inductor (with DCR), switch,
//!   potentiometer, fuse, variable resistor (LDR / NTC).
//! * [`sources`]: independent voltage / current sources with waveforms, batteries,
//!   CV/CC bench supply, constant-power style loads.
//! * [`semiconductor`]: diode/LED/zener, BJT (Ebers-Moll transport with Early effect),
//!   MOSFET (Shichman-Hodges level 1 with body diode).
//! * [`behavioral`]: op-amp, comparator, linear regulator, 555 timer, relay.
//! * [`electromech`]: DC motor, hobby servo, ESC + brushless motor.
//! * [`digital`]: microcontroller I/O pin bank used for mixed-signal co-simulation.

pub mod behavioral;
pub mod digital;
pub mod electromech;
pub mod junction;
pub mod passive;
pub mod semiconductor;
pub mod sources;

pub use behavioral::*;
pub use digital::*;
pub use electromech::*;
pub use passive::*;
pub use semiconductor::*;
pub use sources::*;
