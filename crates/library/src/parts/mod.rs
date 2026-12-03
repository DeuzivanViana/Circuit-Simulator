//! Concrete component definitions.

pub mod aero;
pub mod breadboard;
mod connectors;
mod devboards;
mod radio;
mod sensors;
mod electromech;
mod ics;
mod mcu;
pub mod mechanical;
mod modules;
pub use modules::oled_color;
mod passive;
mod power;
mod semis;
mod switches;
pub use switches::{keypad_key_at, KEYPAD_KEYS};

use crate::ComponentDef;

pub fn all() -> Vec<ComponentDef> {
    let mut v = Vec::new();
    v.extend(power::defs());
    v.extend(passive::defs());
    v.extend(semis::defs());
    v.extend(ics::defs());
    v.extend(mcu::defs());
    v.extend(modules::defs());
    v.extend(switches::defs());
    v.extend(connectors::defs());
    v.extend(breadboard::defs());
    v.extend(devboards::defs());
    v.extend(radio::defs());
    v.extend(sensors::defs());
    v.extend(aero::defs());
    v.extend(electromech::defs());
    v.extend(mechanical::defs());
    v
}

/// Format helper used by summaries.
pub(crate) fn si(v: f64, unit: &str) -> String {
    cs_engine::units::format_si(v, unit).replace(' ', "")
}
