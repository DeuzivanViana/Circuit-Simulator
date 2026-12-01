//! Concrete component definitions.

mod connectors;
mod electromech;
mod ics;
mod mcu;
mod modules;
pub use modules::oled_color;
mod passive;
mod power;
mod semis;
mod switches;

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
    v.extend(electromech::defs());
    v
}

/// Format helper used by summaries.
pub(crate) fn si(v: f64, unit: &str) -> String {
    cs_engine::units::format_si(v, unit).replace(' ', "")
}
