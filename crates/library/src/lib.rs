//! # cs_library
//!
//! Every component is a [`ComponentDef`]: a set of user-selectable parameters
//! (value, tolerance, package, part number...), a function producing its physical
//! footprint and 3D body in real millimetres, and a function that builds its electrical
//! model into a [`cs_engine::Circuit`].
//!
//! Adding a component = writing one `ComponentDef` and registering it in
//! [`Library::standard`]. Nothing else in the application needs to change.

pub mod geometry;
pub mod models;
pub mod parts;

use std::collections::{BTreeMap, HashMap, HashSet};

use cs_engine::{Circuit, DeviceId, NodeId};
use serde::{Deserialize, Serialize};

pub use geometry::*;

/// Library section used by the GUI browser.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
pub enum Category {
    Passive,
    Semiconductor,
    Integrated,
    Microcontroller,
    Power,
    Connector,
    Switch,
    Electromechanical,
    Display,
    Instrument,
    /// Shapes, wheels and gears (no electrical model).
    Mechanical,
}

impl Category {
    pub const ALL: [Category; 11] = [
        Category::Power,
        Category::Passive,
        Category::Semiconductor,
        Category::Integrated,
        Category::Microcontroller,
        Category::Display,
        Category::Switch,
        Category::Connector,
        Category::Electromechanical,
        Category::Mechanical,
        Category::Instrument,
    ];
    pub fn label(self) -> &'static str {
        match self {
            Category::Passive => "Passives",
            Category::Semiconductor => "Semiconductors",
            Category::Integrated => "ICs",
            Category::Microcontroller => "Microcontrollers",
            Category::Power => "Power",
            Category::Connector => "Connectors",
            Category::Switch => "Switches",
            Category::Electromechanical => "Motors & Relays",
            Category::Display => "Displays",
            Category::Instrument => "Instruments",
            Category::Mechanical => "Mechanics & shapes",
        }
    }
}

/// A parameter value chosen by the user.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum ParamValue {
    Choice(String),
    Number(f64),
    Bool(bool),
}

impl ParamValue {
    pub fn as_str(&self) -> &str {
        match self {
            ParamValue::Choice(s) => s,
            _ => "",
        }
    }
    pub fn as_f64(&self) -> f64 {
        match self {
            ParamValue::Number(v) => *v,
            ParamValue::Bool(b) => f64::from(u8::from(*b)),
            ParamValue::Choice(s) => cs_engine::units::parse_value(s).unwrap_or(0.0),
        }
    }
    pub fn as_bool(&self) -> bool {
        match self {
            ParamValue::Bool(b) => *b,
            ParamValue::Number(v) => *v != 0.0,
            ParamValue::Choice(s) => s == "true",
        }
    }
}

/// Parameter values keyed by [`ParamSpec::key`].
pub type Params = BTreeMap<String, ParamValue>;

/// Kind of editor shown for a parameter.
#[derive(Debug, Clone, PartialEq)]
pub enum ParamKind {
    Choice(Vec<String>),
    /// Engineering value with unit, optionally snapped to a preferred number series.
    Value { unit: &'static str, series: Option<cs_engine::units::ESeries>, min: f64, max: f64 },
    /// Plain number with step (sliders: light level, voltage set-point...).
    Number { unit: &'static str, min: f64, max: f64, step: f64 },
    Bool,
}

#[derive(Debug, Clone, PartialEq)]
pub struct ParamSpec {
    pub key: &'static str,
    pub label: &'static str,
    pub kind: ParamKind,
    pub default: ParamValue,
    /// Editable while the simulation runs (knob, slider, set-point).
    pub live: bool,
}

impl ParamSpec {
    pub fn choice(key: &'static str, label: &'static str, options: &[&str], default: &str) -> Self {
        Self { key, label, kind: ParamKind::Choice(options.iter().map(|s| s.to_string()).collect()), default: ParamValue::Choice(default.into()), live: false }
    }
    pub fn value(key: &'static str, label: &'static str, unit: &'static str, series: Option<cs_engine::units::ESeries>, min: f64, max: f64, default: f64) -> Self {
        Self { key, label, kind: ParamKind::Value { unit, series, min, max }, default: ParamValue::Number(default), live: false }
    }
    pub fn number(key: &'static str, label: &'static str, unit: &'static str, min: f64, max: f64, step: f64, default: f64) -> Self {
        Self { key, label, kind: ParamKind::Number { unit, min, max, step }, default: ParamValue::Number(default), live: false }
    }
    pub fn boolean(key: &'static str, label: &'static str, default: bool) -> Self {
        Self { key, label, kind: ParamKind::Bool, default: ParamValue::Bool(default), live: false }
    }
    pub fn live(mut self) -> Self {
        self.live = true;
        self
    }
}

/// How the user interacts with a placed component during simulation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Interaction {
    None,
    /// Pressed while the mouse button is held.
    Momentary,
    /// Click toggles.
    Toggle,
    /// Live parameter edited with the scroll wheel (pot position, light level...).
    Knob(&'static str),
    /// Matrix keypad: the key under the cursor is held while the mouse button is.
    Keypad,
}

/// Runtime hooks produced while building the electrical model.
#[derive(Debug, Clone)]
pub enum Binding {
    Led { device: DeviceId, color: [u8; 3], nominal_current: f64 },
    Switch { device: DeviceId },
    /// Two internal switches of a SPDT (index 0 = A-common, 1 = B-common).
    Spdt { a: DeviceId, b: DeviceId },
    Pot { device: DeviceId },
    VariableResistor { device: DeviceId, curve: ResistanceCurve },
    Mcu { kind: cs_avr::McuKind, bank: DeviceId, pins: Vec<u8>, vcc: NodeId, gnd: NodeId },
    Oled { vcc: NodeId, gnd: NodeId, sda: NodeId, scl: NodeId, address: u8, height: usize, load: DeviceId },
    /// HD44780 16×2 LCD on a PCF8574 I²C backpack (`load` is the logic + backlight supply).
    Lcd { vcc: NodeId, gnd: NodeId, sda: NodeId, scl: NodeId, address: u8, load: DeviceId },
    /// Matrix keypad contacts in key order (row-major).
    Keypad { keys: Vec<DeviceId> },
    BenchSupply { device: DeviceId },
    Source { device: DeviceId },
    Motor { device: DeviceId },
    Servo { device: DeviceId },
    Esc { device: DeviceId },
    Relay { device: DeviceId },
    Buzzer { device: DeviceId, nominal_current: f64 },
    Fuse { device: DeviceId },
    /// ASK/OOK radio transmitter: the carrier is on while `data` is high (and powered).
    RfTx { data: NodeId, vcc: NodeId, gnd: NodeId, mhz: f64 },
    /// ASK/OOK superheterodyne receiver: drives pin 0 of `bank` with the demodulated
    /// carrier of any transmitter on the same frequency.
    RfRx { bank: DeviceId, vcc: NodeId, gnd: NodeId, mhz: f64, noise: bool },
    /// 6-axis IMU (MPU-6050) on an I²C bus; readings come from the rigid body it is on.
    Imu { vcc: NodeId, gnd: NodeId, sda: NodeId, scl: NodeId, address: u8 },
    /// Radio-control receiver: PPM sum on pin 0 of `bank`, sticks from the keyboard or
    /// a gamepad.
    RcReceiver { bank: DeviceId, vcc: NodeId, gnd: NodeId },
    /// Absolute maximum ratings used for warnings (and component damage).
    Rating { device: DeviceId, what: RatingKind, limit: f64 },
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum ResistanceCurve {
    /// LDR: R = r10 · (lux/10)^-gamma
    Ldr { r10: f64, gamma: f64 },
    /// NTC: R = r25 · exp(B (1/T - 1/298.15))
    Ntc { r25: f64, beta: f64 },
}

impl ResistanceCurve {
    pub fn resistance(&self, control: f64) -> f64 {
        match *self {
            ResistanceCurve::Ldr { r10, gamma } => (r10 * (control.max(0.01) / 10.0).powf(-gamma)).clamp(50.0, 2e6),
            ResistanceCurve::Ntc { r25, beta } => r25 * (beta * (1.0 / (control + 273.15) - 1.0 / 298.15)).exp(),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RatingKind {
    /// Dissipated power (W).
    Power,
    /// Current through terminal 0 (A).
    Current,
    /// Reverse voltage across terminals 0-1 must stay below the limit (electrolytics).
    ReverseVoltage,
    /// Voltage across terminals 0-1 (V).
    Voltage,
    /// Largest current into any I/O pin of a digital bank (terminals 2..) (A).
    PinCurrent,
}

/// Global options affecting model building.
#[derive(Debug, Clone)]
pub struct BuildSettings {
    /// Apply manufacturing tolerances (each instance gets a deterministic random value
    /// within its tolerance band).
    pub apply_tolerances: bool,
}

impl Default for BuildSettings {
    fn default() -> Self {
        Self { apply_tolerances: false }
    }
}

/// Context passed to a component's electrical builder.
pub struct BuildCtx<'a> {
    pub circuit: &'a mut Circuit,
    pub refdes: &'a str,
    /// Pad name -> net name. Net nodes are created lazily, so nets nobody touches never
    /// enlarge the matrix. The net name "0" is the ground reference.
    pins: &'a HashMap<String, String>,
    /// Pads whose net connects to nothing else (builders may skip modelling them).
    floating: Option<&'a HashSet<String>>,
    pub bindings: Vec<Binding>,
    pub settings: &'a BuildSettings,
    /// Stable per-instance seed (for tolerances).
    pub seed: u64,
}

impl<'a> BuildCtx<'a> {
    pub fn new(circuit: &'a mut Circuit, refdes: &'a str, pins: &'a HashMap<String, String>, settings: &'a BuildSettings, seed: u64) -> Self {
        Self { circuit, refdes, pins, floating: None, bindings: Vec::new(), settings, seed }
    }

    /// Declare which pads are unconnected (see [`BuildCtx::is_floating`]).
    pub fn with_floating(mut self, floating: &'a HashSet<String>) -> Self {
        self.floating = Some(floating);
        self
    }

    /// Node connected to the pad with this name. Missing pads get a private node.
    pub fn pin(&mut self, pad: &str) -> NodeId {
        match self.pins.get(pad) {
            Some(net) => self.circuit.node(net),
            None => {
                let name = format!("{}.{}", self.refdes, pad);
                self.circuit.node(&name)
            }
        }
    }

    /// True when the pad's net has no other connection. Builders of many-pin parts
    /// (MCUs) leave such pins out of the matrix.
    pub fn is_floating(&self, pad: &str) -> bool {
        self.floating.map_or(false, |f| f.contains(pad))
    }

    /// A private internal node for this component.
    pub fn internal(&mut self, suffix: &str) -> NodeId {
        let name = format!("{}#{}", self.refdes, suffix);
        self.circuit.add_node(name)
    }

    pub fn name(&self, suffix: &str) -> String {
        if suffix.is_empty() {
            self.refdes.to_string()
        } else {
            format!("{}.{}", self.refdes, suffix)
        }
    }

    pub fn bind(&mut self, b: Binding) {
        self.bindings.push(b);
    }

    /// Value with manufacturing tolerance applied (if enabled), uniformly in ±tol.
    pub fn toleranced(&self, nominal: f64, tol_fraction: f64) -> f64 {
        if !self.settings.apply_tolerances || tol_fraction <= 0.0 {
            return nominal;
        }
        let mut x = self.seed ^ 0x9E37_79B9_7F4A_7C15;
        x ^= x >> 33;
        x = x.wrapping_mul(0xff51_afd7_ed55_8ccd);
        x ^= x >> 33;
        let u = (x % 1_000_000) as f64 / 1_000_000.0 * 2.0 - 1.0;
        nominal * (1.0 + u * tol_fraction)
    }
}

/// Definition of a component type.
pub struct ComponentDef {
    pub id: &'static str,
    pub name: &'static str,
    pub category: Category,
    pub description: &'static str,
    /// Reference designator prefix (R, C, U, ...).
    pub prefix: &'static str,
    pub params: fn() -> Vec<ParamSpec>,
    pub footprint: fn(&Params) -> Footprint,
    pub build: fn(&Params, &mut BuildCtx),
    pub summary: fn(&Params) -> String,
    pub interaction: Interaction,
    /// True for things that sit on the desk rather than on a PCB (bench supply...).
    pub free_standing: bool,
}

impl ComponentDef {
    pub fn default_params(&self) -> Params {
        (self.params)().into_iter().map(|p| (p.key.to_string(), p.default)).collect()
    }

    /// Fill in missing keys with defaults (forward compatibility of saved projects).
    pub fn normalize(&self, params: &Params) -> Params {
        let mut out = self.default_params();
        for (k, v) in params {
            if out.contains_key(k) {
                out.insert(k.clone(), v.clone());
            }
        }
        out
    }
}

/// Convenience accessors for parameter maps.
pub trait ParamsExt {
    fn s(&self, key: &str) -> &str;
    fn f(&self, key: &str) -> f64;
    fn b(&self, key: &str) -> bool;
}

impl ParamsExt for Params {
    fn s(&self, key: &str) -> &str {
        self.get(key).map(|v| v.as_str()).unwrap_or("")
    }
    fn f(&self, key: &str) -> f64 {
        self.get(key).map(|v| v.as_f64()).unwrap_or(0.0)
    }
    fn b(&self, key: &str) -> bool {
        self.get(key).map(|v| v.as_bool()).unwrap_or(false)
    }
}

/// The component catalogue.
pub struct Library {
    defs: Vec<ComponentDef>,
}

impl Library {
    pub fn standard() -> Self {
        Self { defs: parts::all() }
    }
    pub fn all(&self) -> &[ComponentDef] {
        &self.defs
    }
    pub fn get(&self, id: &str) -> Option<&ComponentDef> {
        self.defs.iter().find(|d| d.id == id)
    }
    pub fn by_category(&self, cat: Category) -> impl Iterator<Item = &ComponentDef> {
        self.defs.iter().filter(move |d| d.category == cat)
    }
}

/// Mass of a component (kg) for rigid-body mechanics (typical datasheet / scale values).
pub fn mass_kg(def: &str, params: &Params) -> f64 {
    if let Some(m) = parts::mechanical::mass(def, params) {
        return m;
    }
    match def {
        "quad_frame" => 0.160,
        "quad_motor" => 0.028 + 0.005 + 0.007,
        "drone_motor" => 0.045,
        "battery" => match params.get("type").map(|v| v.as_str()) {
            Some("LiPo 3S 2200mAh") => 0.180,
            Some("LiPo 1S 500mAh") => 0.013,
            Some("18650 Li-ion") => 0.046,
            Some("2xAA") => 0.046,
            Some("CR2032") => 0.003,
            _ => 0.045,
        },
        "rc_receiver" => 0.008,
        "mpu6050" => 0.003,
        "oled_ssd1306" => 0.005,
        "esp32_devkit" => 0.010,
        "servo" => 0.009,
        "dc_motor" => 0.018,
        "relay" => 0.010,
        "regulator" => 0.002,
        "pin_header" => 0.001,
        "screw_terminal" => 0.003,
        "breadboard" => 0.0,
        _ => 0.0005,
    }
}
