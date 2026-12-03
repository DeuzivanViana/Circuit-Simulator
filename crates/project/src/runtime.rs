//! Real-time co-simulation: analog MNA solver + AVR emulators + Box3D mechanics.
//!
//! Synchronisation scheme (per iteration):
//! 1. Microcontrollers read their pin voltages from the last analog solution.
//! 2. Each MCU executes until the end of the synchronisation quantum, or until an output
//!    pin that drives something electrically meaningful changes (edges closer than
//!    `min_edge_step` are merged).
//! 3. The analog circuit is advanced to that instant with the previous pin drives, so
//!    every edge lands at its real time (±`min_edge_step`).
//! 4. New pin drives are applied, mechanics are stepped, probes and averages updated.
//!
//! Pins whose net carries no electrical load (only header pins) and I²C buses that are
//! decoded digitally are updated lazily, which keeps serial / I²C traffic from forcing
//! hundreds of thousands of analog solves per second.

use std::collections::{HashMap, HashSet, VecDeque};
use std::path::PathBuf;
use std::sync::{Arc, Mutex};

use cs_avr::i2c::SharedSsd1306;
use cs_avr::{Mcu, McuKind, Ssd1306, Ssd1306Handle, StopReason};
use cs_engine::devices::*;
use cs_engine::units::format_si;
use cs_engine::{Device, DeviceId, NodeId, Simulator, SimulatorOptions};
use cs_library::{Binding, Library, ParamValue, ParamsExt, RatingKind};

use crate::mechanics::Mechanics;
use crate::model::{Id, PadRef, Project};
use crate::netlist::{self, Net};
use crate::radio;

/// Where firmware images are looked up.
#[derive(Debug, Clone, Default)]
pub struct FirmwareStore {
    pub dirs: Vec<PathBuf>,
}

impl FirmwareStore {
    pub fn new(dirs: Vec<PathBuf>) -> Self {
        Self { dirs }
    }

    /// Read an Intel HEX file by bare name (searched in `dirs`) or by path.
    pub fn load(&self, name: &str) -> Result<String, String> {
        let p = PathBuf::from(name);
        if p.is_absolute() || name.contains('/') {
            return std::fs::read_to_string(&p).map_err(|e| format!("{name}: {e}"));
        }
        for d in &self.dirs {
            let f = d.join(name);
            if f.exists() {
                return std::fs::read_to_string(&f).map_err(|e| format!("{}: {e}", f.display()));
            }
        }
        Err(format!("firmware '{name}' not found"))
    }

    /// All .hex files available in the search directories.
    pub fn list(&self) -> Vec<String> {
        let mut out = Vec::new();
        for d in &self.dirs {
            if let Ok(rd) = std::fs::read_dir(d) {
                for e in rd.flatten() {
                    let n = e.file_name().to_string_lossy().to_string();
                    if n.ends_with(".hex") && !out.contains(&n) {
                        out.push(n);
                    }
                }
            }
        }
        out.sort();
        out
    }
}

/// Visual / inspector state of one part, produced for the renderer.
#[derive(Debug, Clone, Default)]
pub struct PartState {
    /// Light output 0..1+ (LEDs), averaged over the last frame (PWM aware).
    pub glow: f32,
    pub glow_color: [u8; 3],
    /// Rotor / horn angle (rad).
    pub angle: f32,
    /// Push button held, relay energised, buzzer sounding...
    pub actuated: bool,
    /// Inspector lines (label, value).
    pub readouts: Vec<(String, String)>,
    /// Absolute maximum rating exceeded.
    pub overload: bool,
    /// The part was destroyed (reason). It stays dead until it is replaced.
    pub damaged: Option<String>,
    /// Simulation time when it failed (smoke animation).
    pub damaged_at: f64,
}

/// Emulated display contents.
#[derive(Debug, Clone, Default)]
pub struct DisplayFrame {
    pub width: usize,
    pub height: usize,
    pub lit: bool,
    /// One byte per pixel (0 / 1), row major.
    pub pixels: Vec<u8>,
    pub color: [u8; 3],
    /// Rows above this use `color_top` (dual colour panels).
    pub split_row: usize,
    pub color_top: [u8; 3],
    pub contrast: u8,
    pub version: u64,
    /// Explicit colours indexed by the pixel value (character LCDs: gap, dot off, dot
    /// on). None: monochrome OLED (0 / 1 with `color`).
    pub palette: Option<[[u8; 3]; 3]>,
    /// Glass mounted rotated by 180° (SSD1306 modules).
    pub flip: bool,
}

/// Static information about a built simulation.
#[derive(Debug, Default)]
pub struct Layout {
    pub nets: Vec<Net>,
    pub pad_net: HashMap<PadRef, usize>,
    pub pad_node: HashMap<PadRef, NodeId>,
    pub warnings: Vec<String>,
    pub unknowns: usize,
    pub device_count: usize,
    /// Copper design-rule violations: (board, board-local point).
    pub drc: Vec<(Id, [f32; 2])>,
}

/// Everything the renderer needs from one simulation frame.
#[derive(Debug, Clone, Default)]
pub struct Snapshot {
    pub generation: u64,
    pub time: f64,
    pub running: bool,
    pub realtime_factor: f64,
    pub error: Option<String>,
    pub layout: Arc<Layout>,
    /// Node voltages indexed by node id (0 = ground).
    pub voltages: Vec<f64>,
    pub parts: HashMap<Id, PartState>,
    pub displays: HashMap<Id, DisplayFrame>,
    pub serial: HashMap<Id, String>,
    pub warnings: Vec<(Id, String)>,
    /// Probe traces: (time, volts) pairs, oldest first.
    pub probes: Vec<(PadRef, Vec<[f32; 2]>)>,
    pub newton_per_second: f64,
    pub mcu_mips: f64,
    /// The bench has an RC receiver (the UI offers flight controls).
    pub rc: bool,
    /// Live poses of flying boards.
    pub poses: crate::model::Poses,
    /// Flight readouts per airframe board.
    pub airframes: Vec<(Id, Vec<(String, String)>)>,
}

impl Snapshot {
    pub fn pad_voltage(&self, pad: &PadRef) -> Option<f64> {
        let n = *self.layout.pad_node.get(pad)?;
        self.voltages.get(n).copied()
    }
}

const SERIAL_CAP: usize = 24_000;
const PROBE_CAP: usize = 6000;
const PROBE_DT: f64 = 10e-6;
const PROBE_COARSE_DT: f64 = 2e-3;
const PROBE_COARSE_CAP: usize = 20_000;
const LAZY_PERIOD: f64 = 0.5e-3;

struct McuRt {
    part: Id,
    mcu: Mcu,
    bank: DeviceId,
    /// Bank index -> MCU pin.
    pins: Vec<u8>,
    nodes: Vec<NodeId>,
    gnd: NodeId,
    vcc: NodeId,
    lazy: Vec<bool>,
    applied: Vec<PinDrive>,
    last_pin_v: Vec<f64>,
    last_vcc: f64,
    /// MCU pins without an analog node: driven to their logical level.
    unbound: Vec<u8>,
    unbound_v: Vec<f64>,
    serial: String,
    /// The chip was destroyed: it no longer runs.
    dead: bool,
    firmware: Option<String>,
    firmware_error: Option<String>,
    instr_mark: u64,
}

impl McuRt {
    fn local_time(&self) -> f64 {
        self.mcu.cycles as f64 / f64::from(self.mcu.f_cpu)
    }
}

struct OledRt {
    part: Id,
    handle: Ssd1306Handle,
    vcc: NodeId,
    gnd: NodeId,
    load: DeviceId,
    powered: bool,
    color: [u8; 3],
    dual: bool,
}

struct LcdRt {
    part: Id,
    handle: cs_avr::Lcd1602Handle,
    vcc: NodeId,
    gnd: NodeId,
    load: DeviceId,
    powered: bool,
}

struct ImuRt {
    part: Id,
    handle: cs_avr::Mpu6050Handle,
    vcc: NodeId,
    gnd: NodeId,
    /// Airframe it is bolted to (index in the mechanics) and its yaw on the board.
    airframe: Option<usize>,
    yaw_deg: f64,
    powered: bool,
    rng: u64,
    /// Constant gyro bias of this sample (rad/s): firmware must calibrate it out.
    bias: [f64; 3],
}

impl ImuRt {
    fn noise(&mut self) -> f64 {
        let mut acc = 0.0;
        for _ in 0..4 {
            self.rng ^= self.rng << 13;
            self.rng ^= self.rng >> 7;
            self.rng ^= self.rng << 17;
            acc += (self.rng >> 11) as f64 / (1u64 << 53) as f64 - 0.5;
        }
        acc * 1.732
    }
}

struct LedRt {
    part: Id,
    device: DeviceId,
    color: [u8; 3],
    nominal: f64,
    current: f64,
    charge: f64,
}

/// Oscilloscope channel: a fine buffer (10 µs resolution, recent history) plus a coarse
/// min / max envelope (2 ms buckets, ~20 s) so slow signals and short edges both show.
struct Probe {
    pad: PadRef,
    node: Option<NodeId>,
    samples: VecDeque<[f32; 2]>,
    next_t: f64,
    coarse: VecDeque<[f32; 2]>,
    /// Current coarse bucket: (start, (t, v) of the minimum, (t, v) of the maximum).
    bucket: Option<(f64, [f32; 2], [f32; 2])>,
}

impl Probe {
    fn new(pad: PadRef, node: Option<NodeId>, t: f64) -> Self {
        Self { pad, node, samples: VecDeque::new(), next_t: t, coarse: VecDeque::new(), bucket: None }
    }

    fn record(&mut self, t: f64, v: f64) {
        let s = [t as f32, v as f32];
        if t >= self.next_t {
            self.samples.push_back(s);
            if self.samples.len() > PROBE_CAP {
                self.samples.pop_front();
            }
            self.next_t = t + PROBE_DT;
        }
        match &mut self.bucket {
            Some((start, lo, hi)) if t - *start < PROBE_COARSE_DT => {
                if s[1] < lo[1] {
                    *lo = s;
                }
                if s[1] > hi[1] {
                    *hi = s;
                }
            }
            _ => {
                if let Some((_, lo, hi)) = self.bucket.take() {
                    let (a, b) = if lo[0] <= hi[0] { (lo, hi) } else { (hi, lo) };
                    self.coarse.push_back(a);
                    if b != a {
                        self.coarse.push_back(b);
                    }
                    while self.coarse.len() > PROBE_COARSE_CAP {
                        self.coarse.pop_front();
                    }
                }
                self.bucket = Some((t, s, s));
            }
        }
    }

    /// Coarse history older than the fine buffer, followed by the fine buffer.
    fn trace(&self) -> Vec<[f32; 2]> {
        let first_fine = self.samples.front().map_or(f32::MAX, |p| p[0]);
        let mut out: Vec<[f32; 2]> = self.coarse.iter().filter(|p| p[0] < first_fine).copied().collect();
        out.extend(self.samples.iter().copied());
        out
    }
}

/// A running simulation of one project (single threaded core, see [`crate::worker`] for
/// the threaded wrapper).
pub struct SimRuntime {
    pub sim: Simulator,
    pub layout: Arc<Layout>,
    parts: Vec<netlist::PartModel>,
    mcus: Vec<McuRt>,
    oleds: Vec<OledRt>,
    lcds: Vec<LcdRt>,
    leds: Vec<LedRt>,
    pressed: HashSet<Id>,
    /// Keypad keys held (part, key index).
    keys: HashSet<(Id, usize)>,
    mech: Option<Mechanics>,
    imus: Vec<ImuRt>,
    rf_tx: Vec<radio::RfTx>,
    rf_rx: Vec<radio::RfRx>,
    rc: Vec<radio::RcRx>,
    probes: Vec<Probe>,
    pub error: Option<String>,
    /// Non-fatal solver notes (recoveries) shown in the warnings panel.
    pub notes: Vec<String>,
    recoveries: Vec<f64>,
    quantum: f64,
    min_edge: f64,
    max_step: f64,
    next_lazy: f64,
    avg_window: f64,
    last_steps: u64,
    newton_mark: u64,
    mark_time: f64,
    /// Filtered stress (value / rating) per (part index, binding index).
    stress: HashMap<(usize, usize), f64>,
    /// Destroyed parts: reason and failure time.
    damaged: HashMap<Id, (String, f64)>,
    next_damage_check: f64,
}

/// How a rating turns into damage: thermal time constant (s) of the filtered stress
/// and the stress (value / rating) at which the part fails. Ratings are the datasheet
/// absolute maximums, so parts survive a little over them but not much or for long.
fn stress_model(def: &str, what: RatingKind) -> Option<(f64, f64)> {
    Some(match (def, what) {
        // Linear regulators have current limiting and thermal shutdown: no damage.
        ("regulator", _) => return None,
        // Resistor bodies take a second or two to cook; they burn open at ~2.5x.
        ("resistor" | "potentiometer", RatingKind::Power) => (1.2, 2.5),
        (_, RatingKind::Power) => (0.25, 1.6),
        // LEDs: the die overheats in tens of ms at 3-4x the rated current.
        (_, RatingKind::Current) => (0.05, 3.5),
        // Electrolytics vent after ~0.5 s of a couple of volts reversed.
        (_, RatingKind::ReverseVoltage) => (0.4, 2.0),
        // Capacitor dielectrics have margin; silicon does not.
        ("capacitor_electrolytic" | "capacitor_ceramic", RatingKind::Voltage) => (0.2, 1.35),
        (_, RatingKind::Voltage) => (0.004, 1.12),
        // Output drivers fuse at ~2x their absolute maximum within a fraction of a second.
        (_, RatingKind::PinCurrent) => (0.15, 2.0),
    })
}

fn to_engine(d: cs_avr::PinDrive) -> PinDrive {
    match d {
        cs_avr::PinDrive::Input => PinDrive::Input,
        cs_avr::PinDrive::InputPullUp => PinDrive::InputPullUp,
        cs_avr::PinDrive::OutputHigh => PinDrive::OutputHigh,
        cs_avr::PinDrive::OutputLow => PinDrive::OutputLow,
    }
}

impl SimRuntime {
    pub fn new(project: &Project, lib: &Library, firmware: &FirmwareStore) -> Self {
        let nl = netlist::build(project, lib);
        let mut warnings = nl.warnings.clone();

        // Devices attached to each node (to know which MCU pins drive real loads).
        let mut node_load: HashMap<NodeId, usize> = HashMap::new();
        for d in nl.circuit.devices() {
            for &t in d.terminals() {
                *node_load.entry(t).or_default() += 1;
            }
        }
        let device_count = nl.circuit.devices().len();
        let options = SimulatorOptions::default();
        let mut sim = Simulator::new(nl.circuit, options);

        let mut mcus = Vec::new();
        let mut oleds = Vec::new();
        let mut lcds: Vec<LcdRt> = Vec::new();
        let mut leds = Vec::new();
        let mut mech: Option<Mechanics> = None;
        let mut mech_jobs: Vec<(Id, DeviceId, u8)> = Vec::new();
        let (mut rf_tx, mut rf_rx, mut rc) = (Vec::new(), Vec::new(), Vec::new());
        let mut imus: Vec<ImuRt> = Vec::new();

        for pm in &nl.parts {
            for b in &pm.bindings {
                match b {
                    Binding::Mcu { kind, bank, pins, vcc, gnd } => {
                        let mut mcu = Mcu::new(*kind);
                        let fw_name = pm.params.s("firmware").to_string();
                        let (mut fw, mut fw_err) = (None, None);
                        if !fw_name.is_empty() && fw_name != "(none)" {
                            match firmware.load(&fw_name).and_then(|t| mcu.load_hex(&t).map_err(|e| format!("{fw_name}: {e:?}"))) {
                                Ok(_) => fw = Some(fw_name.clone()),
                                Err(e) => {
                                    warnings.push(format!("{}: {e}", pm.refdes));
                                    fw_err = Some(e);
                                }
                            }
                        }
                        let nodes: Vec<NodeId> = {
                            let bank_dev = sim.device::<DigitalIoBank>(*bank).expect("bank");
                            (0..pins.len()).map(|i| bank_dev.pin_node(i)).collect()
                        };
                        let lazy: Vec<bool> = nodes.iter().map(|n| node_load.get(n).copied().unwrap_or(0) <= 1).collect();
                        // RXD (PD0) driven by another device: receive the UART from the pin.
                        if *kind == McuKind::Atmega328p {
                            if let Some(i) = pins.iter().position(|p| *p == 16) {
                                mcu.set_uart_rx_electrical(!lazy[i]);
                            }
                        }
                        let all_pins: Vec<u8> = (0..32u8).filter(|p| mcu.pin_exists(*p)).collect();
                        let unbound: Vec<u8> = all_pins.into_iter().filter(|p| !pins.contains(p)).collect();
                        mcus.push(McuRt {
                            part: pm.part,
                            mcu,
                            bank: *bank,
                            pins: pins.clone(),
                            unbound_v: vec![-1.0; unbound.len()],
                            unbound,
                            last_pin_v: vec![f64::NAN; nodes.len()],
                            applied: vec![PinDrive::Input; nodes.len()],
                            nodes,
                            gnd: *gnd,
                            vcc: *vcc,
                            lazy,
                            last_vcc: -1.0,
                            serial: String::new(),
                            dead: false,
                            firmware: fw,
                            firmware_error: fw_err,
                            instr_mark: 0,
                        });
                    }
                    Binding::Oled { vcc, gnd, address, height, load, .. } => {
                        let handle: Ssd1306Handle = Arc::new(Mutex::new(Ssd1306::new(*address, *height)));
                        let c = pm.params.s("color");
                        oleds.push(OledRt { part: pm.part, handle, vcc: *vcc, gnd: *gnd, load: *load, powered: false, color: cs_library::parts::oled_color(if c == "Yellow/Blue" { "Blue" } else { c }), dual: c == "Yellow/Blue" });
                    }
                    Binding::Lcd { vcc, gnd, address, load, .. } => {
                        let handle: cs_avr::Lcd1602Handle = Arc::new(Mutex::new(cs_avr::Lcd1602::new(*address)));
                        lcds.push(LcdRt { part: pm.part, handle, vcc: *vcc, gnd: *gnd, load: *load, powered: false });
                    }
                    Binding::Led { device, color, nominal_current } => {
                        leds.push(LedRt { part: pm.part, device: *device, color: *color, nominal: *nominal_current, current: 0.0, charge: 0.0 });
                    }
                    Binding::Motor { device } => mech_jobs.push((pm.part, *device, 0)),
                    Binding::Servo { device } => mech_jobs.push((pm.part, *device, 1)),
                    Binding::Esc { device } => mech_jobs.push((pm.part, *device, 2)),
                    Binding::RfTx { data, vcc, gnd, mhz } => rf_tx.push(radio::RfTx { part: pm.part, data: *data, vcc: *vcc, gnd: *gnd, mhz: *mhz, keyed: false, packets_on: 0.0 }),
                    Binding::RfRx { bank, vcc, gnd, mhz, noise } => rf_rx.push(radio::RfRx::new(pm.part, *bank, *vcc, *gnd, *mhz, *noise)),
                    Binding::RcReceiver { bank, vcc, gnd } => rc.push(radio::RcRx::new(pm.part, *bank, *vcc, *gnd)),
                    Binding::Imu { vcc, gnd, address, .. } => {
                        let seed = 0x2545_F491_4F6C_DD1D ^ (u64::from(pm.part) << 17);
                        let b = |k: u64| (((seed >> (k * 8)) & 0xFF) as f64 / 255.0 - 0.5) * 2.0 * 0.02;
                        imus.push(ImuRt { part: pm.part, handle: Arc::new(Mutex::new(cs_avr::Mpu6050::new(*address))), vcc: *vcc, gnd: *gnd, airframe: None, yaw_deg: 0.0, powered: false, rng: seed | 1, bias: [b(1), b(2), b(3)] });
                    }
                    _ => {}
                }
            }
        }

        // I²C wiring: attach each display to the microcontroller whose pins reach its
        // SDA/SCL nets (hardware TWI when the pins match, otherwise a bit-bang decoder).
        for pm in &nl.parts {
            for b in &pm.bindings {
                let Binding::Oled { sda, scl, .. } = b else { continue };
                let Some(oled) = oleds.iter().find(|o| o.part == pm.part) else { continue };
                let mut attached = false;
                for m in mcus.iter_mut() {
                    let si = m.nodes.iter().position(|n| n == sda);
                    let ci = m.nodes.iter().position(|n| n == scl);
                    if let (Some(si), Some(ci)) = (si, ci) {
                        let (sp, cp) = (m.pins[si], m.pins[ci]);
                        if m.mcu.twi_pins() != Some((sp, cp)) {
                            m.mcu.add_bitbang_bus(sp, cp);
                        }
                        m.mcu.attach_i2c_slave(Box::new(SharedSsd1306(oled.handle.clone())));
                        m.lazy[si] = true;
                        m.lazy[ci] = true;
                        attached = true;
                        break;
                    }
                }
                if !attached {
                    warnings.push(format!("{}: SDA/SCL not connected to a microcontroller", pm.refdes));
                }
            }
        }

        for pm in &nl.parts {
            for b in &pm.bindings {
                let Binding::Lcd { sda, scl, .. } = b else { continue };
                let Some(lcd) = lcds.iter().find(|o| o.part == pm.part) else { continue };
                let mut attached = false;
                for m in mcus.iter_mut() {
                    let si = m.nodes.iter().position(|n| n == sda);
                    let ci = m.nodes.iter().position(|n| n == scl);
                    if let (Some(si), Some(ci)) = (si, ci) {
                        let (sp, cp) = (m.pins[si], m.pins[ci]);
                        if m.mcu.twi_pins() != Some((sp, cp)) {
                            m.mcu.add_bitbang_bus(sp, cp);
                        }
                        m.mcu.attach_i2c_slave(Box::new(cs_avr::SharedLcd1602(lcd.handle.clone())));
                        m.lazy[si] = true;
                        m.lazy[ci] = true;
                        attached = true;
                        break;
                    }
                }
                if !attached {
                    warnings.push(format!("{}: SDA/SCL not connected to a microcontroller", pm.refdes));
                }
            }
        }

        for pm in &nl.parts {
            for b in &pm.bindings {
                let Binding::Imu { sda, scl, .. } = b else { continue };
                let Some(imu) = imus.iter().find(|o| o.part == pm.part) else { continue };
                let mut attached = false;
                for m in mcus.iter_mut() {
                    let si = m.nodes.iter().position(|n| n == sda);
                    let ci = m.nodes.iter().position(|n| n == scl);
                    if let (Some(si), Some(ci)) = (si, ci) {
                        let (sp, cp) = (m.pins[si], m.pins[ci]);
                        if m.mcu.twi_pins() != Some((sp, cp)) {
                            m.mcu.add_bitbang_bus(sp, cp);
                        }
                        m.mcu.attach_i2c_slave(Box::new(cs_avr::mpu6050::SharedMpu6050(imu.handle.clone())));
                        m.lazy[si] = true;
                        m.lazy[ci] = true;
                        attached = true;
                        break;
                    }
                }
                if !attached {
                    warnings.push(format!("{}: SDA/SCL not connected to a microcontroller", pm.refdes));
                }
            }
        }

        if !mech_jobs.is_empty() {
            match Mechanics::new() {
                Ok(mut m) => {
                    // Bodies glued to the shafts and gear trains load the motors.
                    let extra = crate::assembly::reflected_inertia(project, lib);
                    for (part, dev, kind) in mech_jobs {
                        let j = extra.get(&part).copied().unwrap_or(0.0);
                        let r = match kind {
                            0 => m.add_dc_motor(&mut sim, part, dev, j),
                            1 => m.add_servo(&mut sim, part, dev, j),
                            _ => m.add_esc(&mut sim, part, dev, j),
                        };
                        if let Err(e) = r {
                            warnings.push(format!("Box3D: {e}"));
                        }
                    }
                    mech = Some(m);
                }
                Err(e) => warnings.push(format!("Box3D unavailable ({e}); motors use the built-in integrator")),
            }
        }

        // Airframes: boards that fly as one rigid body with the parts on them.
        for board in project.boards.iter().filter(|b| matches!(b.kind, crate::model::BoardKind::Airframe)) {
            if mech.is_none() {
                match Mechanics::new() {
                    Ok(m) => mech = Some(m),
                    Err(e) => {
                        warnings.push(format!("Box3D unavailable ({e}); airframe stays put"));
                        break;
                    }
                }
            }
            let Some(m) = mech.as_mut() else { break };
            let mut masses = vec![crate::mechanics::MassPoint { mass: f64::from(board.size[0] * board.size[1] * board.thickness) * 1e-9 * 1850.0, pos_mm: [0.0, 0.0, board.thickness * 0.5], size_mm: [board.size[0], board.size[1], board.thickness] }];
            let on_board: Vec<&crate::model::Part> = project.parts.iter().filter(|p| p.placement.board == Some(board.id)).collect();
            for part in &on_board {
                let Some(def) = lib.get(&part.def) else { continue };
                let params = def.normalize(&part.params);
                let mass = cs_library::mass_kg(&part.def, &params);
                let fp = crate::model::footprint_of(lib, part);
                let h = fp.as_ref().map_or(1.0, |f| f.height());
                let (lo, hi) = fp.as_ref().map_or(([0.0; 3], [0.0; 3]), |f| {
                    let mut lo = [f32::MAX; 3];
                    let mut hi = [f32::MIN; 3];
                    for p in &f.body {
                        for k in 0..3 {
                            lo[k] = lo[k].min(p.center[k] - p.size[k] * 0.5);
                            hi[k] = hi[k].max(p.center[k] + p.size[k] * 0.5);
                        }
                    }
                    if lo[0] > hi[0] {
                        ([0.0; 3], [0.0; 3])
                    } else {
                        (lo, hi)
                    }
                });
                let pl = &part.placement;
                let base = [pl.pos[0], pl.pos[1], board.thickness + pl.pos[2]];
                if part.def == "quad_frame" {
                    // Mass spread along the arms (carbon arms dominate the inertia).
                    let (sn, cs) = pl.rotation_deg.to_radians().sin_cos();
                    let r = cs_library::parts::aero::WHEELBASE * 0.25;
                    masses.push(crate::mechanics::MassPoint { mass: mass * 0.3, pos_mm: [base[0], base[1], base[2] - 6.0], size_mm: [70.0, 70.0, 6.0] });
                    for (ax, ay) in [(r, 0.0), (-r, 0.0), (0.0, r), (0.0, -r)] {
                        masses.push(crate::mechanics::MassPoint { mass: mass * 0.175, pos_mm: [base[0] + ax * cs - ay * sn, base[1] + ax * sn + ay * cs, base[2] - 3.8], size_mm: [0.0; 3] });
                    }
                    continue;
                }
                let _ = h;
                let c = [(lo[0] + hi[0]) * 0.5, (lo[1] + hi[1]) * 0.5, (lo[2] + hi[2]) * 0.5];
                let (sn, cs) = pl.rotation_deg.to_radians().sin_cos();
                let pos = [base[0] + c[0] * cs - c[1] * sn, base[1] + c[0] * sn + c[1] * cs, base[2] + c[2]];
                let size = if part.def == "battery" { [hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2]] } else { [0.0; 3] };
                masses.push(crate::mechanics::MassPoint { mass, pos_mm: if part.def == "quad_motor" { [base[0], base[1], base[2] + 10.0] } else { pos }, size_mm: size });
            }
            match m.add_airframe(board.id, board.position, board.rotation_deg, &masses, board.position[2]) {
                Ok(af) => {
                    for part in &on_board {
                        if part.def == "quad_motor" || part.def == "drone_motor" {
                            let ccw = part.params.get("spin").map(|v| v.as_str() == "CCW").unwrap_or(false);
                            m.attach_thruster(af, part.id, [part.placement.pos[0], part.placement.pos[1], board.thickness], ccw);
                        }
                        if let Some(imu) = imus.iter_mut().find(|i| i.part == part.id) {
                            imu.airframe = Some(af);
                            imu.yaw_deg = f64::from(part.placement.rotation_deg);
                        }
                    }
                }
                Err(e) => warnings.push(format!("Box3D airframe: {e}")),
            }
        }

        let settings = &project.settings;
        let drc = nl.drc.iter().map(|v| (v.board, v.at)).collect();
        let layout = Arc::new(Layout { nets: nl.nets, pad_net: nl.pad_net, pad_node: nl.pad_node, warnings, unknowns: sim.unknown_count(), device_count, drc });
        Self {
            sim,
            layout,
            parts: nl.parts,
            mcus,
            oleds,
            lcds,
            leds,
            pressed: HashSet::new(),
            keys: HashSet::new(),
            mech,
            imus,
            rf_tx,
            rf_rx,
            rc,
            probes: Vec::new(),
            error: None,
            notes: Vec::new(),
            recoveries: Vec::new(),
            quantum: settings.mcu_quantum.clamp(1e-6, 1e-3),
            min_edge: settings.min_edge_step.clamp(0.0, 100e-6),
            max_step: settings.max_step.clamp(1e-7, 1e-3),
            next_lazy: 0.0,
            avg_window: 0.0,
            last_steps: u64::MAX,
            newton_mark: 0,
            mark_time: 0.0,
            stress: HashMap::new(),
            damaged: HashMap::new(),
            next_damage_check: 0.0,
        }
    }

    pub fn time(&self) -> f64 {
        self.sim.time()
    }

    pub fn has_mcu(&self) -> bool {
        !self.mcus.is_empty()
    }

    /// Advance the whole system by `dt` seconds of simulated time.
    pub fn advance(&mut self, dt: f64) {
        if self.error.is_some() {
            return;
        }
        let t_end = self.sim.time() + dt;
        let quantum = if self.mcus.is_empty() { self.max_step.max(20e-6) } else { self.quantum };
        while self.sim.time() < t_end - 1e-12 {
            let t = self.sim.time();
            let mut target = (t + quantum).min(t_end);
            // MCUs stop exactly at the next PPM edge (it is an external input to them).
            for r in &self.rc {
                let e = r.next_edge();
                if e > t + 1e-9 {
                    target = target.min(e);
                }
            }
            self.feed_mcus();
            let mut t_next = target;
            // PPM edges are generated exactly where they belong.
            for r in &self.rc {
                let e = r.next_edge();
                if e > t + 1e-9 {
                    t_next = t_next.min(e);
                }
            }
            for m in self.mcus.iter_mut() {
                if m.dead {
                    continue;
                }
                loop {
                    let mt = m.local_time();
                    if mt >= target - 1e-12 {
                        break;
                    }
                    let cycles = ((target - mt) * f64::from(m.mcu.f_cpu)).ceil().max(1.0) as u64;
                    if m.mcu.run(cycles) == StopReason::CyclesDone {
                        break;
                    }
                    let te = m.local_time();
                    let drives = m.mcu.drives();
                    let edge = m.pins.iter().enumerate().any(|(i, p)| !m.lazy[i] && to_engine(drives[*p as usize]) != m.applied[i]);
                    // Stop at the edge so the firmware never reads pins that are stale
                    // with respect to its own output; edges closer than `min_edge` to the
                    // last solve are applied `min_edge` later (bounded solver work).
                    if edge {
                        t_next = t_next.min(te.max(t + self.min_edge));
                        break;
                    }
                }
            }
            if let Err(e) = self.sim.advance_to(t_next, self.max_step) {
                // Recover by re-initialising from the DC operating point (keeps the
                // simulation alive after a hard discontinuity); give up if it repeats.
                let t_fail = self.sim.time();
                self.recoveries.retain(|t| t_fail - *t < 1.0);
                self.recoveries.push(t_fail);
                let ok = self.recoveries.len() <= 3 && self.sim.dc_operating_point().is_ok();
                if !ok {
                    self.error = Some(e.to_string());
                    return;
                }
                self.notes.push(format!("t = {t_fail:.6} s: {e}; re-initialised from the DC operating point"));
                continue;
            }
            let h = t_next - t;
            // Ratings are checked on the solved state, before new pin drives apply.
            if t_next >= self.next_damage_check {
                let dt = (t_next - self.next_damage_check + 5e-4).clamp(1e-5, 0.05);
                self.next_damage_check = t_next + 5e-4;
                self.check_damage(dt);
            }
            // A pin that drives other parts just switched: settle the circuit for 2 µs so
            // firmware reading it back right away (keypad scans, open-drain buses) sees the
            // new level, as it would on real copper (ns, not one quantum later).
            let mut external = self.apply_drives(t_next);
            if !self.rf_rx.is_empty() || !self.rf_tx.is_empty() {
                external |= radio::update(&mut self.sim, &mut self.rf_tx, &mut self.rf_rx, t_next);
            }
            for r in self.rc.iter_mut() {
                external |= r.update(&mut self.sim, t_next);
            }
            // An externally driven input just switched: solve a 2 µs step right away so the
            // microcontrollers read the new level from this instant, not one quantum later.
            if external {
                if self.sim.advance_to(t_next + 2e-6, self.max_step).is_ok() {
                    if let Some(mech) = self.mech.as_mut() {
                        let _ = mech.advance(&mut self.sim, 2e-6);
                    }
                    self.accumulate(2e-6);
                }
            }
            if let Some(mech) = self.mech.as_mut() {
                if let Err(e) = mech.advance(&mut self.sim, h) {
                    self.error = Some(format!("Box3D: {e}"));
                    return;
                }
            }
            if !self.imus.is_empty() {
                self.update_imus(h);
            }
            self.accumulate(h);
        }
    }

    /// Integrate the stress of every rated part and destroy the ones pushed past their
    /// limits (called every 0.5 ms of simulated time).
    fn check_damage(&mut self, dt: f64) {
        let mut kill = Vec::new();
        {
            let sol = self.sim.solution();
            for (pi, pm) in self.parts.iter().enumerate() {
                if self.damaged.contains_key(&pm.part) {
                    continue;
                }
                for (bi, b) in pm.bindings.iter().enumerate() {
                    let Binding::Rating { device, what, limit } = b else { continue };
                    let Some((tau, fail)) = stress_model(&pm.def, *what) else { continue };
                    let t = self.sim.circuit().device(*device).terminals();
                    let (value, unit, label) = match what {
                        RatingKind::Power => (self.sim.report(*device).power.max(0.0), "W", "dissipation"),
                        RatingKind::Current => (self.sim.report(*device).terminal_currents.first().copied().unwrap_or(0.0).abs(), "A", "current"),
                        RatingKind::Voltage => ((sol.voltage(t[0]) - sol.voltage(t[1])).abs(), "V", "voltage"),
                        RatingKind::ReverseVoltage => ((sol.voltage(t[1]) - sol.voltage(t[0])).max(0.0), "V", "reverse voltage"),
                        RatingKind::PinCurrent => (self.sim.report(*device).terminal_currents.iter().skip(2).fold(0.0f64, |m, c| m.max(c.abs())), "A", "pin current"),
                    };
                    let ratio = value / limit.max(1e-12);
                    let s = self.stress.entry((pi, bi)).or_insert(0.0);
                    *s += (ratio - *s) * (dt / tau).min(1.0);
                    if *s > fail {
                        kill.push((pi, format!("{label} {} for its {} rating", format_si(value, unit), format_si(*limit, unit))));
                        break;
                    }
                }
            }
        }
        let now = self.sim.time();
        for (pi, why) in kill {
            self.destroy(pi, why, now);
        }
    }

    /// Apply a failure: how real parts of this kind die (open, short, dead chip).
    fn destroy(&mut self, pi: usize, why: String, at: f64) {
        let pm = &self.parts[pi];
        let part = pm.part;
        let devs: Vec<DeviceId> = pm.devices.clone().map(DeviceId).collect();
        let short = |sim: &mut Simulator, d: DeviceId, a: usize, b: usize, r: f64| {
            let t = sim.circuit().device(d).terminals().to_vec();
            if t.len() > a.max(b) {
                sim.add_short(t[a], t[b], r);
            }
        };
        match pm.def.as_str() {
            // Dielectric punch-through / vented electrolytic, shorted junctions.
            "capacitor_electrolytic" | "capacitor_ceramic" | "diode" => {
                if let Some(&d) = devs.first() {
                    short(&mut self.sim, d, 0, 1, 0.3);
                }
            }
            "bjt" | "mosfet" => {
                // The main device is the transistor itself (C-E / D-S fail short).
                if let Some(&d) = devs.iter().find(|d| self.sim.circuit().device(**d).terminals().len() == 3) {
                    short(&mut self.sim, d, 0, 2, 0.5);
                    self.sim.disable_device(d);
                }
            }
            // Everything else fails open: burnt resistor, LED with a fused bond wire,
            // dead chip or module.
            _ => {
                for &d in &devs {
                    self.sim.disable_device(d);
                }
            }
        }
        for m in self.mcus.iter_mut().filter(|m| m.part == part) {
            m.dead = true;
            m.serial.push_str("\n[chip destroyed]\n");
        }
        self.oleds.retain(|o| o.part != part);
        self.lcds.retain(|o| o.part != part);
        self.imus.retain(|o| o.part != part);
        self.rf_tx.retain(|o| o.part != part);
        self.rf_rx.retain(|o| o.part != part);
        self.rc.retain(|o| o.part != part);
        self.leds.retain(|l| l.part != part);
        self.damaged.insert(part, (why, at));
    }

    /// Destroyed parts (kept by the worker across rebuilds until they are replaced).
    pub fn damage(&self) -> HashMap<Id, (String, f64)> {
        self.damaged.clone()
    }

    /// Re-apply failures carried over from a previous run of the same project.
    pub fn apply_damage(&mut self, d: &HashMap<Id, (String, f64)>) {
        for (part, (why, _)) in d {
            if let Some(pi) = self.parts.iter().position(|p| p.part == *part) {
                self.destroy(pi, why.clone(), 0.0);
            }
        }
    }

    fn feed_mcus(&mut self) {
        let sol = self.sim.solution();
        for m in self.mcus.iter_mut() {
            let vg = sol.voltage(m.gnd);
            let vcc = sol.voltage(m.vcc) - vg;
            if (vcc - m.last_vcc).abs() > 0.01 {
                m.mcu.set_supply_voltage(vcc);
                m.last_vcc = vcc;
            }
            for i in 0..m.nodes.len() {
                let v = sol.voltage(m.nodes[i]) - vg;
                if !((v - m.last_pin_v[i]).abs() < 1e-3) {
                    m.mcu.set_pin_voltage(m.pins[i], v);
                    m.last_pin_v[i] = v;
                }
            }
            // Unconnected pins read their own drive (pull-up -> high, else low).
            for k in 0..m.unbound.len() {
                let p = m.unbound[k];
                let v = match m.mcu.drives()[p as usize] {
                    cs_avr::PinDrive::InputPullUp | cs_avr::PinDrive::OutputHigh => vcc.max(0.0),
                    _ => 0.0,
                };
                if (v - m.unbound_v[k]).abs() > 0.05 {
                    m.mcu.set_pin_voltage(p, v);
                    m.unbound_v[k] = v;
                }
            }
        }
        for o in self.oleds.iter_mut() {
            let v = sol.voltage(o.vcc) - sol.voltage(o.gnd);
            let on = v > 2.6;
            if on != o.powered {
                o.powered = on;
                o.handle.lock().unwrap().set_powered(on);
            }
        }
        for o in self.lcds.iter_mut() {
            let v = sol.voltage(o.vcc) - sol.voltage(o.gnd);
            let on = v > 2.7;
            if on != o.powered {
                o.powered = on;
                o.handle.lock().unwrap().set_powered(on);
            }
        }
    }

    fn apply_drives(&mut self, now: f64) -> bool {
        let mut eager = false;
        let lazy_due = now >= self.next_lazy;
        if lazy_due {
            self.next_lazy = now + LAZY_PERIOD;
        }
        for k in 0..self.mcus.len() {
            let mut changes: Vec<(usize, PinDrive)> = Vec::new();
            {
                let m = &self.mcus[k];
                let drives = m.mcu.drives();
                for (i, p) in m.pins.iter().enumerate() {
                    let d = to_engine(drives[*p as usize]);
                    if d != m.applied[i] && (!m.lazy[i] || lazy_due) {
                        changes.push((i, d));
                    }
                }
            }
            if changes.is_empty() {
                continue;
            }
            eager |= changes.iter().any(|(i, _)| !self.mcus[k].lazy[*i]);
            let bank_id = self.mcus[k].bank;
            if let Some(bank) = self.sim.device_mut::<DigitalIoBank>(bank_id) {
                for (i, d) in &changes {
                    bank.set_drive(*i, *d);
                }
            }
            for (i, d) in changes {
                self.mcus[k].applied[i] = d;
            }
        }
        eager
    }

    fn accumulate(&mut self, h: f64) {
        let steps = self.sim.accepted_steps;
        if steps != self.last_steps {
            self.last_steps = steps;
            for l in self.leds.iter_mut() {
                l.current = self.sim.report(l.device).terminal_currents.first().copied().unwrap_or(0.0).max(0.0);
            }
        }
        for l in self.leds.iter_mut() {
            l.charge += l.current * h;
        }
        self.avg_window += h;
        let t = self.sim.time();
        for p in self.probes.iter_mut() {
            let v = p.node.map_or(0.0, |n| self.sim.voltage(n));
            p.record(t, v);
        }
    }

    // -------------------------------------------------------------------------------
    // Interaction
    // -------------------------------------------------------------------------------

    /// Apply a live parameter change (knob, slider, set-point) without rebuilding.
    pub fn set_live_param(&mut self, part: Id, key: &str, value: &ParamValue) {
        let Some(pm) = self.parts.iter_mut().find(|p| p.part == part) else { return };
        pm.params.insert(key.to_string(), value.clone());
        let params = pm.params.clone();
        for b in pm.bindings.clone() {
            match b {
                Binding::Pot { device } => {
                    if let Some(p) = self.sim.device_mut_smooth::<Potentiometer>(device) {
                        p.position = (params.f("position") / 100.0).clamp(0.0, 1.0);
                    }
                }
                Binding::VariableResistor { device, curve } => {
                    let control = match curve {
                        cs_library::ResistanceCurve::Ldr { .. } => params.f("lux"),
                        cs_library::ResistanceCurve::Ntc { .. } => params.f("temp"),
                    };
                    if let Some(r) = self.sim.device_mut_smooth::<Resistor>(device) {
                        r.resistance = curve.resistance(control);
                    }
                }
                Binding::BenchSupply { device } => {
                    if let Some(s) = self.sim.device_mut::<BenchSupply>(device) {
                        if params.contains_key("voltage") {
                            s.voltage = params.f("voltage");
                        }
                        if params.contains_key("vbus") {
                            s.voltage = params.f("vbus");
                        }
                        if params.contains_key("current") {
                            s.current_limit = params.f("current").max(1e-3);
                        }
                        for k in ["on", "plugged"] {
                            if params.contains_key(k) {
                                s.enabled = params.b(k);
                            }
                        }
                    }
                }
                Binding::Spdt { a, b } => {
                    let pos = params.b("position");
                    if let Some(s) = self.sim.device_mut::<Switch>(a) {
                        s.closed = !pos;
                    }
                    if let Some(s) = self.sim.device_mut::<Switch>(b) {
                        s.closed = pos;
                    }
                }
                _ => {}
            }
        }
    }

    /// Feed every IMU with the motion of the body it sits on (with sensor noise and a
    /// per-chip gyro bias), and follow its supply.
    fn update_imus(&mut self, h: f64) {
        for k in 0..self.imus.len() {
            let v = self.sim.voltage(self.imus[k].vcc) - self.sim.voltage(self.imus[k].gnd);
            let on = v > 2.4;
            let imu = &mut self.imus[k];
            if on != imu.powered {
                imu.powered = on;
                imu.handle.lock().unwrap().set_powered(on);
            }
            if !on {
                continue;
            }
            let (acc, gyr) = match imu.airframe.and_then(|i| self.mech.as_ref().and_then(|m| m.airframes.get(i))) {
                Some(a) => (a.accel_body, a.gyro_body),
                None => ([0.0, 0.0, 9.81], [0.0; 3]),
            };
            // Board frame -> sensor frame (module turned by yaw on the board).
            let (s, c) = imu.yaw_deg.to_radians().sin_cos();
            let rot = |v: [f64; 3]| [v[0] * c + v[1] * s, -v[0] * s + v[1] * c, v[2]];
            let (mut a, mut g) = (rot(acc), rot(gyr));
            for i in 0..3 {
                a[i] += imu.noise() * 0.04;
                g[i] += imu.noise() * 0.001 + imu.bias[i];
            }
            imu.handle.lock().unwrap().set_motion(a, g, h);
        }
    }

    /// RC transmitter sticks for every RC receiver on the bench.
    pub fn set_sticks(&mut self, s: radio::Sticks) {
        for r in self.rc.iter_mut() {
            r.set_sticks(s);
        }
    }

    pub fn has_rc(&self) -> bool {
        !self.rc.is_empty()
    }

    /// Momentary interaction (push buttons).
    pub fn set_pressed(&mut self, part: Id, pressed: bool) {
        if pressed {
            self.pressed.insert(part);
        } else {
            self.pressed.remove(&part);
        }
        let Some(pm) = self.parts.iter().find(|p| p.part == part) else { return };
        for b in pm.bindings.clone() {
            if let Binding::Switch { device } = b {
                if let Some(s) = self.sim.device_mut::<Switch>(device) {
                    s.closed = pressed;
                }
            }
        }
    }

    /// Matrix keypad: hold or release one key (index in row-major key order).
    pub fn set_key(&mut self, part: Id, key: usize, pressed: bool) {
        if pressed {
            self.keys.insert((part, key));
        } else {
            self.keys.remove(&(part, key));
        }
        let Some(pm) = self.parts.iter().find(|p| p.part == part) else { return };
        for b in pm.bindings.clone() {
            if let Binding::Keypad { keys } = b {
                if let Some(s) = keys.get(key).and_then(|d| self.sim.device_mut::<Switch>(*d)) {
                    s.closed = pressed;
                }
            }
        }
    }

    /// Text shown on a character LCD part (both lines).
    pub fn lcd_text(&self, part: Id) -> Option<[String; 2]> {
        self.lcds.iter().find(|o| o.part == part).map(|o| {
            let d = o.handle.lock().unwrap();
            [d.text(0), d.text(1)]
        })
    }

    /// Bytes typed in the serial monitor for an MCU part.
    pub fn send_serial(&mut self, part: Id, bytes: &[u8]) {
        if let Some(m) = self.mcus.iter_mut().find(|m| m.part == part) {
            m.mcu.send_serial(bytes);
        }
    }

    pub fn set_probes(&mut self, pads: &[PadRef]) {
        let t = self.sim.time();
        self.probes = pads.iter().map(|p| Probe::new(p.clone(), self.layout.pad_node.get(p).copied(), t)).collect();
    }

    /// Display handle of an OLED part (for direct inspection in tests and tools).
    pub fn display(&self, part: Id) -> Option<Ssd1306Handle> {
        self.oleds.iter().find(|o| o.part == part).map(|o| o.handle.clone())
    }

    /// Serial output collected so far for an MCU part.
    pub fn serial_log(&mut self, part: Id) -> String {
        self.collect_serial();
        self.mcus.iter().find(|m| m.part == part).map(|m| m.serial.clone()).unwrap_or_default()
    }

    pub fn mcu(&self, part: Id) -> Option<&Mcu> {
        self.mcus.iter().find(|m| m.part == part).map(|m| &m.mcu)
    }

    pub fn pad_voltage(&self, pad: &PadRef) -> Option<f64> {
        self.layout.pad_node.get(pad).map(|n| self.sim.voltage(*n))
    }

    fn collect_serial(&mut self) {
        for m in self.mcus.iter_mut() {
            let out = m.mcu.take_serial_output();
            if !out.is_empty() {
                m.serial.push_str(&String::from_utf8_lossy(&out));
                if m.serial.len() > SERIAL_CAP {
                    let mut cut = m.serial.len() - SERIAL_CAP * 3 / 4;
                    while !m.serial.is_char_boundary(cut) {
                        cut += 1;
                    }
                    m.serial.drain(..cut);
                }
            }
        }
    }

    // -------------------------------------------------------------------------------
    // Snapshot
    // -------------------------------------------------------------------------------

    /// Build the renderer snapshot and reset per-frame averages.
    pub fn snapshot(&mut self, generation: u64, running: bool, realtime_factor: f64) -> Snapshot {
        self.collect_serial();
        self.update_oled_loads();
        let sol = self.sim.solution().clone();
        let mut snap = Snapshot {
            generation,
            time: self.sim.time(),
            running,
            realtime_factor,
            error: self.error.clone(),
            layout: self.layout.clone(),
            voltages: (0..self.sim.circuit().node_count()).map(|n| sol.voltage(n)).collect(),
            ..Default::default()
        };
        let window = self.avg_window.max(1e-12);
        let dt_wall = (self.sim.time() - self.mark_time).max(1e-9);
        snap.newton_per_second = (self.sim.newton_iterations - self.newton_mark) as f64 / dt_wall;
        self.newton_mark = self.sim.newton_iterations;
        let mut instr = 0u64;
        for m in self.mcus.iter_mut() {
            instr += m.mcu.instructions - m.instr_mark;
            m.instr_mark = m.mcu.instructions;
        }
        snap.mcu_mips = instr as f64 / dt_wall / 1e6;
        self.mark_time = self.sim.time();

        for l in self.leds.iter_mut() {
            let avg = if self.avg_window > 0.0 { l.charge / window } else { l.current };
            l.charge = 0.0;
            let st = snap.parts.entry(l.part).or_default();
            st.glow = (avg / l.nominal) as f32;
            st.glow_color = l.color;
            st.readouts.push(("LED current (avg)".into(), format_si(avg, "A")));
        }
        self.avg_window = 0.0;

        for pm in &self.parts {
            let st = snap.parts.entry(pm.part).or_default();
            st.actuated = self.pressed.contains(&pm.part);
            if let Some((why, at)) = self.damaged.get(&pm.part) {
                st.damaged = Some(why.clone());
                st.damaged_at = *at;
                st.glow = 0.0;
                st.readouts.insert(0, ("DESTROYED".into(), why.clone()));
                snap.warnings.push((pm.part, format!("{} destroyed: {why}", pm.refdes)));
            }
            for b in &pm.bindings {
                match b {
                    Binding::Rating { device, what, limit } => {
                        let r = self.sim.report(*device);
                        let t = self.sim.circuit().device(*device).terminals().to_vec();
                        let (value, unit, label, exceeded) = match what {
                            RatingKind::Power => (r.power, "W", "dissipation", r.power > *limit),
                            RatingKind::Current => {
                                let i = r.terminal_currents.first().copied().unwrap_or(0.0).abs();
                                (i, "A", "current", i > *limit)
                            }
                            RatingKind::Voltage => {
                                let v = (sol.voltage(t[0]) - sol.voltage(t[1])).abs();
                                (v, "V", "voltage", v > *limit)
                            }
                            RatingKind::ReverseVoltage => {
                                let v = sol.voltage(t[1]) - sol.voltage(t[0]);
                                (v, "V", "reverse voltage", v > *limit)
                            }
                            RatingKind::PinCurrent => {
                                let i = r.terminal_currents.iter().skip(2).fold(0.0f64, |m, c| m.max(c.abs()));
                                (i, "A", "pin current", i > *limit)
                            }
                        };
                        if self.damaged.contains_key(&pm.part) {
                            continue;
                        }
                        if exceeded {
                            st.overload = true;
                            snap.warnings.push((pm.part, format!("{} {label} {} exceeds rating {}", pm.refdes, format_si(value, unit), format_si(*limit, unit))));
                        }
                        if matches!(what, RatingKind::Power) {
                            st.readouts.push(("Power".into(), format_si(value, "W")));
                        }
                    }
                    Binding::Switch { device } => {
                        if let Some(s) = self.sim.device::<Switch>(*device) {
                            st.actuated = s.closed;
                        }
                    }
                    Binding::Spdt { b, .. } => {
                        if let Some(s) = self.sim.device::<Switch>(*b) {
                            st.actuated = s.closed;
                        }
                    }
                    Binding::Pot { device } => {
                        if let Some(p) = self.sim.device::<Potentiometer>(*device) {
                            st.angle = ((p.position - 0.5) * 300.0).to_radians() as f32;
                            let t = p.terminals();
                            st.readouts.push(("Wiper".into(), format_si(sol.voltage(t[1]), "V")));
                        }
                    }
                    Binding::VariableResistor { device, .. } => {
                        if let Some(r) = self.sim.device::<Resistor>(*device) {
                            st.readouts.push(("Resistance".into(), format_si(r.resistance, "Ω")));
                        }
                    }
                    Binding::BenchSupply { device } => {
                        if let Some(s) = self.sim.device::<BenchSupply>(*device) {
                            let r = self.sim.report(*device);
                            let t = s.terminals();
                            let v = sol.voltage(t[0]) - sol.voltage(t[1]);
                            let i = -r.terminal_currents.first().copied().unwrap_or(0.0);
                            st.actuated = s.enabled;
                            st.readouts.push(("Output".into(), format!("{:.3} V", v)));
                            st.readouts.push(("Current".into(), format_si(i, "A")));
                            st.readouts.push(("Mode".into(), if !s.enabled { "off".into() } else if s.in_current_limit() { "CC (current limit)".into() } else { "CV".into() }));
                        }
                    }
                    Binding::Source { device } => {
                        let r = self.sim.report(*device);
                        let i = -r.terminal_currents.first().copied().unwrap_or(0.0);
                        let t = self.sim.circuit().device(*device).terminals();
                        st.readouts.push(("Terminal voltage".into(), format!("{:.3} V", sol.voltage(t[0]) - sol.voltage(t[1]))));
                        st.readouts.push(("Current".into(), format_si(i, "A")));
                    }
                    Binding::Motor { device } => {
                        if let Some(m) = self.sim.device::<DcMotor>(*device) {
                            st.angle = self.mech.as_ref().and_then(|x| x.rotor(pm.part)).map_or(m.angle, |r| r.angle) as f32;
                            st.readouts.push(("Speed".into(), format!("{:.0} rpm", m.rpm())));
                            st.readouts.push(("Current".into(), format_si(m.current(), "A")));
                            st.readouts.push(("Torque".into(), format!("{:.2} mN·m", m.torque() * 1e3)));
                        }
                    }
                    Binding::Servo { device } => {
                        if let Some(s) = self.sim.device::<Servo>(*device) {
                            st.angle = (s.angle_deg - 90.0).to_radians() as f32;
                            st.readouts.push(("Angle".into(), format!("{:.1}°", s.angle_deg)));
                            st.readouts.push(("Command".into(), format!("{:.1}°", s.target_deg)));
                            if let Some(r) = self.mech.as_ref().and_then(|x| x.rotor(pm.part)) {
                                st.readouts.push(("Motor torque".into(), format!("{:.3} N·m", r.torque.abs())));
                            }
                        }
                    }
                    Binding::Esc { device } => {
                        if let Some(e) = self.sim.device::<EscMotor>(*device) {
                            st.angle = self.mech.as_ref().and_then(|x| x.rotor(pm.part)).map_or(e.angle, |r| r.angle) as f32;
                            st.readouts.push(("Speed".into(), format!("{:.0} rpm", e.rpm())));
                            st.readouts.push(("Thrust".into(), format!("{:.0} g", e.thrust() / 9.81 * 1000.0)));
                            st.readouts.push(("Throttle".into(), if e.armed { format!("{:.0} %", e.throttle * 100.0) } else { "disarmed".into() }));
                            st.readouts.push(("Motor current".into(), format_si(e.motor_current(), "A")));
                        }
                    }
                    Binding::Relay { device } => {
                        if let Some(r) = self.sim.device::<Relay>(*device) {
                            st.actuated = r.energized;
                            st.readouts.push(("Contact".into(), if r.energized { "NO closed".into() } else { "NC closed".into() }));
                        }
                    }
                    Binding::Buzzer { device, nominal_current } => {
                        let i = self.sim.report(*device).terminal_currents.first().copied().unwrap_or(0.0);
                        st.actuated = i > nominal_current * 0.3;
                        st.readouts.push(("Current".into(), format_si(i, "A")));
                    }
                    Binding::Fuse { device } => {
                        if let Some(f) = self.sim.device::<Fuse>(*device) {
                            st.actuated = f.blown;
                            st.readouts.push(("State".into(), if f.blown { "BLOWN".into() } else { "intact".into() }));
                        }
                    }
                    Binding::Keypad { keys } => {
                        let held: Vec<&str> = (0..keys.len()).filter(|k| self.keys.contains(&(pm.part, *k))).map(|k| cs_library::parts::KEYPAD_KEYS[k]).collect();
                        st.actuated = !held.is_empty();
                        st.readouts.push(("Held".into(), if held.is_empty() { "none".into() } else { held.join(" ") }));
                    }
                    Binding::Mcu { .. } | Binding::Oled { .. } | Binding::Lcd { .. } | Binding::Led { .. } | Binding::RfTx { .. } | Binding::RfRx { .. } | Binding::RcReceiver { .. } | Binding::Imu { .. } => {}
                }
            }
        }

        for m in &self.mcus {
            let st = snap.parts.entry(m.part).or_default();
            let state = if m.firmware.is_none() {
                m.firmware_error.clone().unwrap_or_else(|| "no firmware".into())
            } else if !m.mcu.is_running() {
                "reset / brown-out".into()
            } else if m.mcu.is_sleeping() {
                "sleeping".into()
            } else {
                "running".into()
            };
            st.readouts.push(("State".into(), state));
            st.readouts.push(("Vcc".into(), format!("{:.3} V", sol.voltage(m.vcc) - sol.voltage(m.gnd))));
            st.readouts.push(("Clock".into(), format!("{:.1} MHz", f64::from(m.mcu.f_cpu) / 1e6)));
            if let Some(f) = &m.firmware {
                st.readouts.push(("Firmware".into(), f.clone()));
            }
            st.actuated = m.mcu.is_running();
            snap.serial.insert(m.part, m.serial.clone());
        }

        for o in &self.oleds {
            let d = o.handle.lock().unwrap();
            let mut pixels = vec![0u8; d.width * d.height];
            if d.is_lit() {
                for y in 0..d.height {
                    for x in 0..d.width {
                        pixels[y * d.width + x] = u8::from(d.pixel(x, y));
                    }
                }
            }
            let st = snap.parts.entry(o.part).or_default();
            st.readouts.push(("Display".into(), if d.is_lit() { "on".into() } else if o.powered { "off (not initialised)".into() } else { "unpowered".into() }));
            st.readouts.push(("I²C bytes".into(), d.bytes_received.to_string()));
            snap.displays.insert(
                o.part,
                DisplayFrame {
                    width: d.width,
                    height: d.height,
                    lit: d.is_lit(),
                    pixels,
                    color: o.color,
                    split_row: if o.dual { 16 } else { 0 },
                    color_top: cs_library::parts::oled_color("Yellow/Blue"),
                    contrast: d.contrast,
                    version: d.version,
                    palette: None,
                    flip: true,
                },
            );
        }

        let blink = (self.sim.time() / 0.4096) as u64 % 2 == 0;
        for o in &self.lcds {
            let d = o.handle.lock().unwrap();
            let (w, h) = (16 * 6 - 1, 2 * 9 - 1);
            let mut pixels = vec![0u8; w * h];
            for row in 0..2 {
                for col in 0..16 {
                    for y in 0..8 {
                        for x in 0..5 {
                            pixels[(row * 9 + y) * w + col * 6 + x] = 1 + u8::from(d.dot(col, row, x, y, blink));
                        }
                    }
                }
            }
            // Blue STN, negative mode: white dots on the lit blue backlight; with the
            // backlight off the panel is almost unreadable, as on the real module.
            let palette = if d.backlight() { [[22, 62, 205], [30, 76, 222], [232, 238, 255]] } else { [[6, 12, 34], [8, 15, 40], [36, 44, 70]] };
            let st = snap.parts.entry(o.part).or_default();
            st.readouts.push(("Line 1".into(), format!("\"{}\"", d.text(0))));
            st.readouts.push(("Line 2".into(), format!("\"{}\"", d.text(1))));
            st.readouts.push(("Controller".into(), if !o.powered { "unpowered".into() } else if !d.initialised { "not initialised".into() } else { format!("{}-bit, {} line(s), display {}", if d.eight_bit { 8 } else { 4 }, if d.two_lines { 2 } else { 1 }, if d.display_on { "on" } else { "off" }) }));
            st.readouts.push(("Backlight".into(), if d.backlight() { "on".into() } else { "off".into() }));
            st.readouts.push(("I²C bytes".into(), d.bytes_received.to_string()));
            snap.displays.insert(
                o.part,
                DisplayFrame { width: w, height: h, lit: o.powered, pixels, color: [255, 255, 255], split_row: 0, color_top: [255, 255, 255], contrast: 255, version: d.version ^ (u64::from(blink) << 62), palette: Some(palette), flip: false },
            );
        }

        if let Some(m) = &self.mech {
            for a in &m.airframes {
                let p = [a.position[0] * 1e3, a.position[1] * 1e3, a.position[2] * 1e3];
                snap.poses.insert(a.board, crate::model::Xform::from_quat(p, a.rotation));
                let x = crate::model::Xform::from_quat(p, a.rotation);
                let tilt = x.r[2][2].clamp(-1.0, 1.0).acos().to_degrees();
                let readouts = vec![
                    ("Altitude".to_string(), format!("{:.2} m", a.position[2])),
                    ("Speed".to_string(), format!("{:.2} m/s", (a.velocity[0].powi(2) + a.velocity[1].powi(2) + a.velocity[2].powi(2)).sqrt())),
                    ("Thrust / weight".to_string(), format!("{:.0} g / {:.0} g", a.thrust / 9.81 * 1e3, a.mass * 1e3)),
                    ("Tilt".to_string(), format!("{tilt:.1}°")),
                ];
                snap.airframes.push((a.board, readouts));
            }
        }
        for imu in &self.imus {
            let st = snap.parts.entry(imu.part).or_default();
            let d = imu.handle.lock().unwrap();
            st.readouts.push(("State".into(), if !imu.powered { "unpowered".into() } else if d.sleeping() { "sleep".into() } else { "measuring".into() }));
            st.readouts.push(("Register reads".into(), d.reads.to_string()));
        }
        for t in &self.rf_tx {
            let st = snap.parts.entry(t.part).or_default();
            st.readouts.push(("Carrier".into(), if t.keyed { "on".into() } else { "off".into() }));
            st.readouts.push(("Frequency".into(), format!("{:.2} MHz", t.mhz)));
        }
        for r in &self.rf_rx {
            let st = snap.parts.entry(r.part).or_default();
            st.readouts.push(("Signal".into(), if r.carrier { "carrier".into() } else { "no carrier".into() }));
            st.readouts.push(("Frequency".into(), format!("{:.2} MHz", r.mhz)));
        }
        for r in &self.rc {
            let st = snap.parts.entry(r.part).or_default();
            let ch = r.sticks.channels();
            st.readouts.push(("Throttle / Roll".into(), format!("{:.0} / {:.0} µs", ch[2], ch[0])));
            st.readouts.push(("Pitch / Yaw".into(), format!("{:.0} / {:.0} µs", ch[1], ch[3])));
            st.readouts.push(("Arm / Mode".into(), format!("{} / {}", if r.sticks.arm { "ARMED" } else { "disarmed" }, if r.sticks.acro { "acro" } else { "angle" })));
            snap.rc = true;
        }

        for n in self.notes.iter().rev().take(3) {
            snap.warnings.push((0, n.clone()));
        }
        snap.probes = self.probes.iter().map(|p| (p.pad.clone(), p.trace())).collect();
        snap
    }

    /// OLED supply current follows the number of lit pixels and the contrast setting;
    /// the LCD draws ~1.2 mA of logic plus ~22 mA for the LED backlight.
    fn update_oled_loads(&mut self) {
        for o in &self.lcds {
            let bl = o.handle.lock().unwrap().backlight();
            let i = if !o.powered { 0.0 } else if bl { 23.2e-3 } else { 1.2e-3 };
            let cur = self.sim.device::<SupplyLoad>(o.load).map_or(i, |l| l.current);
            if (cur - i).abs() > 0.02 * i.max(1e-4) {
                if let Some(l) = self.sim.device_mut_smooth::<SupplyLoad>(o.load) {
                    l.current = i.max(1e-6);
                }
            }
        }
        for o in &self.oleds {
            let (lit, count, contrast) = {
                let d = o.handle.lock().unwrap();
                (d.is_lit(), d.lit_pixel_count(), d.contrast)
            };
            let full = 128.0 * 64.0;
            let i = if !o.powered {
                0.0
            } else if lit {
                2.2e-3 + count as f64 / full * 20e-3 * (0.25 + 0.75 * f64::from(contrast) / 255.0)
            } else {
                0.4e-3
            };
            let cur = self.sim.device::<SupplyLoad>(o.load).map_or(i, |l| l.current);
            if (cur - i).abs() > 0.02 * i.max(1e-4) {
                if let Some(l) = self.sim.device_mut_smooth::<SupplyLoad>(o.load) {
                    l.current = i.max(1e-6);
                }
            }
        }
    }
}

/// Supported microcontrollers (for UI lists).
pub fn mcu_label(kind: McuKind) -> &'static str {
    match kind {
        McuKind::Atmega328p => "ATmega328P",
        McuKind::Attiny85 => "ATtiny85",
    }
}
