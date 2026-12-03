//! Persistent project description: boards ("groups"), placed parts, copper traces and
//! jumper wires. Everything is in millimetres; the world is Z-up.

use std::collections::BTreeMap;

use cs_library::{Footprint, Library, Params};
use serde::{Deserialize, Serialize};

/// Stable identifier of a board or part inside a project.
pub type Id = u32;

/// Solder mask colours offered by PCB fabs.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum SolderMask {
    Green,
    Black,
    Blue,
    Red,
    White,
    Purple,
}

impl SolderMask {
    pub const ALL: [SolderMask; 6] = [SolderMask::Green, SolderMask::Black, SolderMask::Blue, SolderMask::Red, SolderMask::White, SolderMask::Purple];
    pub fn rgb(self) -> [u8; 3] {
        match self {
            SolderMask::Green => [22, 92, 52],
            SolderMask::Black => [18, 18, 20],
            SolderMask::Blue => [18, 52, 120],
            SolderMask::Red => [140, 24, 24],
            SolderMask::White => [225, 225, 222],
            SolderMask::Purple => [76, 36, 110],
        }
    }
    pub fn label(self) -> &'static str {
        match self {
            SolderMask::Green => "Green",
            SolderMask::Black => "Matte black",
            SolderMask::Blue => "Blue",
            SolderMask::Red => "Red",
            SolderMask::White => "White",
            SolderMask::Purple => "Purple",
        }
    }
}

/// A printed circuit board: the simulation "group". Parts placed on it move with it and
/// its connectors (headers, terminals) are its interface to the rest of the bench.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Board {
    pub id: Id,
    pub name: String,
    /// World position of the centre of the bottom face (mm).
    pub position: [f32; 3],
    /// Rotation about the world Z axis (degrees).
    pub rotation_deg: f32,
    /// Outline width × height (mm).
    pub size: [f32; 2],
    #[serde(default = "default_thickness")]
    pub thickness: f32,
    pub mask: SolderMask,
    /// Corner radius of the outline (mm).
    #[serde(default)]
    pub corner_radius: f32,
    /// Mounting holes: (x, y, diameter) in board coordinates.
    #[serde(default)]
    pub holes: Vec<[f32; 3]>,
    /// Copper weight in oz/ft² (1 oz = 35 µm).
    #[serde(default = "default_copper")]
    pub copper_oz: f32,
    #[serde(default)]
    pub kind: BoardKind,
}

/// What a board is made of.
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
pub enum BoardKind {
    /// Perfboard or PCB: parts are soldered, copper traces connect pads.
    #[default]
    Pcb,
    /// Solderless breadboard (tie points: "830", "400", "170"). Pins pushed into a hole
    /// connect to the clip under it; no traces.
    Breadboard(String),
    /// A PCB that is the centre plate of a multirotor: while the simulation runs, the
    /// board and everything on it is one free rigid body (mass and inertia from its
    /// parts) pushed by the propellers of the motors mounted on it.
    Airframe,
}

/// Rigid transform (rotation columns + translation), millimetres.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Xform {
    /// Columns: the local X, Y and Z axes in world coordinates.
    pub r: [[f32; 3]; 3],
    pub t: [f32; 3],
}

impl Xform {
    pub const IDENTITY: Xform = Xform { r: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]], t: [0.0; 3] };

    pub fn rot_z(t: [f32; 3], deg: f32) -> Self {
        let (s, c) = deg.to_radians().sin_cos();
        Self { r: [[c, s, 0.0], [-s, c, 0.0], [0.0, 0.0, 1.0]], t }
    }

    /// From a unit quaternion (x, y, z, w).
    pub fn from_quat(t: [f32; 3], q: [f32; 4]) -> Self {
        let [x, y, z, w] = q;
        Self {
            r: [
                [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y + z * w), 2.0 * (x * z - y * w)],
                [2.0 * (x * y - z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z + x * w)],
                [2.0 * (x * z + y * w), 2.0 * (y * z - x * w), 1.0 - 2.0 * (x * x + y * y)],
            ],
            t,
        }
    }

    pub fn rotate(&self, v: [f32; 3]) -> [f32; 3] {
        let r = &self.r;
        [r[0][0] * v[0] + r[1][0] * v[1] + r[2][0] * v[2], r[0][1] * v[0] + r[1][1] * v[1] + r[2][1] * v[2], r[0][2] * v[0] + r[1][2] * v[1] + r[2][2] * v[2]]
    }

    pub fn apply(&self, p: [f32; 3]) -> [f32; 3] {
        let v = self.rotate(p);
        [v[0] + self.t[0], v[1] + self.t[1], v[2] + self.t[2]]
    }

    /// Inverse of a rigid transform.
    pub fn inverse(&self) -> Xform {
        let r = &self.r;
        // Transpose of the rotation; translation -Rᵀt.
        let rt = [[r[0][0], r[1][0], r[2][0]], [r[0][1], r[1][1], r[2][1]], [r[0][2], r[1][2], r[2][2]]];
        let mut x = Xform { r: rt, t: [0.0; 3] };
        let t = x.rotate(self.t);
        x.t = [-t[0], -t[1], -t[2]];
        x
    }

    pub fn mul(&self, o: &Xform) -> Xform {
        Xform { r: [self.rotate(o.r[0]), self.rotate(o.r[1]), self.rotate(o.r[2])], t: self.apply(o.t) }
    }
}

/// Live board poses from the simulation (flying airframes), by board id.
pub type Poses = std::collections::HashMap<Id, Xform>;

fn default_thickness() -> f32 {
    1.6
}
fn default_copper() -> f32 {
    1.0
}

impl Board {
    pub fn new(id: Id, name: impl Into<String>, size: [f32; 2]) -> Self {
        Self { id, name: name.into(), position: [0.0; 3], rotation_deg: 0.0, size, thickness: 1.6, mask: SolderMask::Green, corner_radius: 1.0, holes: Vec::new(), copper_oz: 1.0, kind: BoardKind::Pcb }
    }

    /// Board-local (x, y, z above the top surface) to world coordinates.
    pub fn to_world(&self, local: [f32; 3]) -> [f32; 3] {
        let (s, c) = self.rotation_deg.to_radians().sin_cos();
        [
            self.position[0] + local[0] * c - local[1] * s,
            self.position[1] + local[0] * s + local[1] * c,
            self.position[2] + self.thickness + local[2],
        ]
    }

    /// World point to board-local coordinates (z relative to the top surface).
    pub fn to_local(&self, world: [f32; 3]) -> [f32; 3] {
        let (s, c) = self.rotation_deg.to_radians().sin_cos();
        let dx = world[0] - self.position[0];
        let dy = world[1] - self.position[1];
        [dx * c + dy * s, -dx * s + dy * c, world[2] - self.position[2] - self.thickness]
    }

    /// Frame of the board's bottom-centre: the live pose when it flies, else its
    /// placement.
    pub fn xform(&self, poses: &Poses) -> Xform {
        poses.get(&self.id).copied().unwrap_or_else(|| Xform::rot_z(self.position, self.rotation_deg))
    }

    pub fn is_breadboard(&self) -> bool {
        matches!(self.kind, BoardKind::Breadboard(_))
    }

    pub fn contains_local(&self, x: f32, y: f32) -> bool {
        x.abs() <= self.size[0] * 0.5 && y.abs() <= self.size[1] * 0.5
    }
}

/// Where a part sits.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Placement {
    /// Parent board, or `None` for parts standing on the bench (supplies, modules on
    /// wires...).
    pub board: Option<Id>,
    /// Board-local or world position (mm). For board parts `z` is the height above the
    /// board surface (normally 0).
    pub pos: [f32; 3],
    /// Rotation about Z (degrees).
    pub rotation_deg: f32,
}

/// A component instance.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Part {
    pub id: Id,
    /// Library component id (e.g. "resistor").
    pub def: String,
    /// Reference designator (R1, U3...).
    pub refdes: String,
    pub params: Params,
    pub placement: Placement,
    /// Glued to another part: it rides on that part's moving element (servo horn,
    /// motor shaft, gear) or simply stays fixed to it.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub attached_to: Option<Id>,
}

/// A pad of a placed part.
#[derive(Debug, Clone, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
pub struct PadRef {
    pub part: Id,
    pub pad: String,
}

impl PadRef {
    pub fn new(part: Id, pad: impl Into<String>) -> Self {
        Self { part, pad: pad.into() }
    }
}

/// Copper track on a board between two pads, with optional route points (board coords).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Trace {
    pub board: Id,
    pub a: PadRef,
    pub b: PadRef,
    /// Track width (mm).
    pub width: f32,
    #[serde(default)]
    pub points: Vec<[f32; 2]>,
    /// Copper layer of each segment (0 = top, 1 = bottom), `points.len() + 1` entries.
    /// Empty: all on top. Where consecutive segments change layer there is a via.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub layers: Vec<u8>,
}

impl Trace {
    /// Layer of segment `i` (0 = top).
    pub fn layer(&self, i: usize) -> u8 {
        self.layers.get(i).copied().unwrap_or(0)
    }

    /// Indices of the route points where the trace changes layer (a via).
    pub fn vias(&self) -> Vec<usize> {
        (0..self.points.len()).filter(|&i| self.layer(i) != self.layer(i + 1)).collect()
    }
}

/// Insulated jumper wire between any two pads (also between boards).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Wire {
    pub a: PadRef,
    pub b: PadRef,
    pub color: [u8; 3],
    /// American wire gauge (22 AWG = typical breadboard jumper).
    #[serde(default = "default_awg")]
    pub awg: u8,
}

fn default_awg() -> u8 {
    22
}

impl Wire {
    /// Copper resistance per metre of the conductor.
    pub fn ohms_per_metre(&self) -> f64 {
        let d_mm = 0.127 * 92f64.powf((36.0 - f64::from(self.awg)) / 39.0);
        let area = std::f64::consts::PI * (d_mm * 1e-3 / 2.0).powi(2);
        1.72e-8 / area
    }
}

/// Simulation and physics options stored with the project.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SimSettings {
    /// Model copper traces and wires as real resistances (R = ρL/A) instead of ideal
    /// connections. More accurate, larger matrix.
    #[serde(default)]
    pub conductor_resistance: bool,
    /// Apply manufacturing tolerances to component values.
    #[serde(default)]
    pub tolerances: bool,
    /// Copper that touches on a board (tracks crossing, a track over a foreign pad,
    /// overlapping pads) is a short circuit, like on the real board.
    #[serde(default = "default_true")]
    pub drc_shorts: bool,
    /// Largest analog time step (s).
    #[serde(default = "default_max_step")]
    pub max_step: f64,
    /// MCU/analog synchronisation quantum (s): longest time a microcontroller runs
    /// without exchanging pin voltages with the analog solver.
    #[serde(default = "default_quantum")]
    pub mcu_quantum: f64,
    /// Pin edges closer than this are merged into one analog step (s).
    #[serde(default = "default_min_edge")]
    pub min_edge_step: f64,
    /// Simulated seconds per wall-clock second (1 = real time).
    #[serde(default = "default_speed")]
    pub speed: f64,
}

fn default_true() -> bool {
    true
}
fn default_max_step() -> f64 {
    50e-6
}
fn default_quantum() -> f64 {
    50e-6
}
fn default_min_edge() -> f64 {
    4e-6
}
fn default_speed() -> f64 {
    1.0
}

impl Default for SimSettings {
    fn default() -> Self {
        Self { conductor_resistance: false, tolerances: false, drc_shorts: true, max_step: default_max_step(), mcu_quantum: default_quantum(), min_edge_step: default_min_edge(), speed: 1.0 }
    }
}

/// The whole bench.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Project {
    pub name: String,
    #[serde(default)]
    pub description: String,
    pub boards: Vec<Board>,
    pub parts: Vec<Part>,
    #[serde(default)]
    pub traces: Vec<Trace>,
    #[serde(default)]
    pub wires: Vec<Wire>,
    #[serde(default)]
    pub settings: SimSettings,
    next_id: Id,
}

/// Errors when loading or saving projects.
#[derive(Debug)]
pub enum ProjectError {
    Io(std::io::Error),
    Format(serde_json::Error),
}

impl std::fmt::Display for ProjectError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            ProjectError::Io(e) => write!(f, "{e}"),
            ProjectError::Format(e) => write!(f, "invalid project file: {e}"),
        }
    }
}

impl std::error::Error for ProjectError {}

impl Project {
    pub fn new(name: impl Into<String>) -> Self {
        Self { name: name.into(), description: String::new(), boards: Vec::new(), parts: Vec::new(), traces: Vec::new(), wires: Vec::new(), settings: SimSettings::default(), next_id: 1 }
    }

    fn alloc_id(&mut self) -> Id {
        let max = self.boards.iter().map(|b| b.id).chain(self.parts.iter().map(|p| p.id)).max().unwrap_or(0);
        self.next_id = self.next_id.max(max + 1);
        let id = self.next_id;
        self.next_id += 1;
        id
    }

    pub fn add_board(&mut self, name: impl Into<String>, size: [f32; 2]) -> Id {
        let id = self.alloc_id();
        self.boards.push(Board::new(id, name, size));
        id
    }

    /// Add a solderless breadboard: the plastic body (a board) plus its contact strips
    /// (a "breadboard" part at the board origin). Returns the board id.
    pub fn add_breadboard(&mut self, lib: &Library, size: &str) -> Id {
        use cs_library::parts::breadboard;
        let l = breadboard::layout(size);
        let id = self.add_board(format!("Breadboard {}", l.tie_points), l.size);
        if let Some(b) = self.board_mut(id) {
            b.thickness = breadboard::THICKNESS;
            b.mask = SolderMask::White;
            b.corner_radius = 1.5;
            b.kind = BoardKind::Breadboard(size.to_string());
        }
        let p = self.add_part(lib, "breadboard", Some(id), [0.0; 3], 0.0);
        self.set_param(p, "size", cs_library::ParamValue::Choice(size.to_string()));
        id
    }

    /// The contact-strip part of a breadboard board.
    pub fn breadboard_contacts(&self, board: Id) -> Option<&Part> {
        self.parts.iter().find(|p| p.def == "breadboard" && p.placement.board == Some(board))
    }

    /// Next free reference designator for a prefix (R1, R2...).
    pub fn next_refdes(&self, prefix: &str) -> String {
        let max = self
            .parts
            .iter()
            .filter_map(|p| p.refdes.strip_prefix(prefix).and_then(|n| n.parse::<u32>().ok()))
            .max()
            .unwrap_or(0);
        format!("{prefix}{}", max + 1)
    }

    /// Place a part with default parameters. Returns its id.
    pub fn add_part(&mut self, lib: &Library, def: &str, board: Option<Id>, pos: [f32; 3], rotation_deg: f32) -> Id {
        let d = lib.get(def).unwrap_or_else(|| panic!("unknown component '{def}'"));
        let id = self.alloc_id();
        let refdes = self.next_refdes(d.prefix);
        self.parts.push(Part { id, def: def.to_string(), refdes, params: d.default_params(), placement: Placement { board, pos, rotation_deg }, attached_to: None });
        id
    }

    pub fn part(&self, id: Id) -> Option<&Part> {
        self.parts.iter().find(|p| p.id == id)
    }
    pub fn part_mut(&mut self, id: Id) -> Option<&mut Part> {
        self.parts.iter_mut().find(|p| p.id == id)
    }
    pub fn board(&self, id: Id) -> Option<&Board> {
        self.boards.iter().find(|b| b.id == id)
    }
    pub fn board_mut(&mut self, id: Id) -> Option<&mut Board> {
        self.boards.iter_mut().find(|b| b.id == id)
    }
    pub fn part_by_refdes(&self, refdes: &str) -> Option<&Part> {
        self.parts.iter().find(|p| p.refdes == refdes)
    }

    /// Set a parameter (number, choice or bool are inferred from the value given).
    pub fn set_param(&mut self, part: Id, key: &str, value: cs_library::ParamValue) {
        if let Some(p) = self.part_mut(part) {
            p.params.insert(key.to_string(), value);
        }
    }

    pub fn add_trace(&mut self, board: Id, a: PadRef, b: PadRef, width: f32) {
        self.traces.push(Trace { board, a, b, width, points: Vec::new(), layers: Vec::new() });
    }

    pub fn add_wire(&mut self, a: PadRef, b: PadRef, color: [u8; 3]) {
        self.wires.push(Wire { a, b, color, awg: 22 });
    }

    /// Remove a part and every trace / wire attached to it.
    pub fn remove_part(&mut self, id: Id) {
        self.parts.retain(|p| p.id != id);
        for p in &mut self.parts {
            if p.attached_to == Some(id) {
                p.attached_to = None;
            }
        }
        self.traces.retain(|t| t.a.part != id && t.b.part != id);
        self.wires.retain(|w| w.a.part != id && w.b.part != id);
    }

    /// Remove a board together with its parts.
    pub fn remove_board(&mut self, id: Id) {
        let doomed: Vec<Id> = self.parts.iter().filter(|p| p.placement.board == Some(id)).map(|p| p.id).collect();
        for p in doomed {
            self.remove_part(p);
        }
        self.traces.retain(|t| t.board != id);
        self.boards.retain(|b| b.id != id);
    }

    /// World transform of a part: (origin, rotation in degrees about Z).
    pub fn part_frame(&self, part: &Part) -> ([f32; 3], f32) {
        match part.placement.board.and_then(|b| self.board(b)) {
            Some(b) => (b.to_world(part.placement.pos), b.rotation_deg + part.placement.rotation_deg),
            None => (part.placement.pos, part.placement.rotation_deg),
        }
    }

    /// World frame of a part, following flying boards.
    pub fn part_xform(&self, part: &Part, poses: &Poses) -> Xform {
        let pl = &part.placement;
        match pl.board.and_then(|b| self.board(b)) {
            Some(b) => b.xform(poses).mul(&Xform::rot_z([pl.pos[0], pl.pos[1], b.thickness + pl.pos[2]], pl.rotation_deg)),
            None => Xform::rot_z(pl.pos, pl.rotation_deg),
        }
    }

    /// World position of a pad, following flying boards.
    pub fn pad_world_posed(&self, lib: &Library, pad: &PadRef, poses: &Poses) -> Option<[f32; 3]> {
        let part = self.part(pad.part)?;
        let fp = footprint_of(lib, part)?;
        let p = fp.pad(&pad.pad)?;
        Some(self.part_xform(part, poses).apply([p.pos[0], p.pos[1], p.z]))
    }

    /// World position of a point given in a part's local footprint coordinates.
    pub fn part_point_world(&self, part: &Part, local: [f32; 3]) -> [f32; 3] {
        let (o, r) = self.part_frame(part);
        let (s, c) = r.to_radians().sin_cos();
        [o[0] + local[0] * c - local[1] * s, o[1] + local[0] * s + local[1] * c, o[2] + local[2]]
    }

    /// World position of a pad (top of the copper / terminal).
    pub fn pad_world(&self, lib: &Library, pad: &PadRef) -> Option<[f32; 3]> {
        let part = self.part(pad.part)?;
        let fp = footprint_of(lib, part)?;
        let p = fp.pad(&pad.pad)?;
        Some(self.part_point_world(part, [p.pos[0], p.pos[1], p.z]))
    }

    pub fn to_json(&self) -> String {
        serde_json::to_string_pretty(self).expect("project serialises")
    }

    pub fn from_json(text: &str) -> Result<Self, ProjectError> {
        let mut p: Project = serde_json::from_str(text).map_err(ProjectError::Format)?;
        let max = p.boards.iter().map(|b| b.id).chain(p.parts.iter().map(|x| x.id)).max().unwrap_or(0);
        p.next_id = p.next_id.max(max + 1);
        Ok(p)
    }

    pub fn save(&self, path: &std::path::Path) -> Result<(), ProjectError> {
        std::fs::write(path, self.to_json()).map_err(ProjectError::Io)
    }

    pub fn load(path: &std::path::Path) -> Result<Self, ProjectError> {
        let text = std::fs::read_to_string(path).map_err(ProjectError::Io)?;
        Self::from_json(&text)
    }

    /// Bill of materials grouped by identical component + parameters.
    pub fn bom(&self, lib: &Library) -> Vec<(String, String, Vec<String>)> {
        let mut groups: BTreeMap<(String, String), Vec<String>> = BTreeMap::new();
        for p in &self.parts {
            if let Some(d) = lib.get(&p.def) {
                let params = d.normalize(&p.params);
                groups.entry((d.name.to_string(), (d.summary)(&params))).or_default().push(p.refdes.clone());
            }
        }
        groups.into_iter().map(|((n, s), r)| (n, s, r)).collect()
    }
}

/// Footprint of a placed part with its parameters normalised.
pub fn footprint_of(lib: &Library, part: &Part) -> Option<Footprint> {
    let d = lib.get(&part.def)?;
    Some((d.footprint)(&d.normalize(&part.params)))
}
