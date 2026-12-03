//! Application state and the bench editor: tools, selection, picking, undo / redo and
//! keeping the simulation worker in sync with the edited project.

use std::path::{Path, PathBuf};
use std::sync::Arc;

use cs_library::{Category, Footprint, Interaction, Library, ParamKind, ParamValue, Shape};
use cs_project::{examples, Command, FirmwareStore, Id, PadRef, Part, Placement, Project, SimWorker, Snapshot};
use raylib::ffi;

use crate::camera::FlyCam;
use crate::gfx::*;
use crate::scene::{wire_ends, wire_points, Highlights, Scene};

#[derive(Debug, Clone, PartialEq)]
pub enum Tool {
    Select,
    /// Placing a new component (library id).
    Place(String),
    Wire,
    Trace,
    Probe,
}

impl Tool {
    pub fn label(&self) -> &'static str {
        match self {
            Tool::Select => "Select",
            Tool::Place(_) => "Place",
            Tool::Wire => "Wire",
            Tool::Trace => "Trace",
            Tool::Probe => "Probe",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Selection {
    None,
    Part(Id),
    Board(Id),
    Wire(usize),
    Trace(usize),
    /// Several parts and boards (`App::group`).
    Group,
}

/// Member of a multi-selection.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum GroupItem {
    Part(Id),
    Board(Id),
}

#[derive(Debug, Clone, Copy)]
enum Drag {
    None,
    Part { id: Id, offset: [f32; 2], start: V2, moved: bool },
    Board { id: Id, offset: [f32; 2], start: V2, moved: bool },
    /// Rubber-band selection from `start` (screen).
    Box { start: V2 },
    /// Moving the selection along a gizmo axis (0 = X, 1 = Y, 2 = Z).
    Gizmo { axis: usize, start: V2, moved: bool },
}

/// What is under the mouse in the 3D view.
#[derive(Debug, Clone, Default)]
pub struct Hover {
    pub part: Option<Id>,
    pub pad: Option<(PadRef, [f32; 3])>,
    /// Board under the cursor and the board-local point on its top surface.
    pub board: Option<(Id, [f32; 3])>,
    /// Point on the desk plane (z = 0).
    pub desk: Option<[f32; 3]>,
    pub wire: Option<usize>,
    pub trace: Option<usize>,
}

pub struct Toast {
    pub text: String,
    pub error: bool,
    pub until: f64,
}

pub const WIRE_COLORS: [([u8; 3], &str); 8] = [
    ([200, 40, 40], "Red"),
    ([30, 30, 32], "Black"),
    ([230, 200, 40], "Yellow"),
    ([40, 160, 70], "Green"),
    ([40, 90, 210], "Blue"),
    ([240, 130, 30], "Orange"),
    ([235, 235, 235], "White"),
    ([140, 70, 190], "Purple"),
];

const MAX_UNDO: usize = 120;
const MAX_PROBES: usize = 4;

pub struct App {
    pub lib: Arc<Library>,
    pub fw: FirmwareStore,
    pub worker: SimWorker,
    pub project: Project,
    pub path: Option<PathBuf>,
    pub assets: PathBuf,
    pub dirty: bool,
    undo: Vec<Project>,
    redo: Vec<Project>,
    loaded_sig: String,
    pub running: bool,
    pub speed: f64,
    pub cam: FlyCam,
    pub scene: Scene,
    pub tool: Tool,
    pub sel: Selection,
    /// Members of a `Selection::Group`.
    pub group: Vec<GroupItem>,
    pub ghost_rot: f32,
    drag: Drag,
    /// Positions of the selection when a gizmo drag started.
    gizmo_orig: Vec<(GroupItem, [f32; 3])>,
    pub pending_pad: Option<PadRef>,
    pub probes: Vec<PadRef>,
    pressed: Option<Id>,
    /// Keypad key held with the mouse.
    pressed_key: Option<(Id, usize)>,
    /// Keypad keys held from the computer keyboard: key index -> (part, press time).
    typed_keys: std::collections::HashMap<usize, (Id, f64)>,
    pub wire_color: [u8; 3],
    pub trace_width: f32,
    pub toasts: Vec<Toast>,
    pub hover: Hover,
    pub snap: Arc<Snapshot>,
    pub show_voltage: bool,
    pub snap_grid: bool,
    pub time: f64,
    /// Frame the camera on the next update (after the UI laid out the 3D viewport).
    pending_frame: bool,
    /// Flight mode: keyboard / gamepad drive the RC transmitter, the camera chases the
    /// airframe.
    pub flying: bool,
    /// Parts already reported as destroyed (toast once).
    known_damage: std::collections::HashSet<Id>,
    pub sticks: cs_project::radio::Sticks,
    pub sent_sticks: Option<cs_project::radio::Sticks>,
    /// The gamepad's sticks are in use (set when it moves, cleared by the keyboard).
    pub pad_active: bool,
    pub chase_dist: f32,
}

/// Part of the project that determines the electrical model. Live parameters are
/// applied without a rebuild; geometry only matters when conductor resistance is on.
fn electrical_signature(p: &Project, lib: &Library) -> String {
    let mut q = p.clone();
    q.name.clear();
    q.description.clear();
    q.settings.speed = 1.0;
    let geometric = p.settings.conductor_resistance;
    for part in &mut q.parts {
        if let Some(d) = lib.get(&part.def) {
            for spec in (d.params)() {
                if spec.live {
                    part.params.remove(spec.key);
                }
            }
        }
        if !geometric {
            part.placement = Placement { board: part.placement.board, pos: [0.0; 3], rotation_deg: 0.0 };
        }
    }
    for b in &mut q.boards {
        b.name.clear();
        b.mask = cs_project::SolderMask::Green;
        if !geometric {
            b.position = [0.0; 3];
            b.rotation_deg = 0.0;
            b.size = [0.0; 2];
        }
    }
    for w in &mut q.wires {
        w.color = [0; 3];
    }
    q.to_json()
}

/// Local-frame bounding box of a footprint (body primitives and pads).
pub fn footprint_bounds(fp: &Footprint) -> ([f32; 3], [f32; 3]) {
    let mut lo = [f32::MAX; 3];
    let mut hi = [f32::MIN; 3];
    let mut grow = |c: [f32; 3], h: [f32; 3]| {
        for i in 0..3 {
            lo[i] = lo[i].min(c[i] - h[i]);
            hi[i] = hi[i].max(c[i] + h[i]);
        }
    };
    for p in &fp.body {
        let s = p.size;
        let h = match (p.shape, p.axis) {
            (Shape::Cylinder, cs_library::Axis::X) => [s[2] * 0.5, s[0] * 0.5, s[0] * 0.5],
            (Shape::Cylinder, cs_library::Axis::Y) => [s[0] * 0.5, s[2] * 0.5, s[0] * 0.5],
            _ => [s[0] * 0.5, s[1] * 0.5, s[2] * 0.5],
        };
        grow(p.center, h);
        if p.shape == Shape::Dome {
            grow([p.center[0], p.center[1], p.center[2] + s[2] * 0.5], [s[0] * 0.5, s[1] * 0.5, s[2] * 0.5]);
        }
    }
    for pad in &fp.pads {
        grow([pad.pos[0], pad.pos[1], pad.z * 0.5], [pad.size[0] * 0.5, pad.size[1] * 0.5, pad.z * 0.5 + 0.1]);
    }
    if lo[0] > hi[0] {
        return ([-1.0; 3], [1.0; 3]);
    }
    lo[2] = lo[2].min(0.0);
    (lo, hi)
}

/// Ray / axis-aligned box (slab test). Returns the entry distance.
fn ray_aabb(o: [f32; 3], d: [f32; 3], lo: [f32; 3], hi: [f32; 3]) -> Option<f32> {
    let mut t0 = 0.0f32;
    let mut t1 = f32::MAX;
    for i in 0..3 {
        if d[i].abs() < 1e-9 {
            if o[i] < lo[i] || o[i] > hi[i] {
                return None;
            }
        } else {
            let inv = 1.0 / d[i];
            let (mut a, mut b) = ((lo[i] - o[i]) * inv, (hi[i] - o[i]) * inv);
            if a > b {
                std::mem::swap(&mut a, &mut b);
            }
            t0 = t0.max(a);
            t1 = t1.min(b);
            if t0 > t1 {
                return None;
            }
        }
    }
    Some(t0)
}

fn ray_sphere(o: [f32; 3], d: [f32; 3], c: [f32; 3], r: f32) -> Option<f32> {
    let oc = sub3(o, c);
    let b = dot3(oc, d);
    let cc = dot3(oc, oc) - r * r;
    let disc = b * b - cc;
    if disc < 0.0 {
        return None;
    }
    let t = -b - disc.sqrt();
    (t > 0.0).then_some(t)
}

/// Distance between a ray (unit direction) and a segment, and the ray parameter at the
/// closest point.
fn ray_segment(o: [f32; 3], d: [f32; 3], a: [f32; 3], b: [f32; 3]) -> (f32, f32) {
    let u = sub3(b, a);
    let cc = dot3(u, u).max(1e-9);
    let w = sub3(o, a);
    let (bb, dd, ee) = (dot3(d, u), dot3(d, w), dot3(u, w));
    let den = cc - bb * bb;
    let mut t = if den.abs() < 1e-9 { 0.0 } else { ((ee - bb * dd) / den).clamp(0.0, 1.0) };
    let s = dot3(sub3(add3(a, scale3(u, t)), o), d).max(0.0);
    t = (dot3(sub3(add3(o, scale3(d, s)), a), u) / cc).clamp(0.0, 1.0);
    let q = add3(a, scale3(u, t));
    let p = add3(o, scale3(d, s));
    (len3(sub3(p, q)), s)
}

fn ray_plane_z(o: [f32; 3], d: [f32; 3], z: f32) -> Option<[f32; 3]> {
    if d[2].abs() < 1e-6 {
        return None;
    }
    let t = (z - o[2]) / d[2];
    (t > 0.0).then(|| add3(o, scale3(d, t)))
}

fn snap(v: f32, step: f32) -> f32 {
    (v / step).round() * step
}

pub fn now() -> f64 {
    unsafe { ffi::GetTime() }
}

impl App {
    pub fn new(assets: PathBuf, lib: Arc<Library>) -> Self {
        let mut dirs = vec![assets.join("firmware")];
        if let Ok(cwd) = std::env::current_dir() {
            dirs.push(cwd.join("firmware"));
            dirs.push(cwd);
        }
        let fw = FirmwareStore::new(dirs);
        let worker = SimWorker::spawn(lib.clone(), fw.clone());
        let scene = Scene::new(&assets);
        let snap = worker.snapshot();
        Self {
            lib,
            fw,
            worker,
            project: Project::new("Untitled"),
            path: None,
            assets,
            dirty: false,
            undo: Vec::new(),
            redo: Vec::new(),
            loaded_sig: String::new(),
            running: true,
            speed: 1.0,
            cam: FlyCam::new(),
            scene,
            tool: Tool::Select,
            sel: Selection::None,
            ghost_rot: 0.0,
            drag: Drag::None,
            group: Vec::new(),
            gizmo_orig: Vec::new(),
            pending_pad: None,
            probes: Vec::new(),
            pressed: None,
            pressed_key: None,
            typed_keys: std::collections::HashMap::new(),
            wire_color: WIRE_COLORS[0].0,
            trace_width: 0.6,
            toasts: Vec::new(),
            hover: Hover::default(),
            snap,
            show_voltage: false,
            snap_grid: true,
            time: 0.0,
            pending_frame: false,
            flying: false,
            known_damage: Default::default(),
            sticks: cs_project::radio::Sticks::default(),
            sent_sticks: None,
            pad_active: false,
            chase_dist: 420.0,
        }
    }

    // ----------------------------------------------------------------- messages

    pub fn info(&mut self, text: impl Into<String>) {
        self.toasts.push(Toast { text: text.into(), error: false, until: now() + 4.0 });
    }
    pub fn error(&mut self, text: impl Into<String>) {
        self.toasts.push(Toast { text: text.into(), error: true, until: now() + 7.0 });
    }

    // ----------------------------------------------------------------- project

    /// Replace the project (new / open / example) and frame the camera on it.
    pub fn set_project(&mut self, p: Project, path: Option<PathBuf>) {
        self.project = p;
        self.path = path;
        self.undo.clear();
        self.redo.clear();
        self.sel = Selection::None;
        self.tool = Tool::Select;
        self.pending_pad = None;
        self.probes.clear();
        self.worker.send(Command::SetProbes(Vec::new()));
        self.dirty = false;
        self.speed = self.project.settings.speed;
        self.loaded_sig.clear();
        self.pending_frame = true;
        self.stop_flying();
        self.sync_sim();
    }

    /// True if `other` is (transitively) glued to `base`: gluing base to it would loop.
    pub fn attached_below(&self, base: Id, other: Id) -> bool {
        let mut cur = Some(other);
        for _ in 0..64 {
            let Some(c) = cur else { return false };
            if c == base {
                return true;
            }
            cur = self.project.part(c).and_then(|p| p.attached_to);
        }
        false
    }

    /// World bounding box of a part (design pose).
    fn part_aabb(&mut self, id: Id) -> Option<([f32; 3], [f32; 3])> {
        let part = self.project.part(id)?.clone();
        let lib = self.lib.clone();
        let fp = self.scene.footprint(&lib, &part)?;
        let (lo, hi) = footprint_bounds(&fp);
        let (o, rot) = self.project.part_frame(&part);
        let (s, c) = rot.to_radians().sin_cos();
        let mut wlo = [f32::MAX; 3];
        let mut whi = [f32::MIN; 3];
        for x in [lo[0], hi[0]] {
            for y in [lo[1], hi[1]] {
                for z in [lo[2], hi[2]] {
                    let w = [o[0] + x * c - y * s, o[1] + x * s + y * c, o[2] + z];
                    for k in 0..3 {
                        wlo[k] = wlo[k].min(w[k]);
                        whi[k] = whi[k].max(w[k]);
                    }
                }
            }
        }
        Some((wlo, whi))
    }

    /// Glue a part to the part its bounding box overlaps most (0.5 mm tolerance).
    pub fn glue_to_touching(&mut self, id: Id) {
        let Some((alo, ahi)) = self.part_aabb(id) else { return };
        let ids: Vec<Id> = self.project.parts.iter().filter(|p| p.id != id && p.def != "breadboard").map(|p| p.id).collect();
        let mut best: Option<(Id, f32)> = None;
        for o in ids {
            if self.attached_below(id, o) {
                continue;
            }
            let Some((blo, bhi)) = self.part_aabb(o) else { continue };
            let mut vol = 1.0;
            for k in 0..3 {
                let ov = (ahi[k].min(bhi[k]) - alo[k].max(blo[k])) + 0.5;
                if ov <= 0.0 {
                    vol = 0.0;
                    break;
                }
                vol *= ov;
            }
            if vol > 0.0 && best.map_or(true, |b| vol > b.1) {
                best = Some((o, vol));
            }
        }
        match best {
            Some((o, _)) => {
                self.checkpoint();
                if let Some(p) = self.project.part_mut(id) {
                    p.attached_to = Some(o);
                }
                let name = self.project.part(o).map(|p| p.refdes.clone()).unwrap_or_default();
                self.info(format!("Glued to {name}"));
            }
            None => self.error("Nothing touches this part: move it against the horn, shaft or shape first"),
        }
    }

    /// Rip up and route the copper of a board again.
    pub fn autoroute(&mut self, board: Id) {
        self.checkpoint();
        let lib = self.lib.clone();
        let t0 = std::time::Instant::now();
        let r = cs_project::router::autoroute(&mut self.project, &lib, board, cs_project::router::RouteOptions::default());
        self.validate_selection();
        let dt = t0.elapsed().as_secs_f32();
        if r.failed.is_empty() {
            self.info(format!("Routed {} tracks, {} vias, {:.0} mm of copper in {:.2} s", r.routed, r.vias, r.length_mm, dt));
        } else {
            self.error(format!("Routed {} tracks; {} connections did not fit and became bodge wires", r.routed, r.failed.len()));
        }
    }

    pub fn load_example(&mut self, id: &str) {
        if let Some(e) = examples::by_id(id) {
            let p = (e.build)(&self.lib);
            self.set_project(p, None);
            self.info(format!("Example loaded: {}", e.title));
        }
    }

    pub fn open(&mut self, path: &Path) {
        match Project::load(path) {
            Ok(p) => {
                self.set_project(p, Some(path.to_path_buf()));
                self.info(format!("Opened {}", path.display()));
            }
            Err(e) => self.error(format!("Could not open {}: {e:?}", path.display())),
        }
    }

    pub fn save_as(&mut self, path: &Path) {
        let mut path = path.to_path_buf();
        if path.extension().is_none() {
            path.set_extension("json");
        }
        self.project.settings.speed = self.speed;
        match self.project.save(&path) {
            Ok(()) => {
                self.path = Some(path.clone());
                self.dirty = false;
                self.info(format!("Saved {}", path.display()));
            }
            Err(e) => self.error(format!("Could not save {}: {e:?}", path.display())),
        }
    }

    /// Snapshot the project before an edit.
    pub fn checkpoint(&mut self) {
        self.undo.push(self.project.clone());
        if self.undo.len() > MAX_UNDO {
            self.undo.remove(0);
        }
        self.redo.clear();
        self.dirty = true;
    }

    pub fn can_undo(&self) -> bool {
        !self.undo.is_empty()
    }
    pub fn can_redo(&self) -> bool {
        !self.redo.is_empty()
    }

    pub fn undo(&mut self) {
        if let Some(p) = self.undo.pop() {
            self.redo.push(std::mem::replace(&mut self.project, p));
            self.after_history();
        }
    }
    pub fn redo(&mut self) {
        if let Some(p) = self.redo.pop() {
            self.undo.push(std::mem::replace(&mut self.project, p));
            self.after_history();
        }
    }
    fn after_history(&mut self) {
        self.dirty = true;
        self.validate_selection();
        self.push_live_params();
    }

    fn validate_selection(&mut self) {
        let ok = match self.sel {
            Selection::None => true,
            Selection::Part(id) => self.project.part(id).is_some(),
            Selection::Board(id) => self.project.board(id).is_some(),
            Selection::Wire(i) => i < self.project.wires.len(),
            Selection::Trace(i) => i < self.project.traces.len(),
            Selection::Group => {
                let pr = &self.project;
                self.group.retain(|g| match g {
                    GroupItem::Part(id) => pr.part(*id).is_some(),
                    GroupItem::Board(id) => pr.board(*id).is_some(),
                });
                !self.group.is_empty()
            }
        };
        if !ok {
            self.sel = Selection::None;
        }
        let pr = &self.project;
        self.probes.retain(|p| pr.part(p.part).is_some());
    }

    /// Send every live parameter of the project to the running simulation.
    fn push_live_params(&mut self) {
        for part in &self.project.parts {
            let Some(d) = self.lib.get(&part.def) else { continue };
            for spec in (d.params)() {
                if spec.live {
                    if let Some(v) = part.params.get(spec.key) {
                        self.worker.send(Command::SetParam { part: part.id, key: spec.key.to_string(), value: v.clone() });
                    }
                }
            }
        }
    }

    /// Rebuild the simulation when the electrical model changed.
    pub fn sync_sim(&mut self) {
        let sig = electrical_signature(&self.project, &self.lib);
        if sig != self.loaded_sig {
            self.loaded_sig = sig;
            let mut p = self.project.clone();
            p.settings.speed = self.speed;
            self.worker.send(Command::Load { project: Box::new(p), run: self.running });
        }
    }

    /// Change a parameter. Live parameters go straight to the simulation.
    pub fn set_param(&mut self, part: Id, key: &str, value: ParamValue, record: bool) {
        if record {
            self.checkpoint();
        } else {
            self.dirty = true;
        }
        let live = self
            .project
            .part(part)
            .and_then(|p| self.lib.get(&p.def))
            .map(|d| (d.params)().iter().any(|s| s.key == key && s.live))
            .unwrap_or(false);
        self.project.set_param(part, key, value.clone());
        if live {
            self.worker.send(Command::SetParam { part, key: key.to_string(), value });
        }
    }

    pub fn set_running(&mut self, run: bool) {
        self.running = run;
        self.worker.send(if run { Command::Run } else { Command::Pause });
    }

    pub fn reset_sim(&mut self) {
        self.sent_sticks = None;
        self.worker.send(Command::Reset);
        if self.running {
            self.worker.send(Command::Run);
        }
    }

    pub fn set_speed(&mut self, s: f64) {
        self.speed = s;
        self.project.settings.speed = s;
        self.worker.send(Command::SetSpeed(s));
    }

    pub fn toggle_probe(&mut self, pad: PadRef) {
        if let Some(i) = self.probes.iter().position(|p| *p == pad) {
            self.probes.remove(i);
        } else if self.probes.len() < MAX_PROBES {
            self.probes.push(pad);
        } else {
            self.error(format!("At most {MAX_PROBES} probes"));
            return;
        }
        self.worker.send(Command::SetProbes(self.probes.clone()));
    }

    pub fn add_board(&mut self, name: &str, size: [f32; 2]) {
        self.checkpoint();
        let id = self.project.add_board(name, size);
        // Put it where the camera looks, clear of other boards.
        let (o, d) = (self.cam.pos, self.cam.forward());
        let mut at = ray_plane_z(o, d, 0.0).unwrap_or([0.0; 3]);
        at = [snap(at[0], 1.0), snap(at[1], 1.0), 0.0];
        if let Some(b) = self.project.board_mut(id) {
            b.position = at;
        }
        self.sel = Selection::Board(id);
        self.info(format!("{name} added"));
    }

    pub fn add_breadboard(&mut self, size: &str) {
        self.checkpoint();
        let lib = self.lib.clone();
        let id = self.project.add_breadboard(&lib, size);
        let (o, d) = (self.cam.pos, self.cam.forward());
        let mut at = ray_plane_z(o, d, 0.0).unwrap_or([0.0; 3]);
        at = [snap(at[0], 1.0), snap(at[1], 1.0), 0.0];
        if let Some(b) = self.project.board_mut(id) {
            b.position = at;
        }
        self.sel = Selection::Board(id);
        self.info(format!("Breadboard ({size} tie points) added"));
    }

    pub fn delete_selection(&mut self) {
        match self.sel {
            Selection::None => return,
            Selection::Part(id) => {
                self.checkpoint();
                self.project.remove_part(id);
            }
            Selection::Board(id) => {
                self.checkpoint();
                self.project.remove_board(id);
            }
            Selection::Wire(i) => {
                self.checkpoint();
                self.project.wires.remove(i);
            }
            Selection::Trace(i) => {
                self.checkpoint();
                self.project.traces.remove(i);
            }
            Selection::Group => {
                self.checkpoint();
                for g in std::mem::take(&mut self.group) {
                    match g {
                        GroupItem::Part(id) => self.project.remove_part(id),
                        GroupItem::Board(id) => self.project.remove_board(id),
                    }
                }
            }
        }
        self.sel = Selection::None;
        self.validate_selection();
        self.worker.send(Command::SetProbes(self.probes.clone()));
    }

    pub fn duplicate_selection(&mut self) {
        let Selection::Part(id) = self.sel else { return };
        let Some(src) = self.project.part(id).cloned() else { return };
        self.checkpoint();
        let pos = [src.placement.pos[0] + 5.08, src.placement.pos[1] - 5.08, src.placement.pos[2]];
        let nid = self.project.add_part(&self.lib, &src.def, src.placement.board, pos, src.placement.rotation_deg);
        if let Some(p) = self.project.part_mut(nid) {
            p.params = src.params.clone();
        }
        self.sel = Selection::Part(nid);
    }

    pub fn rotate_selection(&mut self, deg: f32) {
        match self.tool {
            Tool::Place(_) => self.ghost_rot = (self.ghost_rot + deg).rem_euclid(360.0),
            _ => match self.sel {
                Selection::Part(id) => {
                    self.checkpoint();
                    if let Some(p) = self.project.part_mut(id) {
                        p.placement.rotation_deg = (p.placement.rotation_deg + deg).rem_euclid(360.0);
                    }
                }
                Selection::Board(id) => {
                    self.checkpoint();
                    if let Some(b) = self.project.board_mut(id) {
                        b.rotation_deg = (b.rotation_deg + deg).rem_euclid(360.0);
                    }
                }
                Selection::Group => self.rotate_group(deg),
                _ => {}
            },
        }
    }

    /// Members of the current selection that can be moved (parts and boards).
    pub fn selection_items(&self) -> Vec<GroupItem> {
        match self.sel {
            Selection::Part(id) => vec![GroupItem::Part(id)],
            Selection::Board(id) => vec![GroupItem::Board(id)],
            Selection::Group => self.group.clone(),
            _ => Vec::new(),
        }
    }

    /// World position of a selection member (part origin, board bottom centre).
    fn item_pos(&self, g: GroupItem) -> Option<[f32; 3]> {
        match g {
            GroupItem::Part(id) => self.project.part(id).map(|p| self.project.part_frame(p).0),
            GroupItem::Board(id) => self.project.board(id).map(|b| b.position),
        }
    }

    /// Members that move by themselves (a part on a board of the selection rides on it).
    fn movers(&self) -> Vec<GroupItem> {
        let items = self.selection_items();
        let boards: Vec<Id> = items.iter().filter_map(|g| if let GroupItem::Board(b) = g { Some(*b) } else { None }).collect();
        items
            .into_iter()
            .filter(|g| match g {
                GroupItem::Part(id) => !self.project.part(*id).and_then(|p| p.placement.board).is_some_and(|b| boards.contains(&b)),
                GroupItem::Board(_) => true,
            })
            .collect()
    }

    /// Centre of the selection (for the gizmo and group rotation).
    pub fn selection_center(&self) -> Option<[f32; 3]> {
        let items = self.selection_items();
        let pts: Vec<[f32; 3]> = items.iter().filter_map(|g| self.item_pos(*g)).collect();
        if pts.is_empty() {
            return None;
        }
        let n = pts.len() as f32;
        let mut c = [0.0; 3];
        for p in &pts {
            for k in 0..3 {
                c[k] += p[k] / n;
            }
        }
        Some(c)
    }

    /// Set a member's world position (parts on a board stay on it, in its plane).
    fn set_item_pos(&mut self, g: GroupItem, w: [f32; 3]) {
        match g {
            GroupItem::Board(id) => {
                if let Some(b) = self.project.board_mut(id) {
                    b.position = [w[0], w[1], w[2].max(0.0)];
                }
            }
            GroupItem::Part(id) => {
                let Some(part) = self.project.part(id) else { return };
                match part.placement.board.and_then(|b| self.project.board(b)).cloned() {
                    Some(b) => {
                        let l = b.to_local(w);
                        if let Some(p) = self.project.part_mut(id) {
                            p.placement.pos[0] = l[0];
                            p.placement.pos[1] = l[1];
                        }
                    }
                    None => {
                        if let Some(p) = self.project.part_mut(id) {
                            p.placement.pos = [w[0], w[1], w[2].max(0.0)];
                        }
                    }
                }
            }
        }
    }

    fn rotate_group(&mut self, deg: f32) {
        let Some(c) = self.selection_center() else { return };
        self.checkpoint();
        let (s, co) = deg.to_radians().sin_cos();
        for g in self.movers() {
            let Some(p) = self.item_pos(g) else { continue };
            let (dx, dy) = (p[0] - c[0], p[1] - c[1]);
            let np = [c[0] + dx * co - dy * s, c[1] + dx * s + dy * co, p[2]];
            self.set_item_pos(g, np);
            match g {
                GroupItem::Board(id) => {
                    if let Some(b) = self.project.board_mut(id) {
                        b.rotation_deg = (b.rotation_deg + deg).rem_euclid(360.0);
                    }
                }
                GroupItem::Part(id) => {
                    if let Some(p) = self.project.part_mut(id) {
                        p.placement.rotation_deg = (p.placement.rotation_deg + deg).rem_euclid(360.0);
                    }
                }
            }
        }
    }

    /// Add or remove a part / board from the selection (Shift+click).
    fn toggle_in_selection(&mut self, g: GroupItem) {
        let mut items = self.selection_items();
        if let Some(i) = items.iter().position(|x| *x == g) {
            items.remove(i);
        } else {
            items.push(g);
        }
        self.set_selection_items(items);
    }

    pub fn set_selection_items(&mut self, items: Vec<GroupItem>) {
        match items.len() {
            0 => self.sel = Selection::None,
            1 => {
                self.sel = match items[0] {
                    GroupItem::Part(id) => Selection::Part(id),
                    GroupItem::Board(id) => Selection::Board(id),
                }
            }
            _ => {
                self.group = items;
                self.sel = Selection::Group;
            }
        }
    }

    /// Gizmo arrows: centre and length (mm), sized to stay readable on screen.
    pub fn gizmo(&self) -> Option<([f32; 3], f32)> {
        if self.tool != Tool::Select || self.flying {
            return None;
        }
        let c = self.selection_center()?;
        let lift = [c[0], c[1], c[2] + 4.0];
        let d = len3(sub3(lift, self.cam.pos));
        Some((lift, (d * 0.11).clamp(6.0, 400.0)))
    }

    /// Axis of the gizmo arrow under the mouse.
    pub fn gizmo_hover(&self) -> Option<usize> {
        let (c, len) = self.gizmo()?;
        let m = unsafe { ffi::GetMousePosition() };
        let c2 = self.cam.world_to_screen(c)?;
        let mut best = None;
        for axis in 0..3 {
            let mut e = c;
            e[axis] += len;
            let Some(e2) = self.cam.world_to_screen(e) else { continue };
            let (dx, dy) = (e2[0] - c2[0], e2[1] - c2[1]);
            let l2 = dx * dx + dy * dy;
            if l2 < 4.0 {
                continue;
            }
            let t = (((m.x - c2[0]) * dx + (m.y - c2[1]) * dy) / l2).clamp(0.0, 1.0);
            let (px, py) = (c2[0] + dx * t, c2[1] + dy * t);
            let d = (m.x - px).hypot(m.y - py);
            if t > 0.15 && d < 9.0 && best.map_or(true, |(_, bd)| d < bd) {
                best = Some((axis, d));
            }
        }
        best.map(|b| b.0)
    }

    /// Fly the camera to show the selection (or everything).
    pub fn frame_selection(&mut self) {
        if self.sel == Selection::Group {
            if let Some(c) = self.selection_center() {
                self.cam.frame(c, 160.0);
            }
            return;
        }
        let target = match self.sel {
            Selection::Part(id) => self.project.part(id).map(|p| (self.project.part_frame(p).0, 70.0)),
            Selection::Board(id) => self.project.board(id).map(|b| (b.to_world([0.0; 3]), b.size[0].max(b.size[1]) * 1.6 + 30.0)),
            _ => None,
        };
        match target {
            Some((c, d)) => self.cam.frame(c, d),
            None => self.frame_all(),
        }
    }

    pub fn frame_all(&mut self) {
        let mut lo = [f32::MAX; 3];
        let mut hi = [f32::MIN; 3];
        let mut any = false;
        let mut grow = |p: [f32; 3]| {
            for i in 0..3 {
                lo[i] = lo[i].min(p[i]);
                hi[i] = hi[i].max(p[i]);
            }
            any = true;
        };
        for b in &self.project.boards {
            let (w, h) = (b.size[0] * 0.5, b.size[1] * 0.5);
            for c in [[-w, -h], [w, -h], [w, h], [-w, h]] {
                grow(b.to_world([c[0], c[1], 0.0]));
            }
        }
        let lib = self.lib.clone();
        for p in self.project.parts.clone() {
            let Some(fp) = self.scene.footprint(&lib, &p) else { continue };
            let (l, h) = footprint_bounds(&fp);
            for c in [[l[0], l[1], l[2]], [h[0], l[1], h[2]], [h[0], h[1], l[2]], [l[0], h[1], h[2]]] {
                grow(self.project.part_point_world(&p, c));
            }
        }
        if !any {
            self.cam.frame([0.0; 3], 220.0);
            return;
        }
        let c = [(lo[0] + hi[0]) * 0.5, (lo[1] + hi[1]) * 0.5, (lo[2] + hi[2]) * 0.3];
        let radius = len3(sub3(hi, lo)) * 0.5;
        // Fit the bounding sphere in the narrower field of view.
        let half_v = (self.cam.fov.to_radians() * 0.5).tan();
        let half = half_v.min(half_v * self.cam.aspect());
        self.cam.frame(c, (radius / half * 1.05).clamp(60.0, 3000.0));
    }

    // ----------------------------------------------------------------- picking

    fn pick(&mut self) -> Hover {
        let (o, d) = self.cam.mouse_ray();
        let mut h = Hover::default();
        let mut best_part = f32::MAX;
        let mut best_pad = f32::MAX;
        let lib = self.lib.clone();
        let parts: Vec<Part> = self.project.parts.clone();
        for part in &parts {
            let Some(fp) = self.scene.footprint(&lib, part) else { continue };
            let (origin, rot) = self.project.part_frame(part);
            let (s, c) = (-rot.to_radians()).sin_cos();
            let ro = sub3(o, origin);
            let lo_ = [ro[0] * c - ro[1] * s, ro[0] * s + ro[1] * c, ro[2]];
            let ld = [d[0] * c - d[1] * s, d[0] * s + d[1] * c, d[2]];
            let (blo, bhi) = footprint_bounds(&fp);
            // Breadboard contacts are not a body: clicking the plastic selects the board.
            let hit = if part.def == "breadboard" { None } else { ray_aabb(lo_, ld, blo, bhi) };
            if let Some(t) = hit {
                if t < best_part {
                    best_part = t;
                    h.part = Some(part.id);
                }
            }
            for pad in &fp.pads {
                let wp = self.project.part_point_world(part, [pad.pos[0], pad.pos[1], pad.z]);
                let r = (pad.size[0].max(pad.size[1]) * 0.5 + 0.2).max(0.7);
                // A pin standing in a breadboard hole wins over the hole.
                let bias = if part.def == "breadboard" { 0.3 } else { 0.0 };
                if let Some(t) = ray_sphere(o, d, wp, r).map(|t| t + bias) {
                    if t < best_pad {
                        best_pad = t;
                        h.pad = Some((PadRef::new(part.id, pad.name.clone()), wp));
                    }
                }
            }
        }
        let mut best_board = f32::MAX;
        for b in &self.project.boards {
            let top = b.position[2] + b.thickness;
            if let Some(p) = ray_plane_z(o, d, top) {
                let l = b.to_local(p);
                if b.contains_local(l[0], l[1]) {
                    let t = len3(sub3(p, o));
                    if t < best_board {
                        best_board = t;
                        h.board = Some((b.id, [l[0], l[1], 0.0]));
                    }
                }
            }
        }
        h.desk = ray_plane_z(o, d, 0.0);
        // Wires and traces (thin targets: generous tolerance that scales with distance).
        let mut best_wire = f32::MAX;
        for (i, w) in self.project.wires.clone().iter().enumerate() {
            let (Some(a), Some(b)) = (self.pad_pos(&w.a), self.pad_pos(&w.b)) else { continue };
            for seg in wire_points(a, b, wire_ends(&self.project, &lib, w)).windows(2) {
                let (dist, t) = ray_segment(o, d, seg[0], seg[1]);
                if dist < 1.2 + t * 0.004 && t < best_wire {
                    best_wire = t;
                    h.wire = Some(i);
                }
            }
        }
        let mut best_trace = f32::MAX;
        for (i, tr) in self.project.traces.clone().iter().enumerate() {
            let Some(b) = self.project.board(tr.board).cloned() else { continue };
            let (Some(a), Some(c)) = (self.pad_pos(&tr.a), self.pad_pos(&tr.b)) else { continue };
            let mut pts = vec![a];
            pts.extend(tr.points.iter().map(|p| b.to_world([p[0], p[1], 0.0])));
            pts.push(c);
            for seg in pts.windows(2) {
                let (s0, s1) = ([seg[0][0], seg[0][1], b.position[2] + b.thickness], [seg[1][0], seg[1][1], b.position[2] + b.thickness]);
                let (dist, t) = ray_segment(o, d, s0, s1);
                if dist < tr.width * 0.5 + 0.4 + t * 0.002 && t < best_trace {
                    best_trace = t;
                    h.trace = Some(i);
                }
            }
        }
        // Pads win over the part body they belong to; bodies in front of a pad win.
        if let Some((pad, _)) = &h.pad {
            if best_pad > best_part + 2.0 && h.part != Some(pad.part) {
                h.pad = None;
            }
        }
        // Things in front of the wire hide it.
        if best_wire > best_part.min(best_board) {
            h.wire = None;
        }
        if best_trace > best_part + 0.5 {
            h.trace = None;
        }
        h
    }

    pub fn pad_pos(&mut self, pad: &PadRef) -> Option<[f32; 3]> {
        let part = self.project.part(pad.part)?.clone();
        let fp = self.scene.footprint(&self.lib.clone(), &part)?;
        let p = fp.pad(&pad.pad)?;
        Some(self.project.part_point_world(&part, [p.pos[0], p.pos[1], p.z]))
    }

    /// Board-local or desk placement for the point under the mouse.
    fn placement_under_mouse(&self, free_standing: bool, offset: [f32; 2], exclude_board: Option<Id>) -> Option<(Placement, bool)> {
        let alt = unsafe { ffi::IsKeyDown(ffi::KeyboardKey::KEY_LEFT_ALT as i32) };
        let grid = self.snap_grid && !alt;
        if let Some((bid, _)) = self.hover.board.filter(|(b, _)| Some(*b) != exclude_board) {
            let b = self.project.board(bid)?;
            let (o, d) = self.cam.mouse_ray();
            let p = ray_plane_z(o, d, b.position[2] + b.thickness)?;
            let p = [p[0] + offset[0], p[1] + offset[1], p[2]];
            let mut l = b.to_local(p);
            if grid {
                l = [snap(l[0], 1.27), snap(l[1], 1.27), 0.0];
            }
            let ok = b.contains_local(l[0], l[1]);
            return Some((Placement { board: Some(bid), pos: [l[0], l[1], 0.0], rotation_deg: 0.0 }, ok));
        }
        let p = self.hover.desk?;
        let mut p = [p[0] + offset[0], p[1] + offset[1], 0.0];
        if grid {
            p = [snap(p[0], 1.0), snap(p[1], 1.0), 0.0];
        }
        Some((Placement { board: None, pos: p, rotation_deg: 0.0 }, free_standing))
    }

    /// On a breadboard, shift a placement so that the part's pins drop into holes (the
    /// first through-hole pin is snapped to the hole lattice).
    fn snap_to_holes(&self, def: &str, params: &cs_library::Params, pl: &mut Placement) {
        let alt = unsafe { ffi::IsKeyDown(ffi::KeyboardKey::KEY_LEFT_ALT as i32) };
        if !self.snap_grid || alt {
            return;
        }
        let Some(board) = pl.board.and_then(|b| self.project.board(b)) else { return };
        let cs_project::BoardKind::Breadboard(size) = &board.kind else { return };
        let Some(d) = self.lib.get(def) else { return };
        let fp = (d.footprint)(&d.normalize(params));
        let Some(pad) = fp.pads.iter().find(|p| p.drill.is_some()) else { return };
        let (s, c) = pl.rotation_deg.to_radians().sin_cos();
        let off = [pad.pos[0] * c - pad.pos[1] * s, pad.pos[0] * s + pad.pos[1] * c];
        let o = cs_library::parts::breadboard::grid_origin(size);
        let pitch = cs_library::parts::breadboard::PITCH;
        for k in 0..2 {
            let pin = pl.pos[k] + off[k];
            pl.pos[k] = ((pin - o[k]) / pitch).round() * pitch + o[k] - off[k];
        }
    }

    // ----------------------------------------------------------------- frame update

    /// Handle 3D-view input. `mouse_free` / `keys_free`: ImGui does not want them.
    pub fn update(&mut self, dt: f32, mouse_free: bool, keys_free: bool) {
        self.time = now();
        self.snap = self.worker.snapshot();
        self.toasts.retain(|t| t.until > self.time);
        let snap = self.snap.clone();
        for (id, st) in &snap.parts {
            if let Some(why) = &st.damaged {
                if self.known_damage.insert(*id) {
                    let name = self.project.part(*id).map(|p| p.refdes.clone()).unwrap_or_default();
                    self.error(format!("{name} burnt out: {why}"));
                }
            }
        }
        self.known_damage.retain(|id| snap.parts.get(id).is_some_and(|s| s.damaged.is_some()));
        let mut wheel = unsafe { ffi::GetMouseWheelMove() };
        if self.pending_frame {
            self.pending_frame = false;
            self.frame_all();
        }

        if self.flying {
            self.hover = Hover::default();
            self.fly_update(dt, keys_free, wheel);
            return;
        }
        if mouse_free && !self.cam.is_looking() {
            self.hover = self.pick();
        } else if !self.cam.is_looking() {
            self.hover = Hover::default();
        }

        // Knob interaction: the wheel turns a hovered knob instead of moving the camera.
        if mouse_free && wheel != 0.0 && !self.cam.is_looking() && self.tool == Tool::Select {
            if let Some(id) = self.hover.part {
                if self.turn_knob(id, wheel) {
                    wheel = 0.0;
                }
            }
        }
        self.cam.update(dt, mouse_free, keys_free, wheel);

        if keys_free {
            self.shortcuts();
        }
        if mouse_free && !self.cam.is_looking() {
            self.mouse_tools();
        }
        // Keyboard-typed keypad keys stay closed at least 120 ms (the firmware debounces).
        if !self.typed_keys.is_empty() {
            let any_down = unsafe { (32..349).any(|k| ffi::IsKeyDown(k)) };
            let t = now();
            let done: Vec<usize> = self.typed_keys.iter().filter(|(_, (_, at))| t - at > 0.12 && !any_down).map(|(k, _)| *k).collect();
            for k in done {
                if let Some((id, _)) = self.typed_keys.remove(&k) {
                    self.worker.send(Command::PressKey { part: id, key: k, pressed: false });
                }
            }
        }
        // Release a momentary button even if the mouse left the view.
        if unsafe { ffi::IsMouseButtonReleased(0) } {
            if let Some(id) = self.pressed.take() {
                self.worker.send(Command::Press { part: id, pressed: false });
            }
            if let Some((id, key)) = self.pressed_key.take() {
                self.worker.send(Command::PressKey { part: id, key, pressed: false });
            }
            self.finish_drag();
        }
        if let Drag::Part { .. } | Drag::Board { .. } | Drag::Gizmo { .. } = self.drag {
            self.update_drag();
        }
        self.sync_sim();
    }

    fn turn_knob(&mut self, id: Id, wheel: f32) -> bool {
        let Some(part) = self.project.part(id) else { return false };
        let Some(d) = self.lib.get(&part.def) else { return false };
        let Interaction::Knob(key) = d.interaction else { return false };
        let Some(spec) = (d.params)().into_iter().find(|s| s.key == key) else { return false };
        let cur = d.normalize(&part.params).get(key).map(|v| v.as_f64()).unwrap_or(0.0);
        let (min, max, step) = match spec.kind {
            ParamKind::Number { min, max, step, .. } => (min, max, step),
            ParamKind::Value { min, max, .. } => (min, max, (max - min) / 100.0),
            _ => return false,
        };
        let fine = unsafe { ffi::IsKeyDown(ffi::KeyboardKey::KEY_LEFT_SHIFT as i32) };
        let base = if fine { step } else { (step * 5.0).max((max - min) / 40.0) };
        let v = (cur + f64::from(wheel.signum()) * base).clamp(min, max);
        let v = (v / step).round() * step;
        self.set_param(id, key, ParamValue::Number(v), false);
        self.sel = Selection::Part(id);
        true
    }

    fn shortcuts(&mut self) {
        // The key queue also catches taps shorter than one frame.
        let mut queue = Vec::new();
        loop {
            let k = unsafe { ffi::GetKeyPressed() };
            if k == 0 {
                break;
            }
            queue.push(k);
        }
        let pressed = |k: ffi::KeyboardKey| unsafe { ffi::IsKeyPressed(k as i32) } || queue.contains(&(k as i32));
        let down = |k: ffi::KeyboardKey| unsafe { ffi::IsKeyDown(k as i32) };
        use ffi::KeyboardKey as K;
        let ctrl = down(K::KEY_LEFT_CONTROL) || down(K::KEY_RIGHT_CONTROL);
        let shift = down(K::KEY_LEFT_SHIFT) || down(K::KEY_RIGHT_SHIFT);
        // A selected keypad takes the digits, * (Backspace, Shift+8, numpad *) and
        // # (Enter, Shift+3, numpad Enter) while the bench runs.
        if self.running && !ctrl {
            if let Selection::Part(id) = self.sel {
                let is_keypad = self.project.part(id).and_then(|p| self.lib.get(&p.def)).is_some_and(|d| d.interaction == Interaction::Keypad);
                if is_keypad {
                    let digits = [K::KEY_ZERO, K::KEY_ONE, K::KEY_TWO, K::KEY_THREE, K::KEY_FOUR, K::KEY_FIVE, K::KEY_SIX, K::KEY_SEVEN, K::KEY_EIGHT, K::KEY_NINE];
                    let pad = [K::KEY_KP_0, K::KEY_KP_1, K::KEY_KP_2, K::KEY_KP_3, K::KEY_KP_4, K::KEY_KP_5, K::KEY_KP_6, K::KEY_KP_7, K::KEY_KP_8, K::KEY_KP_9];
                    let mut hits = Vec::new();
                    for d in 0..10 {
                        if pressed(digits[d]) || pressed(pad[d]) {
                            let idx = if d == 0 { 10 } else { d - 1 };
                            hits.push(match (shift, d) {
                                (true, 8) => 9,
                                (true, 3) => 11,
                                _ => idx,
                            });
                        }
                    }
                    if pressed(K::KEY_BACKSPACE) || pressed(K::KEY_KP_MULTIPLY) {
                        hits.push(9);
                    }
                    if pressed(K::KEY_ENTER) || pressed(K::KEY_KP_ENTER) {
                        hits.push(11);
                    }
                    for k in hits {
                        if !self.typed_keys.contains_key(&k) {
                            self.worker.send(Command::PressKey { part: id, key: k, pressed: true });
                        }
                        self.typed_keys.insert(k, (id, now()));
                    }
                    if !pressed(K::KEY_ESCAPE) && !pressed(K::KEY_DELETE) {
                        return;
                    }
                }
            }
        }
        if ctrl {
            if pressed(K::KEY_Z) {
                if shift {
                    self.redo()
                } else {
                    self.undo()
                }
            }
            if pressed(K::KEY_Y) {
                self.redo();
            }
            if pressed(K::KEY_D) {
                self.duplicate_selection();
            }
            return;
        }
        if pressed(K::KEY_DELETE) || pressed(K::KEY_BACKSPACE) {
            self.delete_selection();
        }
        if pressed(K::KEY_R) {
            self.rotate_selection(if shift { -90.0 } else { 90.0 });
        }
        if pressed(K::KEY_F) {
            self.frame_selection();
        }
        if pressed(K::KEY_ESCAPE) {
            if self.pending_pad.is_some() {
                self.pending_pad = None;
            } else if self.tool != Tool::Select {
                self.tool = Tool::Select;
            } else {
                self.sel = Selection::None;
            }
        }
        if pressed(K::KEY_F5) {
            self.set_running(!self.running);
        }
        if pressed(K::KEY_V) {
            self.show_voltage = !self.show_voltage;
        }
        if pressed(K::KEY_G) && !ctrl {
            self.start_flying();
        }
        for (k, t) in [(K::KEY_ONE, Tool::Select), (K::KEY_TWO, Tool::Wire), (K::KEY_THREE, Tool::Trace), (K::KEY_FOUR, Tool::Probe)] {
            if pressed(k) {
                self.tool = t;
                self.pending_pad = None;
            }
        }
    }

    fn mouse_tools(&mut self) {
        let clicked = unsafe { ffi::IsMouseButtonPressed(0) };
        let mouse = unsafe { ffi::GetMousePosition() };
        match self.tool.clone() {
            Tool::Place(def) => {
                if clicked {
                    let free = self.lib.get(&def).map(|d| d.free_standing).unwrap_or(false);
                    match self.placement_under_mouse(free, [0.0; 2], None) {
                        Some((mut pl, true)) => {
                            self.checkpoint();
                            pl.rotation_deg = self.ghost_rot;
                            let params = self.lib.get(&def).map(|d| d.default_params()).unwrap_or_default();
                            self.snap_to_holes(&def, &params, &mut pl);
                            let id = self.project.add_part(&self.lib, &def, pl.board, pl.pos, pl.rotation_deg);
                            self.sel = Selection::Part(id);
                            let shift = unsafe { ffi::IsKeyDown(ffi::KeyboardKey::KEY_LEFT_SHIFT as i32) };
                            if !shift {
                                self.tool = Tool::Select;
                            }
                        }
                        Some((_, false)) => self.error("This part must be placed on a board (perfboard / PCB)"),
                        None => {}
                    }
                }
            }
            Tool::Select => {
                if !clicked {
                    return;
                }
                let alt = unsafe { ffi::IsKeyDown(ffi::KeyboardKey::KEY_LEFT_ALT as i32) };
                let shift = unsafe { ffi::IsKeyDown(ffi::KeyboardKey::KEY_LEFT_SHIFT as i32) || ffi::IsKeyDown(ffi::KeyboardKey::KEY_RIGHT_SHIFT as i32) };
                if let Some(axis) = self.gizmo_hover() {
                    self.gizmo_orig = self.movers().into_iter().filter_map(|g| self.item_pos(g).map(|p| (g, p))).collect();
                    self.drag = Drag::Gizmo { axis, start: mouse, moved: false };
                    return;
                }
                if shift {
                    if let Some(id) = self.hover.part {
                        self.toggle_in_selection(GroupItem::Part(id));
                    } else if let Some((bid, _)) = self.hover.board {
                        self.toggle_in_selection(GroupItem::Board(bid));
                    } else {
                        self.drag = Drag::Box { start: mouse };
                    }
                    return;
                }
                if let Some(id) = self.hover.part {
                    self.sel = Selection::Part(id);
                    // Running: buttons and switches respond to clicks (Alt forces a move).
                    if self.running && !alt && self.interact(id) {
                        return;
                    }
                    if let Some(part) = self.project.part(id) {
                        let (origin, _) = self.project.part_frame(part);
                        let hit = self.cam.mouse_ray();
                        let plane = ray_plane_z(hit.0, hit.1, origin[2]).unwrap_or(origin);
                        self.drag = Drag::Part { id, offset: [origin[0] - plane[0], origin[1] - plane[1]], start: mouse, moved: false };
                    }
                } else if let Some(i) = self.hover.wire {
                    self.sel = Selection::Wire(i);
                } else if let Some(i) = self.hover.trace {
                    self.sel = Selection::Trace(i);
                } else if let Some((bid, _)) = self.hover.board {
                    self.sel = Selection::Board(bid);
                    if let (Some(b), Some(p)) = (self.project.board(bid), self.hover.desk) {
                        self.drag = Drag::Board { id: bid, offset: [b.position[0] - p[0], b.position[1] - p[1]], start: mouse, moved: false };
                    }
                } else {
                    self.sel = Selection::None;
                    self.drag = Drag::Box { start: mouse };
                }
            }
            Tool::Wire | Tool::Trace => {
                if !clicked {
                    return;
                }
                let Some((pad, _)) = self.hover.pad.clone() else {
                    self.pending_pad = None;
                    return;
                };
                match self.pending_pad.take() {
                    None => self.pending_pad = Some(pad),
                    Some(a) if a == pad => {}
                    Some(a) => {
                        if self.tool == Tool::Wire {
                            self.checkpoint();
                            self.project.add_wire(a, pad.clone(), self.wire_color);
                            self.sel = Selection::Wire(self.project.wires.len() - 1);
                        } else {
                            let ba = self.project.part(a.part).and_then(|p| p.placement.board);
                            let bb = self.project.part(pad.part).and_then(|p| p.placement.board);
                            match (ba, bb) {
                                (Some(x), Some(y)) if x == y && self.project.board(x).is_some_and(|b| b.is_breadboard()) => {
                                    self.error("A breadboard has no copper. Use jumper wires (2), or push pins into the same strip.");
                                    self.pending_pad = Some(a);
                                    return;
                                }
                                (Some(x), Some(y)) if x == y => {
                                    self.checkpoint();
                                    self.project.add_trace(x, a, pad.clone(), self.trace_width);
                                    self.sel = Selection::Trace(self.project.traces.len() - 1);
                                }
                                _ => {
                                    self.error("Traces connect pads on the same board. Use a jumper wire between boards or to desk parts.");
                                    self.pending_pad = Some(a);
                                    return;
                                }
                            }
                        }
                        // Chain: keep routing from the last pad.
                        self.pending_pad = Some(pad);
                    }
                }
            }
            Tool::Probe => {
                if clicked {
                    if let Some((pad, _)) = self.hover.pad.clone() {
                        self.toggle_probe(pad);
                    }
                }
            }
        }
    }

    /// Any buzzer on the running bench is energised.
    pub fn buzzing(&self) -> bool {
        self.running && self.snap.running && self.project.parts.iter().any(|p| p.def == "buzzer" && self.snap.parts.get(&p.id).is_some_and(|s| s.actuated && s.damaged.is_none()))
    }

    /// Click interaction on a running bench. Returns true if the part reacted.
    fn interact(&mut self, id: Id) -> bool {
        let Some(part) = self.project.part(id) else { return false };
        let Some(d) = self.lib.get(&part.def) else { return false };
        match d.interaction {
            Interaction::Momentary => {
                self.worker.send(Command::Press { part: id, pressed: true });
                self.pressed = Some(id);
                true
            }
            Interaction::Keypad => {
                let (origin, rot) = self.project.part_frame(part);
                let (o, d) = self.cam.mouse_ray();
                let Some(hit) = ray_plane_z(o, d, origin[2] + 1.3) else { return false };
                let (s, c) = (-rot.to_radians()).sin_cos();
                let (dx, dy) = (hit[0] - origin[0], hit[1] - origin[1]);
                let Some(key) = cs_library::parts::keypad_key_at([dx * c - dy * s, dx * s + dy * c]) else { return false };
                self.worker.send(Command::PressKey { part: id, key, pressed: true });
                self.pressed_key = Some((id, key));
                true
            }
            Interaction::Toggle => {
                let params = d.normalize(&part.params);
                let Some(spec) = (d.params)().into_iter().find(|s| s.live && matches!(s.kind, ParamKind::Bool)) else { return false };
                let v = !params.get(spec.key).map(|v| v.as_bool()).unwrap_or(false);
                self.set_param(id, spec.key, ParamValue::Bool(v), true);
                true
            }
            _ => false,
        }
    }

    fn update_drag(&mut self) {
        let mouse = unsafe { ffi::GetMousePosition() };
        match self.drag {
            Drag::Part { id, offset, start, moved } => {
                if !moved {
                    if (mouse.x - start.x).abs() + (mouse.y - start.y).abs() < 4.0 {
                        return;
                    }
                    self.checkpoint();
                    self.drag = Drag::Part { id, offset, start, moved: true };
                }
                let free = self.project.part(id).and_then(|p| self.lib.get(&p.def)).map(|d| d.free_standing).unwrap_or(false);
                if let Some((mut pl, ok)) = self.placement_under_mouse(free, offset, None) {
                    if let Some(p) = self.project.part(id) {
                        pl.rotation_deg = p.placement.rotation_deg;
                        let (def, params) = (p.def.clone(), p.params.clone());
                        self.snap_to_holes(&def, &params, &mut pl);
                    }
                    if ok {
                        if let Some(p) = self.project.part_mut(id) {
                            p.placement.board = pl.board;
                            p.placement.pos = pl.pos;
                        }
                    }
                }
            }
            Drag::Board { id, offset, start, moved } => {
                if !moved {
                    if (mouse.x - start.x).abs() + (mouse.y - start.y).abs() < 4.0 {
                        return;
                    }
                    self.checkpoint();
                    self.drag = Drag::Board { id, offset, start, moved: true };
                }
                let (o, d) = self.cam.mouse_ray();
                let grid = self.snap_grid;
                if let (Some(p), Some(b)) = (ray_plane_z(o, d, 0.0), self.project.board_mut(id)) {
                    let mut np = [p[0] + offset[0], p[1] + offset[1]];
                    if grid {
                        np = [snap(np[0], 1.0), snap(np[1], 1.0)];
                    }
                    b.position[0] = np[0];
                    b.position[1] = np[1];
                }
            }
            Drag::Gizmo { axis, start, moved } => {
                if !moved {
                    if (mouse.x - start.x).abs() + (mouse.y - start.y).abs() < 3.0 {
                        return;
                    }
                    self.checkpoint();
                    self.drag = Drag::Gizmo { axis, start, moved: true };
                }
                let Some((c, len)) = self.gizmo() else { return };
                // Pixels per millimetre along the axis on screen.
                let mut e = c;
                e[axis] += len;
                let (Some(c2), Some(e2)) = (self.cam.world_to_screen(c), self.cam.world_to_screen(e)) else { return };
                let (dx, dy) = (e2[0] - c2[0], e2[1] - c2[1]);
                let lpx = (dx * dx + dy * dy).sqrt();
                if lpx < 2.0 {
                    return;
                }
                let along = ((mouse.x - start.x) * dx + (mouse.y - start.y) * dy) / lpx;
                let mut mm = along / lpx * len;
                let alt = unsafe { ffi::IsKeyDown(ffi::KeyboardKey::KEY_LEFT_ALT as i32) };
                if self.snap_grid && !alt {
                    let step = if axis == 2 { 0.5 } else { 1.27 };
                    mm = (mm / step).round() * step;
                }
                for (g, p) in self.gizmo_orig.clone() {
                    let mut w = p;
                    w[axis] += mm;
                    self.set_item_pos(g, w);
                }
            }
            Drag::Box { .. } | Drag::None => {}
        }
    }

    fn finish_drag(&mut self) {
        if let Drag::Box { start } = self.drag {
            let m = unsafe { ffi::GetMousePosition() };
            let (x0, x1) = (start.x.min(m.x), start.x.max(m.x));
            let (y0, y1) = (start.y.min(m.y), start.y.max(m.y));
            if x1 - x0 > 4.0 && y1 - y0 > 4.0 {
                let inside = |p: Option<[f32; 2]>| p.is_some_and(|q| q[0] >= x0 && q[0] <= x1 && q[1] >= y0 && q[1] <= y1);
                let mut items = Vec::new();
                for b in &self.project.boards {
                    if inside(self.cam.world_to_screen(b.to_world([0.0; 3]))) {
                        items.push(GroupItem::Board(b.id));
                    }
                }
                for p in &self.project.parts {
                    if p.def == "breadboard" {
                        continue;
                    }
                    if inside(self.cam.world_to_screen(self.project.part_frame(p).0)) {
                        items.push(GroupItem::Part(p.id));
                    }
                }
                let shift = unsafe { ffi::IsKeyDown(ffi::KeyboardKey::KEY_LEFT_SHIFT as i32) };
                if shift {
                    let mut cur = self.selection_items();
                    for g in items {
                        if !cur.contains(&g) {
                            cur.push(g);
                        }
                    }
                    items = cur;
                }
                self.set_selection_items(items);
            }
        }
        self.drag = Drag::None;
    }

    /// Rubber band being dragged (screen corners), for the overlay.
    pub fn box_select(&self) -> Option<([f32; 2], [f32; 2])> {
        match self.drag {
            Drag::Box { start } => {
                let m = unsafe { ffi::GetMousePosition() };
                Some(([start.x, start.y], [m.x, m.y]))
            }
            _ => None,
        }
    }

    pub fn is_dragging(&self) -> bool {
        matches!(self.drag, Drag::Part { moved: true, .. } | Drag::Board { moved: true, .. } | Drag::Gizmo { moved: true, .. })
    }

    // ----------------------------------------------------------------- rendering

    pub fn highlights(&mut self) -> Highlights {
        let mut hl = Highlights::default();
        match self.sel {
            Selection::Part(id) => hl.selected_parts.push(id),
            Selection::Board(id) => hl.selected_boards.push(id),
            Selection::Wire(i) => hl.selected_wire = Some(i),
            Selection::Trace(i) => hl.selected_trace = Some(i),
            Selection::Group => {
                for g in &self.group {
                    match g {
                        GroupItem::Part(id) => hl.selected_parts.push(*id),
                        GroupItem::Board(id) => hl.selected_boards.push(*id),
                    }
                }
            }
            Selection::None => {}
        }
        if let Some((c, len)) = self.gizmo() {
            let hot = match self.drag {
                Drag::Gizmo { axis, .. } => Some(axis),
                _ => self.gizmo_hover(),
            };
            hl.gizmo = Some((c, len, hot));
        }
        hl.hover_part = self.hover.part;
        hl.hover_pad = self.hover.pad.as_ref().map(|p| p.0.clone());
        hl.show_voltage = self.show_voltage;
        hl.probes = self.probes.clone();
        // Highlight the whole net of the hovered (or pending) pad.
        let focus = self.pending_pad.clone().or_else(|| hl.hover_pad.clone());
        if let Some(pad) = focus {
            let layout = &self.snap.layout;
            if let Some(n) = layout.pad_net.get(&pad) {
                hl.net_pads = layout.pad_net.iter().filter(|(_, m)| *m == n).map(|(p, _)| p.clone()).collect();
            } else {
                hl.net_pads.push(pad);
            }
        }
        if let Tool::Place(def) = &self.tool {
            let free = self.lib.get(def).map(|d| d.free_standing).unwrap_or(false);
            if let Some((mut pl, ok)) = self.placement_under_mouse(free, [0.0; 2], None) {
                pl.rotation_deg = self.ghost_rot;
                let params = self.lib.get(def).map(|d| d.default_params()).unwrap_or_default();
                self.snap_to_holes(def, &params, &mut pl);
                hl.ghost = Some((Part { id: Id::MAX, def: def.clone(), refdes: String::new(), params, placement: pl, attached_to: None }, ok));
            }
        }
        if let Some(a) = self.pending_pad.clone() {
            if let Some(pa) = self.pad_pos(&a) {
                let end = self.hover.pad.as_ref().map(|p| p.1).or_else(|| {
                    let (o, d) = self.cam.mouse_ray();
                    let z = self.hover.board.and_then(|(b, _)| self.project.board(b)).map(|b| b.position[2] + b.thickness).unwrap_or(0.0);
                    ray_plane_z(o, d, z)
                });
                if let Some(e) = end {
                    hl.rubber = Some((pa, e));
                }
            }
        }
        hl
    }

    pub fn render_3d(&mut self) {
        let mut hl = self.highlights();
        // Glued parts and gear trains follow the motors.
        let mut angles = std::collections::HashMap::new();
        for p in &self.project.parts {
            if cs_project::assembly::is_actuator(&p.def) {
                if let Some(st) = self.snap.parts.get(&p.id) {
                    let mut a = st.angle;
                    if cs_library::ParamsExt::s(&p.params, "spin") == "CW" {
                        a = -a;
                    }
                    angles.insert(p.id, a);
                }
            }
        }
        hl.motion = cs_project::assembly::solve(&self.project, &self.lib, &angles).xform;
        let snap = self.snap.clone();
        let lib = self.lib.clone();
        // Scene borrows the project immutably while mutating its own caches.
        let project = std::mem::replace(&mut self.project, Project::new(""));
        self.scene.outdoor = self.flying;
        self.scene.render(&self.cam, &project, &lib, &snap, &hl);
        self.project = project;
    }

    /// Short description of a pad for tooltips: "U1.5 (PB0)".
    pub fn pad_name(&mut self, pad: &PadRef) -> String {
        let Some(part) = self.project.part(pad.part).cloned() else { return pad.pad.clone() };
        let label = self.scene.footprint(&self.lib.clone(), &part).and_then(|fp| fp.pad(&pad.pad).map(|p| p.label.clone())).unwrap_or_default();
        if label.is_empty() || label == pad.pad {
            format!("{}.{}", part.refdes, pad.pad)
        } else {
            format!("{}.{} ({label})", part.refdes, pad.pad)
        }
    }

    pub fn categories(&self) -> Vec<(Category, Vec<(&'static str, &'static str, &'static str)>)> {
        Category::ALL
            .iter()
            .map(|c| (*c, self.lib.by_category(*c).filter(|d| d.id != "breadboard").map(|d| (d.id, d.name, d.description)).collect::<Vec<_>>()))
            .filter(|(_, v)| !v.is_empty())
            .collect()
    }
}
