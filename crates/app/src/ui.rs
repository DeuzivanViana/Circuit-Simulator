//! Dear ImGui panels: menu bar, toolbar, library, properties, inspector, serial monitor,
//! oscilloscope, warnings, BOM and status bar. Panels dock around a pass-through
//! central node that shows the 3D bench.

use std::collections::HashMap;
use std::path::PathBuf;

use cs_engine::units::{format_si, parse_value};
use cs_library::{ParamKind, ParamValue};
use cs_project::{examples, Command, Id, PadRef, SolderMask};
use imgui::{sys, Condition, StyleColor, TableColumnSetup, TableFlags, TreeNodeFlags, Ui, WindowFlags};

use crate::app::{App, Selection, Tool, WIRE_COLORS};
use crate::imgui_rl::UiFonts;
use crate::scene::voltage_color;

const ACCENT: [f32; 4] = [46.0 / 255.0, 214.0 / 255.0, 194.0 / 255.0, 1.0];
const DIM: [f32; 4] = [0.59, 0.62, 0.66, 1.0];
const FAINT: [f32; 4] = [0.36, 0.39, 0.43, 1.0];
const WARN: [f32; 4] = [0.94, 0.70, 0.25, 1.0];
const DANGER: [f32; 4] = [0.93, 0.33, 0.36, 1.0];
const PROBE_COLORS: [[f32; 4]; 4] = [[0.18, 0.84, 0.76, 1.0], [0.95, 0.75, 0.25, 1.0], [0.85, 0.40, 0.95, 1.0], [0.45, 0.70, 1.0, 1.0]];

const W_LIBRARY: &str = "Library";
const W_PROPS: &str = "Properties";
const W_INSPECT: &str = "Inspector";
const W_SERIAL: &str = "Serial monitor";
const W_SCOPE: &str = "Oscilloscope";
const W_WARN: &str = "Warnings";
const W_BOM: &str = "Bill of materials";

static DOCKSPACE: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);

pub struct UiState {
    pub show_library: bool,
    pub show_props: bool,
    pub show_inspector: bool,
    pub show_serial: bool,
    pub show_scope: bool,
    pub show_warnings: bool,
    pub show_bom: bool,
    pub show_help: bool,
    pub show_about: bool,
    pub search: String,
    serial_input: String,
    serial_part: Option<Id>,
    serial_autoscroll: bool,
    file_dialog: Option<FileDialog>,
    board_dialog: Option<([f32; 2], String)>,
    edit_buffers: HashMap<String, String>,
    buffers_for: Option<Selection>,
    pub layout_built: bool,
    pub quit: bool,
    scope_window: f32,
}

#[derive(Clone, PartialEq)]
enum FileMode {
    Open,
    SaveAs,
}

struct FileDialog {
    mode: FileMode,
    path: String,
    entries: Vec<PathBuf>,
}

impl UiState {
    pub fn new(layout_exists: bool) -> Self {
        Self {
            show_library: true,
            show_props: true,
            show_inspector: true,
            show_serial: true,
            show_scope: true,
            show_warnings: true,
            show_bom: false,
            show_help: false,
            show_about: false,
            search: String::new(),
            serial_input: String::new(),
            serial_part: None,
            serial_autoscroll: true,
            file_dialog: None,
            board_dialog: None,
            edit_buffers: HashMap::new(),
            buffers_for: None,
            layout_built: layout_exists,
            quit: false,
            scope_window: 0.0,
        }
    }

    pub fn open_dialog(&mut self, app: &App, mode_open: bool) {
        let mode = if mode_open { FileMode::Open } else { FileMode::SaveAs };
        let path = app.path.as_ref().map(|p| p.display().to_string()).unwrap_or_else(|| {
            let dir = std::env::current_dir().unwrap_or_default();
            let name = if app.project.name.is_empty() { "project".to_string() } else { app.project.name.replace(' ', "_").to_lowercase() };
            dir.join(format!("{name}.json")).display().to_string()
        });
        let mut d = FileDialog { mode, path, entries: Vec::new() };
        refresh_entries(&mut d, app);
        self.file_dialog = Some(d);
    }
}

fn refresh_entries(d: &mut FileDialog, app: &App) {
    let mut dirs = vec![std::env::current_dir().unwrap_or_default(), app.assets.join("projects")];
    if let Some(parent) = PathBuf::from(&d.path).parent() {
        if parent.is_dir() {
            dirs.insert(0, parent.to_path_buf());
        }
    }
    let mut out = Vec::new();
    for dir in dirs {
        if let Ok(rd) = std::fs::read_dir(&dir) {
            for e in rd.flatten() {
                let p = e.path();
                if p.extension().map(|x| x == "json").unwrap_or(false) && !out.contains(&p) {
                    out.push(p);
                }
            }
        }
    }
    out.sort();
    d.entries = out;
}

/// Build the default dock layout (first run or View > Reset layout).
unsafe fn build_layout(dockspace: u32, size: [f32; 2]) {
    sys::igDockBuilderRemoveNode(dockspace);
    sys::igDockBuilderAddNode(dockspace, (sys::ImGuiDockNodeFlags_PassthruCentralNode | (1 << 10)) as i32);
    sys::igDockBuilderSetNodeSize(dockspace, sys::ImVec2 { x: size[0], y: size[1] });
    let mut center = dockspace;
    let mut left = 0;
    let mut right = 0;
    let mut bottom = 0;
    let mut right_bottom = 0;
    sys::igDockBuilderSplitNode(center, sys::ImGuiDir_Left, 0.17, &mut left, &mut center);
    sys::igDockBuilderSplitNode(center, sys::ImGuiDir_Right, 0.24, &mut right, &mut center);
    sys::igDockBuilderSplitNode(center, sys::ImGuiDir_Down, 0.27, &mut bottom, &mut center);
    sys::igDockBuilderSplitNode(right, sys::ImGuiDir_Down, 0.45, &mut right_bottom, &mut right);
    let mut bottom_right = 0;
    sys::igDockBuilderSplitNode(bottom, sys::ImGuiDir_Right, 0.42, &mut bottom_right, &mut bottom);
    let dock = |name: &str, node: u32| {
        let c = std::ffi::CString::new(name).unwrap();
        sys::igDockBuilderDockWindow(c.as_ptr(), node);
    };
    dock(W_LIBRARY, left);
    dock(W_PROPS, right);
    dock(W_INSPECT, right_bottom);
    dock(W_WARN, right_bottom);
    dock(W_SCOPE, bottom);
    dock(W_SERIAL, bottom_right);
    dock(W_BOM, bottom_right);
    sys::igDockBuilderFinish(dockspace);
}

pub fn draw(ui: &Ui, fonts: &UiFonts, st: &mut UiState, app: &mut App) {
    let menu_h = menu_bar(ui, st, app);
    status_bar(ui, fonts, app);
    let dockspace = unsafe {
        let vp = sys::igGetMainViewport();
        sys::igDockSpaceOverViewport(vp, sys::ImGuiDockNodeFlags_PassthruCentralNode as i32, std::ptr::null())
    };
    DOCKSPACE.store(dockspace, std::sync::atomic::Ordering::Relaxed);
    let (cx, cw) = central_rect(ui);
    let (cy, ch) = central_rect_y(ui);
    if cw > 10.0 && ch > 10.0 {
        app.cam.viewport = [cx, cy, cw, ch];
    }
    if !st.layout_built {
        st.layout_built = true;
        let ds = ui.io().display_size;
        unsafe { build_layout(dockspace, [ds[0], ds[1] - menu_h]) };
    }
    if st.buffers_for != Some(app.sel) {
        st.edit_buffers.clear();
        st.buffers_for = Some(app.sel);
    }
    toolbar(ui, fonts, app, menu_h);
    if let Some((a, b)) = app.box_select() {
        let dl = ui.get_foreground_draw_list();
        let (lo, hi) = ([a[0].min(b[0]), a[1].min(b[1])], [a[0].max(b[0]), a[1].max(b[1])]);
        dl.add_rect(lo, hi, [ACCENT[0], ACCENT[1], ACCENT[2], 0.12]).filled(true).build();
        dl.add_rect(lo, hi, ACCENT).thickness(1.0).build();
    }
    if app.flying {
        flight_hud(ui, fonts, app);
    }
    // Windows sharing a dock node: the one submitted last gets the visible tab.
    if st.show_warnings {
        warnings(ui, st, app);
    }
    if st.show_bom {
        bom(ui, st, app);
    }
    if st.show_library {
        library(ui, fonts, st, app);
    }
    if st.show_props {
        properties(ui, fonts, st, app);
    }
    if st.show_inspector {
        inspector(ui, fonts, st, app);
    }
    if st.show_serial {
        serial(ui, fonts, st, app);
    }
    if st.show_scope {
        scope(ui, fonts, st, app);
    }
    hover_tooltip(ui, fonts, app);
    toasts(ui, app);
    dialogs(ui, fonts, st, app);
}

// ------------------------------------------------------------------------- menu

fn menu_bar(ui: &Ui, st: &mut UiState, app: &mut App) -> f32 {
    let mut h = 0.0;
    ui.main_menu_bar(|| {
        h = ui.window_size()[1];
        ui.menu("File", || {
            if ui.menu_item_config("New").shortcut("Ctrl+N").build() {
                app.set_project(cs_project::Project::new("Untitled"), None);
            }
            if ui.menu_item_config("Open…").shortcut("Ctrl+O").build() {
                st.open_dialog(app, true);
            }
            if ui.menu_item_config("Save").shortcut("Ctrl+S").build() {
                save(st, app);
            }
            if ui.menu_item("Save as…") {
                st.open_dialog(app, false);
            }
            ui.separator();
            if ui.menu_item("Quit") {
                st.quit = true;
            }
        });
        ui.menu("Edit", || {
            if ui.menu_item_config("Undo").shortcut("Ctrl+Z").enabled(app.can_undo()).build() {
                app.undo();
            }
            if ui.menu_item_config("Redo").shortcut("Ctrl+Y").enabled(app.can_redo()).build() {
                app.redo();
            }
            ui.separator();
            let has = app.sel != Selection::None;
            if ui.menu_item_config("Rotate 90°").shortcut("R").enabled(has).build() {
                app.rotate_selection(90.0);
            }
            if ui.menu_item_config("Duplicate").shortcut("Ctrl+D").enabled(matches!(app.sel, Selection::Part(_))).build() {
                app.duplicate_selection();
            }
            if ui.menu_item_config("Delete").shortcut("Del").enabled(has).build() {
                app.delete_selection();
            }
            ui.separator();
            ui.checkbox("Snap to grid (hold Alt to bypass)", &mut app.snap_grid);
        });
        ui.menu("Add", || {
            ui.text_disabled("Boards (perfboard / PCB groups)");
            for (name, size) in [("Perfboard 50×70", [50.0, 70.0]), ("Perfboard 70×90", [70.0, 90.0]), ("PCB 100×80", [100.0, 80.0]), ("PCB 160×100", [160.0, 100.0])] {
                if ui.menu_item(name) {
                    app.add_board(name, size);
                }
            }
            if ui.menu_item("Custom board…") {
                st.board_dialog = Some(([80.0, 60.0], "Board".into()));
            }
            ui.separator();
            ui.text_disabled("Solderless breadboards");
            for (label, size) in [("Breadboard 830 (full)", "830"), ("Breadboard 830, bottom rail removed", "830-T"), ("Breadboard 830, top rail removed", "830-B"), ("Breadboard 400 (half)", "400"), ("Breadboard 170 (mini)", "170")] {
                if ui.menu_item(label) {
                    app.add_breadboard(size);
                }
            }
            ui.separator();
            ui.text_disabled("Components: pick them in the Library panel");
        });
        ui.menu("Examples", || {
            for e in examples::all() {
                if ui.menu_item(e.title) {
                    app.load_example(e.id);
                }
                if ui.is_item_hovered() {
                    ui.tooltip(|| {
                        ui.text(e.title);
                        let _w = ui.push_text_wrap_pos_with_pos(320.0);
                        ui.text_colored(DIM, e.description);
                    });
                }
            }
        });
        ui.menu("Simulation", || {
            let label = if app.running { "Pause" } else { "Run" };
            if ui.menu_item_config(label).shortcut("F5").build() {
                app.set_running(!app.running);
            }
            if ui.menu_item("Replace burnt parts") {
                app.worker.send(cs_project::Command::Repair(None));
            }
            if ui.menu_item("Reset (power cycle)") {
                app.reset_sim();
            }
            ui.separator();
            ui.text_disabled("Speed (simulated s per real s)");
            for s in [0.01, 0.1, 0.25, 1.0] {
                if ui.menu_item_config(format!("× {s}")).selected((app.speed - s).abs() < 1e-9).build() {
                    app.set_speed(s);
                }
            }
            ui.separator();
            let mut cr = app.project.settings.conductor_resistance;
            if ui.checkbox("Copper & wire resistance", &mut cr) {
                app.checkpoint();
                app.project.settings.conductor_resistance = cr;
            }
            let mut drc = app.project.settings.drc_shorts;
            if ui.checkbox("Copper DRC shorts", &mut drc) {
                app.checkpoint();
                app.project.settings.drc_shorts = drc;
            }
            if ui.is_item_hovered() {
                ui.tooltip_text("Tracks that touch or cross, tracks over foreign pads and overlapping pads short their nets, as they would on the real board.");
            }
            let mut tol = app.project.settings.tolerances;
            if ui.checkbox("Component tolerances", &mut tol) {
                app.checkpoint();
                app.project.settings.tolerances = tol;
            }
        });
        ui.menu("View", || {
            ui.checkbox(W_LIBRARY, &mut st.show_library);
            ui.checkbox(W_PROPS, &mut st.show_props);
            ui.checkbox(W_INSPECT, &mut st.show_inspector);
            ui.checkbox(W_SERIAL, &mut st.show_serial);
            ui.checkbox(W_SCOPE, &mut st.show_scope);
            ui.checkbox(W_WARN, &mut st.show_warnings);
            ui.checkbox(W_BOM, &mut st.show_bom);
            ui.separator();
            ui.checkbox("Voltage overlay (V)", &mut app.show_voltage);
            ui.checkbox("Shadows", &mut app.scene.shadows);
            if ui.menu_item_config("Frame all").build() {
                app.frame_all();
            }
            if ui.menu_item("Reset layout") {
                st.layout_built = false;
            }
        });
        ui.menu("Help", || {
            if ui.menu_item("Controls") {
                st.show_help = true;
            }
            if ui.menu_item("About") {
                st.show_about = true;
            }
        });
        // Project name on the right.
        let name = format!("{}{}", app.project.name, if app.dirty { " •" } else { "" });
        let w = ui.calc_text_size(&name)[0];
        let avail = ui.window_size()[0];
        ui.same_line_with_pos(avail - w - 16.0);
        ui.text_colored(DIM, name);
    });
    h
}

fn save(st: &mut UiState, app: &mut App) {
    match app.path.clone() {
        Some(p) => app.save_as(&p),
        None => st.open_dialog(app, false),
    }
}

pub fn global_shortcuts(ui: &Ui, st: &mut UiState, app: &mut App) {
    if ui.io().want_text_input {
        return;
    }
    let ctrl = ui.io().key_ctrl;
    if ctrl && ui.is_key_pressed(imgui::Key::S) {
        save(st, app);
    }
    if ctrl && ui.is_key_pressed(imgui::Key::O) {
        st.open_dialog(app, true);
    }
    if ctrl && ui.is_key_pressed(imgui::Key::N) {
        app.set_project(cs_project::Project::new("Untitled"), None);
    }
    if ui.is_key_pressed(imgui::Key::F1) {
        st.show_help = !st.show_help;
    }
}

// ------------------------------------------------------------------------- toolbar

fn toolbar(ui: &Ui, fonts: &UiFonts, app: &mut App, menu_h: f32) {
    let (cx, cw) = central_rect(ui);
    let flags = WindowFlags::NO_DECORATION | WindowFlags::ALWAYS_AUTO_RESIZE | WindowFlags::NO_SAVED_SETTINGS | WindowFlags::NO_FOCUS_ON_APPEARING | WindowFlags::NO_NAV | WindowFlags::NO_DOCKING;
    ui.window("##toolbar")
        .flags(flags)
        .position([cx + cw * 0.5, menu_h + 10.0], Condition::Always)
        .position_pivot([0.5, 0.0])
        .bg_alpha(0.92)
        .build(|| {
            let _f = ui.push_font(fonts.bold);
            let tools = [(Tool::Select, "Select", "1"), (Tool::Wire, "Wire", "2"), (Tool::Trace, "Trace", "3"), (Tool::Probe, "Probe", "4")];
            for (i, (t, label, key)) in tools.iter().enumerate() {
                if i > 0 {
                    ui.same_line();
                }
                let active = std::mem::discriminant(&app.tool) == std::mem::discriminant(t);
                let _c = active.then(|| (ui.push_style_color(StyleColor::Button, [0.07, 0.20, 0.20, 1.0]), ui.push_style_color(StyleColor::Text, ACCENT)));
                if ui.button(label) {
                    app.tool = t.clone();
                    app.pending_pad = None;
                }
                drop(_c);
                if ui.is_item_hovered() {
                    ui.tooltip_text(format!("{} tool ({key})", t.label()));
                }
            }
            if let Tool::Place(def) = &app.tool {
                ui.same_line();
                let name = app.lib.get(def).map(|d| d.name).unwrap_or("?");
                ui.text_colored(ACCENT, format!("Placing {name}  ·  R rotate  ·  Shift keep  ·  Esc"));
            }
            ui.same_line();
            ui.text_colored(FAINT, "|");
            ui.same_line();
            let run_label = if app.running { "■ Pause" } else { "▶ Run" };
            let _c = (!app.running).then(|| ui.push_style_color(StyleColor::Text, ACCENT));
            if ui.button(run_label) {
                app.set_running(!app.running);
            }
            drop(_c);
            ui.same_line();
            if ui.button("↻ Reset") {
                app.reset_sim();
            }
            if app.snap.rc {
                ui.same_line();
                let label = if app.flying { "▲ Land (G)" } else { "▲ Fly (G)" };
                let _c = app.flying.then(|| ui.push_style_color(StyleColor::Text, ACCENT));
                if ui.button(label) {
                    if app.flying {
                        app.stop_flying();
                    } else {
                        app.start_flying();
                    }
                }
                drop(_c);
                if ui.is_item_hovered() {
                    ui.tooltip_text("Flight mode: the keyboard or a gamepad becomes the RC transmitter and the camera follows the airframe");
                }
            }
            ui.same_line();
            let snap = app.snap.clone();
            drop(_f);
            let _m = ui.push_font(fonts.mono);
            ui.text_colored(if snap.running { ACCENT } else { DIM }, format!("t = {}", fmt_time(snap.time)));
            if app.tool == Tool::Wire {
                ui.same_line();
                for (i, (c, name)) in WIRE_COLORS.iter().enumerate() {
                    let col = [f32::from(c[0]) / 255.0, f32::from(c[1]) / 255.0, f32::from(c[2]) / 255.0, 1.0];
                    if ui.color_button_config(format!("##wc{i}"), col).size([16.0, 16.0]).build() {
                        app.wire_color = *c;
                    }
                    if ui.is_item_hovered() {
                        ui.tooltip_text(*name);
                    }
                    ui.same_line_with_spacing(0.0, 3.0);
                }
            }
            if app.tool == Tool::Trace {
                ui.same_line();
                ui.set_next_item_width(110.0);
                ui.slider_config("##tw", 0.2, 3.0).display_format("%.2f mm").build(&mut app.trace_width);
            }
        });
}

/// Transmitter and airframe state while flying.
fn flight_hud(ui: &Ui, fonts: &UiFonts, app: &mut App) {
    let (cx, _) = central_rect(ui);
    let (cy, ch) = central_rect_y(ui);
    let flags = WindowFlags::NO_DECORATION | WindowFlags::ALWAYS_AUTO_RESIZE | WindowFlags::NO_SAVED_SETTINGS | WindowFlags::NO_FOCUS_ON_APPEARING | WindowFlags::NO_NAV | WindowFlags::NO_DOCKING | WindowFlags::NO_INPUTS;
    let s = app.sticks;
    let readouts = app.flight_readouts();
    let spinning = app.motors_spinning();
    ui.window("##flight")
        .flags(flags)
        .position([cx + 14.0, cy + ch - 14.0], Condition::Always)
        .position_pivot([0.0, 1.0])
        .bg_alpha(0.85)
        .build(|| {
            {
                let _f = ui.push_font(fonts.bold);
                if s.arm && spinning {
                    ui.text_colored([0.95, 0.35, 0.35, 1.0], "ARMED");
                } else if s.arm {
                    ui.text_colored([0.95, 0.75, 0.3, 1.0], "ARMING…");
                } else {
                    ui.text_colored(DIM, "DISARMED");
                }
                ui.same_line();
                ui.text_colored(ACCENT, if s.acro { "ACRO" } else { "ANGLE" });
                ui.same_line();
                ui.text_colored(DIM, if app.pad_active { "· gamepad" } else { "· keyboard" });
            }
            let _m = ui.push_font(fonts.mono);
            let bar = |label: &str, v: f64, centred: bool| {
                ui.text(format!("{label:<4}"));
                ui.same_line();
                let frac = if centred { ((v + 1.0) * 0.5) as f32 } else { v as f32 };
                imgui::ProgressBar::new(frac.clamp(0.0, 1.0)).size([150.0, 12.0]).overlay_text(format!("{:+.0}%", v * 100.0)).build(ui);
            };
            bar("THR", s.throttle, false);
            bar("ROLL", s.roll, true);
            bar("PIT", s.pitch, true);
            bar("YAW", s.yaw, true);
            ui.separator();
            for (k, v) in &readouts {
                ui.text_colored(DIM, format!("{k:<15}"));
                ui.same_line();
                ui.text(v);
            }
            if s.arm && !spinning {
                ui.text_colored([0.95, 0.75, 0.3, 1.0], "Motors stopped: the flight controller arms only");
                ui.text_colored([0.95, 0.75, 0.3, 1.0], "with the throttle at zero (X, then Enter twice)");
            } else if spinning && s.throttle < 0.3 {
                ui.text_colored(DIM, "Hold W: it lifts off at about 38 % throttle");
            }
            ui.separator();
            ui.text_colored(FAINT, "Enter arm · W/S throttle · arrows pitch/roll");
            ui.text_colored(FAINT, "A/D yaw · M acro · X cut · wheel zoom · G exit");
        });
}

/// Screen x and width of the central (3D) area, approximated from the side docks.
fn central_rect(ui: &Ui) -> (f32, f32) {
    unsafe {
        let node = sys::igDockBuilderGetCentralNode(DOCKSPACE.load(std::sync::atomic::Ordering::Relaxed));
        if !node.is_null() {
            return ((*node).Pos.x, (*node).Size.x);
        }
    }
    (0.0, ui.io().display_size[0])
}

fn central_rect_y(ui: &Ui) -> (f32, f32) {
    unsafe {
        let node = sys::igDockBuilderGetCentralNode(DOCKSPACE.load(std::sync::atomic::Ordering::Relaxed));
        if !node.is_null() {
            return ((*node).Pos.y, (*node).Size.y);
        }
    }
    (0.0, ui.io().display_size[1])
}

// ------------------------------------------------------------------------- library

fn library(ui: &Ui, fonts: &UiFonts, st: &mut UiState, app: &mut App) {
    let mut open = st.show_library;
    ui.window(W_LIBRARY).opened(&mut open).size([280.0, 600.0], Condition::FirstUseEver).build(|| {
        ui.set_next_item_width(-1.0);
        ui.input_text("##search", &mut st.search).hint("Search components…").build();
        ui.spacing();
        let q = st.search.to_lowercase();
        for (cat, items) in app.categories() {
            let items: Vec<_> = items.into_iter().filter(|(id, name, desc)| q.is_empty() || name.to_lowercase().contains(&q) || id.contains(&q) || desc.to_lowercase().contains(&q)).collect();
            if items.is_empty() {
                continue;
            }
            let flags = if q.is_empty() { TreeNodeFlags::DEFAULT_OPEN } else { TreeNodeFlags::DEFAULT_OPEN | TreeNodeFlags::empty() };
            let header = {
                let _f = ui.push_font(fonts.bold);
                ui.collapsing_header(format!("{}##cat", cat.label()), flags)
            };
            if !header {
                continue;
            }
            for (id, name, desc) in items {
                let selected = app.tool == Tool::Place(id.to_string());
                if ui.selectable_config(format!("  {name}##{id}")).selected(selected).build() {
                    app.tool = Tool::Place(id.to_string());
                    app.ghost_rot = 0.0;
                    app.pending_pad = None;
                }
                if ui.is_item_hovered() {
                    ui.tooltip(|| {
                        let _f = ui.push_font(fonts.bold);
                        ui.text(name);
                        drop(_f);
                        let _w = ui.push_text_wrap_pos_with_pos(340.0);
                        ui.text_colored(DIM, desc);
                        let free = app.lib.get(id).map(|d| d.free_standing).unwrap_or(false);
                        ui.text_colored(FAINT, if free { "Desk or board" } else { "Mounts on a board" });
                    });
                }
            }
        }
    });
    st.show_library = open;
}

// ------------------------------------------------------------------------- properties

fn properties(ui: &Ui, fonts: &UiFonts, st: &mut UiState, app: &mut App) {
    let mut open = st.show_props;
    ui.window(W_PROPS).opened(&mut open).size([320.0, 420.0], Condition::FirstUseEver).build(|| match app.sel {
        Selection::None => {
            project_props(ui, fonts, app);
        }
        Selection::Part(id) => part_props(ui, fonts, st, app, id),
        Selection::Board(id) => board_props(ui, fonts, app, id),
        Selection::Wire(i) => wire_props(ui, fonts, app, i),
        Selection::Trace(i) => trace_props(ui, fonts, app, i),
        Selection::Group => group_props(ui, fonts, app),
    });
    st.show_props = open;
}

/// "Glued to" selector: the part rides on the chosen part's horn / shaft / gear.
fn glue_ui(ui: &Ui, app: &mut App, part: &cs_project::Part) {
    let ids: Vec<Id> = app.project.parts.iter().filter(|p| p.id != part.id && p.def != "breadboard" && !app.attached_below(part.id, p.id)).map(|p| p.id).collect();
    let mut labels = vec!["(not glued)".to_string()];
    let mut cur = 0;
    for (i, pid) in ids.iter().enumerate() {
        let p = app.project.part(*pid).unwrap();
        let name = app.lib.get(&p.def).map_or(p.def.as_str(), |d| d.name);
        labels.push(format!("{}  {}", p.refdes, name));
        if part.attached_to == Some(*pid) {
            cur = i + 1;
        }
    }
    if ui.combo_simple_string("Glued to", &mut cur, &labels) {
        app.checkpoint();
        let target = if cur == 0 { None } else { Some(ids[cur - 1]) };
        if let Some(p) = app.project.part_mut(part.id) {
            p.attached_to = target;
        }
    }
    if ui.is_item_hovered() {
        ui.tooltip_text("Glue it to a servo or motor and it turns with the horn / shaft (its mass and inertia load the motor), or to any other part to move with it.");
    }
    ui.same_line();
    if ui.small_button("Touching") {
        app.glue_to_touching(part.id);
    }
    if ui.is_item_hovered() {
        ui.tooltip_text("Glue it to the part it touches (the one whose box overlaps it most).");
    }
}

fn group_props(ui: &Ui, fonts: &UiFonts, app: &mut App) {
    let n = app.group.len();
    let boards = app.group.iter().filter(|g| matches!(g, crate::app::GroupItem::Board(_))).count();
    heading(ui, fonts, &format!("{n} items selected"));
    ui.text_colored(DIM, format!("{} parts · {} boards", n - boards, boards));
    ui.text_wrapped("Drag the arrows (red X, green Y, blue Z) to move them together. Shift+click adds or removes an item, drag on empty space for a box selection.");
    ui.spacing();
    if ui.button("Rotate 90°") {
        app.rotate_selection(90.0);
    }
    ui.same_line();
    let _c = ui.push_style_color(StyleColor::Text, DANGER);
    if ui.button("Delete all") {
        app.delete_selection();
    }
}

fn heading(ui: &Ui, fonts: &UiFonts, text: &str) {
    let _f = ui.push_font(fonts.big);
    ui.text(text);
}

fn project_props(ui: &Ui, fonts: &UiFonts, app: &mut App) {
    heading(ui, fonts, "Project");
    let mut name = app.project.name.clone();
    if ui.input_text("Name", &mut name).build() {
        app.project.name = name;
        app.dirty = true;
    }
    let mut desc = app.project.description.clone();
    if ui.input_text_multiline("##desc", &mut desc, [-1.0, 70.0]).build() {
        app.project.description = desc;
        app.dirty = true;
    }
    ui.spacing();
    ui.text_colored(DIM, format!("{} boards · {} parts · {} traces · {} wires", app.project.boards.len(), app.project.parts.len(), app.project.traces.len(), app.project.wires.len()));
    ui.spacing();
    ui.separator();
    ui.text_colored(FAINT, "Select a part, board, wire or trace to edit it.");
    ui.text_colored(FAINT, "Add components from the Library, boards from Add.");
}

fn part_props(ui: &Ui, fonts: &UiFonts, st: &mut UiState, app: &mut App, id: Id) {
    let Some(part) = app.project.part(id).cloned() else { return };
    let lib = app.lib.clone();
    let Some(def) = lib.get(&part.def) else {
        ui.text_colored(DANGER, format!("Unknown component '{}'", part.def));
        return;
    };
    heading(ui, fonts, &format!("{}  {}", part.refdes, def.name));
    {
        let _w = ui.push_text_wrap_pos_with_pos(0.0);
        ui.text_colored(DIM, def.description);
    }
    ui.spacing();
    let mut refdes = part.refdes.clone();
    if ui.input_text("Reference", &mut refdes).enter_returns_true(true).build() && !refdes.is_empty() {
        app.checkpoint();
        if let Some(p) = app.project.part_mut(id) {
            p.refdes = refdes;
        }
    }
    if def.free_standing {
        glue_ui(ui, app, &part);
    }
    ui.spacing();
    {
        let _f = ui.push_font(fonts.bold);
        ui.text("Parameters");
    }
    let params = def.normalize(&part.params);
    for spec in (def.params)() {
        let cur = params.get(spec.key).cloned().unwrap_or(spec.default.clone());
        let label = format!("{}{}##{}", spec.label, if spec.live { " ●" } else { "" }, spec.key);
        match &spec.kind {
            ParamKind::Choice(options) => {
                let mut opts: Vec<String> = options.clone();
                let is_fw = spec.key == "firmware";
                if is_fw {
                    for f in app.fw.list() {
                        if !opts.contains(&f) {
                            opts.push(f);
                        }
                    }
                }
                let cur_s = cur.as_str().to_string();
                if !opts.contains(&cur_s) {
                    opts.push(cur_s.clone());
                }
                let mut idx = opts.iter().position(|o| *o == cur_s).unwrap_or(0);
                if ui.combo_simple_string(&label, &mut idx, &opts) {
                    app.set_param(id, spec.key, ParamValue::Choice(opts[idx].clone()), true);
                }
                if is_fw {
                    let key = format!("fw{id}");
                    let buf = st.edit_buffers.entry(key).or_insert_with(|| if cur_s.contains('/') { cur_s.clone() } else { String::new() });
                    ui.set_next_item_width(-60.0);
                    let enter = ui.input_text("##fwpath", buf).hint("/path/to/sketch.ino.hex").enter_returns_true(true).build();
                    ui.same_line();
                    if (ui.button("Load") || enter) && !buf.trim().is_empty() {
                        let path = buf.trim().to_string();
                        match app.fw.load(&path) {
                            Ok(_) => {
                                app.set_param(id, spec.key, ParamValue::Choice(path.clone()), true);
                                app.reset_sim();
                                app.info(format!("Firmware {path} loaded"));
                            }
                            Err(e) => app.error(e),
                        }
                    }
                    ui.text_colored(FAINT, "Arduino IDE: Sketch › Export compiled Binary (.hex)");
                }
            }
            ParamKind::Value { unit, series, min, max } => {
                let v = cur.as_f64();
                let key = format!("v{}", spec.key);
                let buf = st.edit_buffers.entry(key.clone()).or_insert_with(|| format_si(v, unit));
                ui.set_next_item_width(ui.calc_item_width() - 52.0);
                if ui.input_text(format!("##{}", spec.key), buf).enter_returns_true(true).build() {
                    match parse_value(buf) {
                        Some(nv) if nv >= *min && nv <= *max => {
                            let nv = series.map(|s| s.nearest(nv)).unwrap_or(nv);
                            *buf = format_si(nv, unit);
                            app.set_param(id, spec.key, ParamValue::Number(nv), !spec.live);
                        }
                        _ => {
                            app.error(format!("{}: enter a value between {} and {}", spec.label, format_si(*min, unit), format_si(*max, unit)));
                            *buf = format_si(v, unit);
                        }
                    }
                }
                ui.same_line_with_spacing(0.0, 2.0);
                let step = |up: bool| {
                    let nv = match series {
                        Some(s) => s.step(v, up),
                        None => v * if up { 1.1 } else { 1.0 / 1.1 },
                    }
                    .clamp(*min, *max);
                    (nv, format_si(nv, unit))
                };
                let mut change = None;
                if ui.small_button(format!("-##{}", spec.key)) {
                    change = Some(step(false));
                }
                ui.same_line_with_spacing(0.0, 2.0);
                if ui.small_button(format!("+##{}", spec.key)) {
                    change = Some(step(true));
                }
                ui.same_line();
                ui.text(spec.label);
                if let Some((nv, text)) = change {
                    st.edit_buffers.insert(key, text);
                    app.set_param(id, spec.key, ParamValue::Number(nv), !spec.live);
                }
            }
            ParamKind::Number { unit, min, max, step } => {
                let mut v = cur.as_f64() as f32;
                let decimals = if *step >= 1.0 { 0 } else if *step >= 0.1 { 1 } else if *step >= 0.01 { 2 } else { 3 };
                let fmt = format!("%.{decimals}f {}", unit.replace('%', "%%"));
                if ui.slider_config(&label, *min as f32, *max as f32).display_format(&fmt).build(&mut v) {
                    let nv = ((f64::from(v) / step).round() * step).clamp(*min, *max);
                    app.set_param(id, spec.key, ParamValue::Number(nv), false);
                }
                if ui.is_item_activated() && !spec.live {
                    app.checkpoint();
                }
            }
            ParamKind::Bool => {
                let mut b = cur.as_bool();
                if ui.checkbox(&label, &mut b) {
                    app.set_param(id, spec.key, ParamValue::Bool(b), true);
                }
            }
        }
    }
    if (def.params)().iter().any(|s| s.live) {
        ui.text_colored(FAINT, "● live: changes apply while the simulation runs");
    }
    ui.spacing();
    {
        let _f = ui.push_font(fonts.bold);
        ui.text("Placement");
    }
    let board_name = part.placement.board.and_then(|b| app.project.board(b)).map(|b| b.name.clone()).unwrap_or_else(|| "Desk".into());
    ui.text_colored(DIM, format!("On: {board_name}"));
    let mut pos = [part.placement.pos[0], part.placement.pos[1]];
    if imgui::Drag::new("Position (mm)").speed(0.1).display_format("%.2f").build_array(ui, &mut pos) {
        if let Some(p) = app.project.part_mut(id) {
            p.placement.pos[0] = pos[0];
            p.placement.pos[1] = pos[1];
        }
        app.dirty = true;
    }
    if ui.is_item_activated() {
        app.checkpoint();
    }
    let mut rot = part.placement.rotation_deg;
    if imgui::Drag::new("Rotation (°)").speed(1.0).display_format("%.0f").build(ui, &mut rot) {
        if let Some(p) = app.project.part_mut(id) {
            p.placement.rotation_deg = rot.rem_euclid(360.0);
        }
        app.dirty = true;
    }
    if ui.is_item_activated() {
        app.checkpoint();
    }
    ui.spacing();
    if ui.button("Rotate 90°") {
        app.rotate_selection(90.0);
    }
    ui.same_line();
    if ui.button("Duplicate") {
        app.duplicate_selection();
    }
    ui.same_line();
    let _c = ui.push_style_color(StyleColor::Text, DANGER);
    if ui.button("Delete") {
        app.delete_selection();
    }
}

fn board_props(ui: &Ui, fonts: &UiFonts, app: &mut App, id: Id) {
    let Some(b) = app.project.board(id).cloned() else { return };
    heading(ui, fonts, &b.name);
    ui.text_colored(DIM, "A board groups parts: they move with it and traces stay on it.");
    ui.spacing();
    let mut nb = b.clone();
    let mut changed = false;
    let mut activated = false;
    changed |= ui.input_text("Name", &mut nb.name).build();
    changed |= imgui::Drag::new("Size (mm)").speed(0.5).range(5.0, 500.0).display_format("%.1f").build_array(ui, &mut nb.size);
    activated |= ui.is_item_activated();
    let mut pos = [nb.position[0], nb.position[1]];
    if imgui::Drag::new("Position (mm)").speed(0.5).display_format("%.1f").build_array(ui, &mut pos) {
        nb.position[0] = pos[0];
        nb.position[1] = pos[1];
        changed = true;
    }
    activated |= ui.is_item_activated();
    changed |= imgui::Drag::new("Rotation (°)").speed(1.0).display_format("%.0f").build(ui, &mut nb.rotation_deg);
    activated |= ui.is_item_activated();
    let thick = [0.8f32, 1.0, 1.2, 1.6, 2.0];
    let labels: Vec<String> = thick.iter().map(|t| format!("{t} mm")).collect();
    let mut ti = thick.iter().position(|t| (t - nb.thickness).abs() < 1e-3).unwrap_or(3);
    if ui.combo_simple_string("Thickness", &mut ti, &labels) {
        nb.thickness = thick[ti];
        changed = true;
        activated = true;
    }
    let masks: Vec<&str> = SolderMask::ALL.iter().map(|m| m.label()).collect();
    let mut mi = SolderMask::ALL.iter().position(|m| *m == nb.mask).unwrap_or(0);
    if ui.combo_simple_string("Solder mask", &mut mi, &masks) {
        nb.mask = SolderMask::ALL[mi];
        changed = true;
        activated = true;
    }
    let cu = [0.5f32, 1.0, 2.0];
    let cul: Vec<String> = cu.iter().map(|c| format!("{c} oz ({:.0} µm)", c * 35.0)).collect();
    let mut ci = cu.iter().position(|c| (c - nb.copper_oz).abs() < 1e-3).unwrap_or(1);
    if ui.combo_simple_string("Copper", &mut ci, &cul) {
        nb.copper_oz = cu[ci];
        changed = true;
        activated = true;
    }
    changed |= imgui::Drag::new("Corner radius").speed(0.1).range(0.0, 20.0).display_format("%.1f mm").build(ui, &mut nb.corner_radius);
    activated |= ui.is_item_activated();
    if activated {
        app.checkpoint();
    }
    if changed {
        if let Some(bm) = app.project.board_mut(id) {
            *bm = nb;
        }
        app.dirty = true;
    }
    ui.spacing();
    let n = app.project.parts.iter().filter(|p| p.placement.board == Some(id)).count();
    ui.text_colored(DIM, format!("{n} parts on this board"));
    if !b.is_breadboard() {
        ui.spacing();
        ui.separator();
        ui.text("Copper");
        let traces: Vec<&cs_project::Trace> = app.project.traces.iter().filter(|t| t.board == id).collect();
        let vias: usize = traces.iter().map(|t| t.vias().len()).sum();
        let bottom = traces.iter().any(|t| (0..=t.points.len()).any(|i| t.layer(i) == 1));
        ui.text_colored(DIM, format!("{} tracks · {} vias · {}", traces.len(), vias, if bottom { "2 layers" } else { "1 layer" }));
        let shorts = app.snap.layout.drc.iter().filter(|(bid, _)| *bid == id).count();
        if shorts > 0 {
            ui.text_colored(DANGER, format!("DRC: {shorts} copper shorts (red rings)"));
        } else {
            ui.text_colored(ACCENT, "DRC: no copper touching");
        }
        if ui.button("Autoroute (2 layers, 0.25 mm / 0.15 mm)") {
            app.autoroute(id);
        }
        if ui.is_item_hovered() {
            ui.tooltip_text("Keeps the connections of the tracks on this board and lays them again with real clearances, top and bottom copper and vias. Connections it cannot fit become bodge wires.");
        }
    }
    let _c = ui.push_style_color(StyleColor::Text, DANGER);
    if ui.button("Delete board and its parts") {
        app.delete_selection();
    }
}

fn wire_props(ui: &Ui, fonts: &UiFonts, app: &mut App, i: usize) {
    let Some(w) = app.project.wires.get(i).cloned() else { return };
    heading(ui, fonts, "Jumper wire");
    let (a, b) = (app.pad_name(&w.a), app.pad_name(&w.b));
    ui.text(format!("{a}  ↔  {b}"));
    if let (Some(pa), Some(pb)) = (app.pad_pos(&w.a), app.pad_pos(&w.b)) {
        let d = crate::gfx::len3(crate::gfx::sub3(pa, pb));
        ui.text_colored(DIM, format!("Span {:.1} mm · {} AWG · {:.1} mΩ/m", d, w.awg, w.ohms_per_metre() * 1e3));
    }
    ui.spacing();
    ui.text("Colour");
    for (k, (c, name)) in WIRE_COLORS.iter().enumerate() {
        let col = [f32::from(c[0]) / 255.0, f32::from(c[1]) / 255.0, f32::from(c[2]) / 255.0, 1.0];
        if ui.color_button_config(format!("##wcol{k}"), col).size([22.0, 22.0]).build() {
            app.checkpoint();
            app.project.wires[i].color = *c;
            app.wire_color = *c;
        }
        if ui.is_item_hovered() {
            ui.tooltip_text(*name);
        }
        ui.same_line();
    }
    ui.new_line();
    let awgs = [20u8, 22, 24, 26, 28];
    let labels: Vec<String> = awgs.iter().map(|a| format!("{a} AWG")).collect();
    let mut ai = awgs.iter().position(|a| *a == w.awg).unwrap_or(1);
    if ui.combo_simple_string("Gauge", &mut ai, &labels) {
        app.checkpoint();
        app.project.wires[i].awg = awgs[ai];
    }
    ui.spacing();
    let _c = ui.push_style_color(StyleColor::Text, DANGER);
    if ui.button("Delete wire") {
        app.delete_selection();
    }
}

fn trace_props(ui: &Ui, fonts: &UiFonts, app: &mut App, i: usize) {
    let Some(t) = app.project.traces.get(i).cloned() else { return };
    heading(ui, fonts, "Copper trace");
    let (a, b) = (app.pad_name(&t.a), app.pad_name(&t.b));
    ui.text(format!("{a}  ↔  {b}"));
    let len = cs_project::netlist::trace_length(&app.project, &app.lib, &t);
    let oz = app.project.board(t.board).map(|b| b.copper_oz).unwrap_or(1.0);
    let r = 1.72e-8 * len * 1e-3 / (f64::from(t.width) * 1e-3 * f64::from(oz) * 35e-6);
    ui.text_colored(DIM, format!("Length {:.1} mm · R ≈ {}", len, format_si(r, "Ω")));
    let layers: Vec<u8> = (0..=t.points.len()).map(|i| t.layer(i)).collect();
    let desc = if layers.iter().all(|&l| l == 0) { "top copper".to_string() } else if layers.iter().all(|&l| l == 1) { "bottom copper".to_string() } else { format!("top and bottom, {} vias", t.vias().len()) };
    ui.text_colored(DIM, desc);
    let mut w = t.width;
    if ui.slider_config("Width", 0.15, 5.0).display_format("%.2f mm").build(&mut w) {
        app.project.traces[i].width = w;
        app.dirty = true;
    }
    if ui.is_item_activated() {
        app.checkpoint();
    }
    // IPC-2221 external layer, 10 °C rise: I = k·ΔT^0.44·A^0.725 (A in mil²).
    let area_mil2 = f64::from(w) / 0.0254 * f64::from(oz) * 1.378;
    let imax = 0.048 * 10f64.powf(0.44) * area_mil2.powf(0.725);
    ui.text_colored(FAINT, format!("IPC-2221: ~{imax:.2} A for a 10 °C rise"));
    ui.spacing();
    let _c = ui.push_style_color(StyleColor::Text, DANGER);
    if ui.button("Delete trace") {
        app.delete_selection();
    }
}

// ------------------------------------------------------------------------- inspector

fn inspector(ui: &Ui, fonts: &UiFonts, st: &mut UiState, app: &mut App) {
    let mut open = st.show_inspector;
    ui.window(W_INSPECT).opened(&mut open).size([320.0, 300.0], Condition::FirstUseEver).build(|| {
        let snap = app.snap.clone();
        let Selection::Part(id) = app.sel else {
            ui.text_colored(FAINT, "Select a part to see live readouts and pad voltages.");
            if let Some(err) = &snap.error {
                ui.text_colored(DANGER, err);
            }
            return;
        };
        let Some(part) = app.project.part(id).cloned() else { return };
        heading(ui, fonts, &part.refdes);
        if let Some(ps) = snap.parts.get(&id) {
            if let Some(why) = &ps.damaged {
                ui.text_colored(DANGER, "✖ Destroyed");
                ui.text_wrapped(why);
                if ui.button("Replace with a new one") {
                    app.worker.send(cs_project::Command::Repair(Some(id)));
                }
                ui.separator();
            } else if ps.overload {
                ui.text_colored(DANGER, "⚠ Operating outside its rating");
            }
            if !ps.readouts.is_empty() {
                if let Some(_t) = ui.begin_table_with_flags("readouts", 2, TableFlags::ROW_BG | TableFlags::SIZING_STRETCH_PROP) {
                    for (k, v) in &ps.readouts {
                        ui.table_next_row();
                        ui.table_next_column();
                        ui.text_colored(DIM, k);
                        ui.table_next_column();
                        let _m = ui.push_font(fonts.mono);
                        ui.text(v);
                    }
                }
            }
        } else {
            ui.text_colored(FAINT, "Not simulated yet.");
        }
        ui.spacing();
        let _f = ui.push_font(fonts.bold);
        ui.text("Pads");
        drop(_f);
        let Some(fp) = app.scene.footprint(&app.lib.clone(), &part) else { return };
        if let Some(_t) = ui.begin_table_with_flags("pads", 4, TableFlags::ROW_BG | TableFlags::SIZING_STRETCH_PROP | TableFlags::BORDERS_INNER_H) {
            ui.table_setup_column_with(TableColumnSetup { name: "Pad", init_width_or_weight: 0.6, ..TableColumnSetup::new("Pad") });
            ui.table_setup_column("Function");
            ui.table_setup_column("Voltage");
            ui.table_setup_column_with(TableColumnSetup { name: "Probe", init_width_or_weight: 0.5, ..TableColumnSetup::new("Probe") });
            ui.table_headers_row();
            for pad in &fp.pads {
                let pr = PadRef::new(id, pad.name.clone());
                ui.table_next_row();
                ui.table_next_column();
                ui.text(&pad.name);
                ui.table_next_column();
                ui.text_colored(DIM, &pad.label);
                ui.table_next_column();
                let _m = ui.push_font(fonts.mono);
                match snap.pad_voltage(&pr) {
                    Some(v) => {
                        let c = voltage_color((v / 5.0).clamp(-1.0, 1.0));
                        ui.text_colored([f32::from(c[0]) / 255.0 * 0.5 + 0.5, f32::from(c[1]) / 255.0 * 0.5 + 0.5, f32::from(c[2]) / 255.0 * 0.5 + 0.5, 1.0], format!("{v:>8.3} V"));
                    }
                    None => ui.text_colored(FAINT, "   —"),
                }
                drop(_m);
                ui.table_next_column();
                let mut on = app.probes.contains(&pr);
                if ui.checkbox(format!("##p{}", pad.name), &mut on) {
                    app.toggle_probe(pr);
                }
            }
        }
    });
    st.show_inspector = open;
}

// ------------------------------------------------------------------------- serial

fn serial(ui: &Ui, fonts: &UiFonts, st: &mut UiState, app: &mut App) {
    let mut open = st.show_serial;
    ui.window(W_SERIAL).opened(&mut open).size([420.0, 260.0], Condition::FirstUseEver).build(|| {
        let snap = app.snap.clone();
        // The ATtiny85 has no USART, so it has no serial port to show.
        let mut ids: Vec<Id> = snap.serial.keys().copied().filter(|id| app.project.part(*id).is_some_and(|p| !p.def.starts_with("attiny"))).collect();
        ids.sort();
        if ids.is_empty() {
            ui.text_colored(FAINT, "No microcontroller with a serial port in this project.");
            return;
        }
        if let Selection::Part(sel) = app.sel {
            if ids.contains(&sel) {
                st.serial_part = Some(sel);
            }
        }
        let cur = st.serial_part.filter(|p| ids.contains(p)).unwrap_or(ids[0]);
        st.serial_part = Some(cur);
        let names: Vec<String> = ids.iter().map(|i| app.project.part(*i).map(|p| p.refdes.clone()).unwrap_or_default()).collect();
        let mut idx = ids.iter().position(|i| *i == cur).unwrap_or(0);
        ui.set_next_item_width(110.0);
        if ui.combo_simple_string("##port", &mut idx, &names) {
            st.serial_part = Some(ids[idx]);
        }
        ui.same_line();
        ui.checkbox("Autoscroll", &mut st.serial_autoscroll);
        ui.same_line();
        ui.text_colored(FAINT, "UART · 8N1 · baud from firmware");
        let text = snap.serial.get(&cur).cloned().unwrap_or_default();
        let h = ui.content_region_avail()[1] - ui.frame_height_with_spacing();
        ui.child_window("##serial_out").size([0.0, h.max(40.0)]).border(true).build(|| {
            let _m = ui.push_font(fonts.mono);
            ui.text(&text);
            if st.serial_autoscroll && ui.scroll_y() >= ui.scroll_max_y() - 40.0 {
                ui.set_scroll_here_y_with_ratio(1.0);
            }
        });
        ui.set_next_item_width(-60.0);
        let enter = ui.input_text("##serial_in", &mut st.serial_input).hint("Send to the MCU (Enter)").enter_returns_true(true).build();
        ui.same_line();
        if (ui.button("Send") || enter) && !st.serial_input.is_empty() {
            let mut bytes = st.serial_input.clone().into_bytes();
            bytes.push(b'\n');
            app.worker.send(Command::Serial { part: cur, bytes });
            st.serial_input.clear();
        }
    });
    st.show_serial = open;
}

// ------------------------------------------------------------------------- oscilloscope

fn scope(ui: &Ui, fonts: &UiFonts, st: &mut UiState, app: &mut App) {
    let mut open = st.show_scope;
    ui.window(W_SCOPE).opened(&mut open).size([620.0, 260.0], Condition::FirstUseEver).build(|| {
        let snap = app.snap.clone();
        if app.probes.is_empty() {
            ui.text_colored(FAINT, "No probes. Use the Probe tool (4) and click pads, or tick pads in the Inspector.");
            return;
        }
        // Legend.
        for (i, pad) in app.probes.clone().iter().enumerate() {
            if i > 0 {
                ui.same_line();
            }
            let col = PROBE_COLORS[i % PROBE_COLORS.len()];
            let v = snap.pad_voltage(pad);
            let name = app.pad_name(pad);
            ui.text_colored(col, format!("■ {name}"));
            ui.same_line();
            let _m = ui.push_font(fonts.mono);
            ui.text(v.map(|v| format!("{v:.3} V")).unwrap_or_else(|| "—".into()));
            drop(_m);
            ui.same_line();
            if ui.small_button(format!("×##rm{i}")) {
                app.toggle_probe(pad.clone());
            }
        }
        ui.same_line();
        ui.set_next_item_width(120.0);
        let windows = ["auto", "1 ms", "10 ms", "100 ms", "1 s", "5 s"];
        let secs = [0.0f32, 1e-3, 1e-2, 0.1, 1.0, 5.0];
        let mut wi = secs.iter().position(|s| (*s - st.scope_window).abs() < 1e-9).unwrap_or(0);
        if ui.combo_simple_string("Window", &mut wi, &windows) {
            st.scope_window = secs[wi];
        }

        let avail = ui.content_region_avail();
        let size = [avail[0].max(100.0), avail[1].max(60.0)];
        let p0 = ui.cursor_screen_pos();
        let p1 = [p0[0] + size[0], p0[1] + size[1]];
        ui.invisible_button("##scope", size);
        let dl = ui.get_window_draw_list();
        dl.add_rect(p0, p1, [0.035, 0.04, 0.045, 1.0]).filled(true).rounding(4.0).build();

        let series: Vec<(usize, &Vec<[f32; 2]>)> = snap.probes.iter().filter_map(|(pad, s)| app.probes.iter().position(|p| p == pad).map(|i| (i, s))).collect();
        let t_end = series.iter().filter_map(|(_, s)| s.last().map(|p| p[0])).fold(f32::MIN, f32::max);
        let t_first = series.iter().filter_map(|(_, s)| s.first().map(|p| p[0])).fold(f32::MAX, f32::min);
        if t_end == f32::MIN {
            return;
        }
        let span = if st.scope_window > 0.0 { st.scope_window } else { (t_end - t_first).max(1e-4) };
        let t0 = t_end - span;
        let (mut vmin, mut vmax) = (0.0f32, 1.0f32);
        for (_, s) in &series {
            for p in s.iter().filter(|p| p[0] >= t0) {
                vmin = vmin.min(p[1]);
                vmax = vmax.max(p[1]);
            }
        }
        // Ignore numerical noise around 0 V so the axis does not drop to -1 V.
        if vmin > -0.05 {
            vmin = 0.0;
        }
        let vstep = nice_step((vmax - vmin) / 5.0);
        vmin = (vmin / vstep).floor() * vstep;
        vmax = ((vmax / vstep).ceil() * vstep).max(vmin + vstep);
        let pad_l = 44.0;
        let (gx0, gy0, gx1, gy1) = (p0[0] + pad_l, p0[1] + 8.0, p1[0] - 8.0, p1[1] - 20.0);
        let x_of = |t: f32| gx0 + (t - t0) / span * (gx1 - gx0);
        let y_of = |v: f32| gy1 - (v - vmin) / (vmax - vmin) * (gy1 - gy0);
        let grid = [1.0, 1.0, 1.0, 0.06];
        let label = [0.55, 0.58, 0.62, 1.0];
        let mut v = vmin;
        while v <= vmax + vstep * 0.01 {
            let y = y_of(v);
            dl.add_line([gx0, y], [gx1, y], grid).build();
            dl.add_text([p0[0] + 4.0, y - 7.0], label, format!("{v:.1}V"));
            v += vstep;
        }
        let tstep = nice_step(span / 6.0);
        let mut t = (t0 / tstep).ceil() * tstep;
        while t <= t_end {
            let x = x_of(t);
            dl.add_line([x, gy0], [x, gy1], grid).build();
            dl.add_text([x - 14.0, gy1 + 3.0], label, fmt_time(f64::from(t)));
            t += tstep;
        }
        for (i, s) in &series {
            let col = PROBE_COLORS[*i % PROBE_COLORS.len()];
            let raw: Vec<[f32; 2]> = s.iter().filter(|p| p[0] >= t0 - span * 0.01).map(|p| [x_of(p[0]).max(gx0), y_of(p[1])]).collect();
            let pts = decimate(&raw);
            if pts.len() >= 2 {
                dl.add_polyline(pts, col).thickness(1.6).build();
            }
        }
        // Cursor readout.
        if ui.is_item_hovered() {
            let m = ui.io().mouse_pos;
            if m[0] >= gx0 && m[0] <= gx1 {
                dl.add_line([m[0], gy0], [m[0], gy1], [1.0, 1.0, 1.0, 0.25]).build();
                let tc = t0 + (m[0] - gx0) / (gx1 - gx0) * span;
                ui.tooltip(|| {
                    let _m = ui.push_font(fonts.mono);
                    ui.text(format!("t = {}", fmt_time(f64::from(tc))));
                    for (i, s) in &series {
                        if let Some(p) = s.iter().min_by(|a, b| (a[0] - tc).abs().total_cmp(&(b[0] - tc).abs())) {
                            ui.text_colored(PROBE_COLORS[*i % PROBE_COLORS.len()], format!("{:.4} V", p[1]));
                        }
                    }
                });
            }
        }
    });
    st.show_scope = open;
}

/// Reduce a screen-space polyline to the minimum and maximum of each pixel column, so
/// long histories draw fast without losing short spikes.
fn decimate(pts: &[[f32; 2]]) -> Vec<[f32; 2]> {
    if pts.len() < 2000 {
        return pts.to_vec();
    }
    let mut out = Vec::with_capacity(4000);
    let mut i = 0;
    while i < pts.len() {
        let col = pts[i][0].floor();
        let (mut lo, mut hi) = (pts[i], pts[i]);
        let first = pts[i];
        let mut last = pts[i];
        while i < pts.len() && pts[i][0].floor() == col {
            let p = pts[i];
            if p[1] < lo[1] {
                lo = p;
            }
            if p[1] > hi[1] {
                hi = p;
            }
            last = p;
            i += 1;
        }
        out.push(first);
        let (a, b) = if lo[0] <= hi[0] { (lo, hi) } else { (hi, lo) };
        out.push([col, a[1]]);
        out.push([col + 0.5, b[1]]);
        out.push(last);
    }
    out
}

fn nice_step(raw: f32) -> f32 {
    if raw <= 0.0 || !raw.is_finite() {
        return 1.0;
    }
    let mag = 10f32.powf(raw.log10().floor());
    let n = raw / mag;
    let m = if n < 1.5 {
        1.0
    } else if n < 3.5 {
        2.0
    } else if n < 7.5 {
        5.0
    } else {
        10.0
    };
    m * mag
}

pub fn fmt_time(t: f64) -> String {
    if t.abs() < 1e-3 {
        format!("{:.0} µs", t * 1e6)
    } else if t.abs() < 1.0 {
        format!("{:.1} ms", t * 1e3)
    } else {
        format!("{t:.3} s")
    }
}

// ------------------------------------------------------------------------- warnings / BOM

fn warnings(ui: &Ui, st: &mut UiState, app: &mut App) {
    let mut open = st.show_warnings;
    ui.window(W_WARN).opened(&mut open).size([320.0, 200.0], Condition::FirstUseEver).build(|| {
        let snap = app.snap.clone();
        let mut any = false;
        if let Some(e) = &snap.error {
            any = true;
            ui.text_colored(DANGER, format!("× {e}"));
        }
        for w in &snap.layout.warnings {
            any = true;
            let _w = ui.push_text_wrap_pos_with_pos(0.0);
            ui.text_colored(WARN, format!("⚠ {w}"));
        }
        for (id, w) in &snap.warnings {
            any = true;
            let name = app.project.part(*id).map(|p| p.refdes.clone()).unwrap_or_default();
            if ui.selectable(format!("⚠ {name}: {w}##{id}{w}")) {
                app.sel = Selection::Part(*id);
            }
        }
        if !any {
            ui.text_colored(DIM, "✓ No problems detected.");
        }
    });
    st.show_warnings = open;
}

fn bom(ui: &Ui, st: &mut UiState, app: &mut App) {
    let mut open = st.show_bom;
    ui.window(W_BOM).opened(&mut open).size([460.0, 260.0], Condition::FirstUseEver).build(|| {
        let rows = app.project.bom(&app.lib);
        if let Some(_t) = ui.begin_table_with_flags("bom", 4, TableFlags::ROW_BG | TableFlags::BORDERS_INNER_H | TableFlags::RESIZABLE | TableFlags::SIZING_STRETCH_PROP) {
            ui.table_setup_column("Qty");
            ui.table_setup_column("Component");
            ui.table_setup_column("Value / variant");
            ui.table_setup_column("References");
            ui.table_headers_row();
            for (name, summary, refs) in &rows {
                ui.table_next_row();
                ui.table_next_column();
                ui.text(refs.len().to_string());
                ui.table_next_column();
                ui.text(name);
                ui.table_next_column();
                ui.text_colored(DIM, summary);
                ui.table_next_column();
                ui.text(refs.join(", "));
            }
        }
        if ui.button("Copy as CSV") {
            let mut csv = String::from("qty,component,value,references\n");
            for (name, summary, refs) in &rows {
                csv.push_str(&format!("{},\"{}\",\"{}\",\"{}\"\n", refs.len(), name, summary, refs.join(" ")));
            }
            ui.set_clipboard_text(csv);
            app.info("BOM copied to the clipboard");
        }
    });
    st.show_bom = open;
}

// ------------------------------------------------------------------------- status / overlays

fn status_bar(ui: &Ui, fonts: &UiFonts, app: &mut App) {
    let flags = (sys::ImGuiWindowFlags_NoScrollbar | sys::ImGuiWindowFlags_NoSavedSettings | sys::ImGuiWindowFlags_MenuBar) as i32;
    let _p = ui.push_style_var(imgui::StyleVar::FramePadding([10.0, 5.0]));
    let open = unsafe {
        let name = std::ffi::CString::new("##status").unwrap();
        sys::igBeginViewportSideBar(name.as_ptr(), sys::igGetMainViewport(), sys::ImGuiDir_Down, ui.frame_height(), flags)
    };
    if open && unsafe { sys::igBeginMenuBar() } {
        status_contents(ui, fonts, app);
        unsafe { sys::igEndMenuBar() };
    }
    unsafe { sys::igEnd() };
}

fn status_contents(ui: &Ui, fonts: &UiFonts, app: &mut App) {
    {
        let snap = app.snap.clone();
        let _m = ui.push_font(fonts.mono);
        let state = if snap.error.is_some() {
            ("● error", DANGER)
        } else if snap.running {
            ("● running", ACCENT)
        } else {
            ("● paused", DIM)
        };
        ui.text_colored(state.1, state.0);
        ui.same_line();
        ui.text_colored(DIM, format!("t {}  ·  {:.2}× real time  ·  {} unknowns  ·  {} devices", fmt_time(snap.time), snap.realtime_factor, snap.layout.unknowns, snap.layout.device_count));
        if snap.mcu_mips > 0.0 {
            ui.same_line();
            ui.text_colored(DIM, format!("·  MCU {:.1} MIPS", snap.mcu_mips));
        }
        ui.same_line();
        ui.text_colored(FAINT, format!("·  {} fps", unsafe { raylib::ffi::GetFPS() }));
        let hint = match app.tool {
            Tool::Select => "RMB look · WASD fly · E/Q up/down · wheel zoom/knobs · click buttons while running",
            Tool::Place(_) => "Click to place · R rotate · Shift+click keep placing · Esc cancel",
            Tool::Wire => "Click a pad, then another · chain to continue · Esc stop",
            Tool::Trace => "Click two pads on the same board · Esc stop",
            Tool::Probe => "Click pads to add / remove oscilloscope probes",
        };
        let w = ui.calc_text_size(hint)[0];
        let x = ui.cursor_pos()[0];
        if ui.window_size()[0] - x > w + 40.0 {
            ui.same_line_with_pos(ui.window_size()[0] - w - 12.0);
            ui.text_colored(FAINT, hint);
        }
    }
}

fn hover_tooltip(ui: &Ui, fonts: &UiFonts, app: &mut App) {
    if ui.io().want_capture_mouse || app.cam.is_looking() || app.is_dragging() {
        return;
    }
    let snap = app.snap.clone();
    if let Some((pad, _)) = app.hover.pad.clone() {
        let name = app.pad_name(&pad);
        let v = snap.pad_voltage(&pad);
        let net = snap.layout.pad_net.get(&pad).and_then(|n| snap.layout.nets.get(*n)).map(|n| n.name.clone());
        ui.tooltip(|| {
            let _b = ui.push_font(fonts.bold);
            ui.text(&name);
            drop(_b);
            let _m = ui.push_font(fonts.mono);
            if let Some(v) = v {
                ui.text_colored(ACCENT, format!("{v:.3} V"));
            }
            if let Some(n) = net {
                ui.text_colored(DIM, format!("net {n}"));
            }
        });
    } else if let Some(id) = app.hover.part {
        if let Some(p) = app.project.part(id) {
            let def = app.lib.get(&p.def);
            let summary = def.map(|d| (d.summary)(&d.normalize(&p.params))).unwrap_or_default();
            let hint = match def.map(|d| d.interaction) {
                Some(cs_library::Interaction::Momentary) => Some("Hold left mouse to press (while running)"),
                Some(cs_library::Interaction::Toggle) => Some("Click to toggle (while running)"),
                Some(cs_library::Interaction::Keypad) => Some("Click a key, or select it and type 0-9, * (Backspace) and # (Enter), while running"),
                Some(cs_library::Interaction::Knob(_)) => Some("Scroll to adjust · Shift = fine"),
                _ => None,
            };
            let refdes = p.refdes.clone();
            let name = def.map(|d| d.name).unwrap_or("");
            ui.tooltip(|| {
                let _b = ui.push_font(fonts.bold);
                ui.text(format!("{refdes}  {name}"));
                drop(_b);
                ui.text_colored(DIM, &summary);
                if let Some(h) = hint {
                    ui.text_colored(FAINT, h);
                }
            });
        }
    }
}

fn toasts(ui: &Ui, app: &mut App) {
    if app.toasts.is_empty() {
        return;
    }
    let ds = ui.io().display_size;
    let (cx, cw) = central_rect(ui);
    let flags = WindowFlags::NO_DECORATION | WindowFlags::ALWAYS_AUTO_RESIZE | WindowFlags::NO_SAVED_SETTINGS | WindowFlags::NO_DOCKING | WindowFlags::NO_FOCUS_ON_APPEARING | WindowFlags::NO_NAV | WindowFlags::NO_INPUTS;
    ui.window("##toasts").flags(flags).position([cx + cw - 16.0, ds[1] - 40.0], Condition::Always).position_pivot([1.0, 1.0]).bg_alpha(0.94).build(|| {
        for t in app.toasts.iter().rev().take(4) {
            ui.text_colored(if t.error { DANGER } else { ACCENT }, if t.error { "×" } else { "✓" });
            ui.same_line();
            ui.text(&t.text);
        }
    });
}

fn dialogs(ui: &Ui, fonts: &UiFonts, st: &mut UiState, app: &mut App) {
    // File open / save.
    let mut close = false;
    if let Some(d) = st.file_dialog.as_mut() {
        let title = if d.mode == FileMode::Open { "Open project" } else { "Save project as" };
        let mut open = true;
        ui.window(title).opened(&mut open).size([560.0, 380.0], Condition::Appearing).flags(WindowFlags::NO_DOCKING | WindowFlags::NO_COLLAPSE).build(|| {
            ui.text_colored(DIM, "Project files (.json)");
            let h = ui.content_region_avail()[1] - ui.frame_height_with_spacing() * 2.0;
            ui.child_window("##files").size([0.0, h]).border(true).build(|| {
                for e in d.entries.clone() {
                    let s = e.display().to_string();
                    if ui.selectable_config(&s).selected(d.path == s).allow_double_click(true).build() {
                        d.path = s.clone();
                        if ui.is_mouse_double_clicked(imgui::MouseButton::Left) && d.mode == FileMode::Open {
                            app.open(&e);
                            close = true;
                        }
                    }
                }
                if d.entries.is_empty() {
                    ui.text_colored(FAINT, "No .json files here. Type a path below.");
                }
            });
            ui.set_next_item_width(-1.0);
            let enter = ui.input_text("##path", &mut d.path).enter_returns_true(true).build();
            let label = if d.mode == FileMode::Open { "Open" } else { "Save" };
            if ui.button_with_size(label, [100.0, 0.0]) || enter {
                let p = PathBuf::from(d.path.trim());
                if d.mode == FileMode::Open {
                    app.open(&p);
                } else {
                    app.save_as(&p);
                }
                close = true;
            }
            ui.same_line();
            if ui.button_with_size("Cancel", [100.0, 0.0]) {
                close = true;
            }
        });
        if !open {
            close = true;
        }
    }
    if close {
        st.file_dialog = None;
    }

    // Custom board.
    let mut done = false;
    if let Some((size, name)) = st.board_dialog.as_mut() {
        let mut open = true;
        ui.window("New board").opened(&mut open).always_auto_resize(true).flags(WindowFlags::NO_DOCKING | WindowFlags::NO_COLLAPSE).build(|| {
            ui.input_text("Name", name).build();
            imgui::Drag::new("Size (mm)").speed(0.5).range(5.0, 500.0).display_format("%.1f").build_array(ui, size);
            if ui.button("Create") {
                app.add_board(name, *size);
                done = true;
            }
            ui.same_line();
            if ui.button("Cancel") {
                done = true;
            }
        });
        if !open {
            done = true;
        }
    }
    if done {
        st.board_dialog = None;
    }

    if st.show_help {
        let mut open = true;
        ui.window("Controls").opened(&mut open).always_auto_resize(true).flags(WindowFlags::NO_DOCKING).build(|| {
            let _f = ui.push_font(fonts.bold);
            ui.text("Camera");
            drop(_f);
            for (k, v) in [
                ("Right mouse (hold)", "look around"),
                ("W A S D", "fly"),
                ("E / Space, Q", "up, down"),
                ("Shift", "fly faster"),
                ("Mouse wheel", "dolly towards the cursor (turns knobs when over one)"),
                ("F", "frame selection"),
            ] {
                ui.text_colored(ACCENT, k);
                ui.same_line_with_pos(190.0);
                ui.text(v);
            }
            ui.spacing();
            let _f = ui.push_font(fonts.bold);
            ui.text("Editing");
            drop(_f);
            for (k, v) in [
                ("1 2 3 4", "Select, Wire, Trace, Probe tools"),
                ("Click / drag", "select, move (snaps to 1.27 mm on boards; Alt = free)"),
                ("R / Shift+R", "rotate ±90°"),
                ("Del", "delete selection"),
                ("Ctrl+Z / Ctrl+Y", "undo / redo"),
                ("Ctrl+D", "duplicate"),
                ("Ctrl+S / Ctrl+O", "save / open"),
                ("F5", "run / pause"),
                ("V", "voltage overlay"),
                ("Alt+drag", "move a button or switch while running"),
            ] {
                ui.text_colored(ACCENT, k);
                ui.same_line_with_pos(190.0);
                ui.text(v);
            }
        });
        st.show_help = open;
    }
    if st.show_about {
        let mut open = true;
        ui.window("About").opened(&mut open).always_auto_resize(true).flags(WindowFlags::NO_DOCKING).build(|| {
            heading(ui, fonts, "Circuit Simulator");
            ui.text_colored(DIM, format!("Version {}", env!("CARGO_PKG_VERSION")));
            ui.text("Real-time electrical, microcontroller and mechanical bench simulator.");
            ui.text_colored(DIM, "MNA + Newton-Raphson circuit engine · cycle-accurate AVR · Box3D mechanics");
            ui.text_colored(DIM, "raylib rendering · Dear ImGui interface");
            ui.spacing();
            ui.text_colored(FAINT, "MIT License. Fonts: Inter and JetBrains Mono (SIL OFL 1.1).");
        });
        st.show_about = open;
    }
}
