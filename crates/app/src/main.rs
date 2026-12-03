//! Circuit Simulator: a 3D electronics bench with real-time circuit, microcontroller
//! and mechanical simulation.

mod app;
mod audio;
mod camera;
mod fly;
mod gfx;
mod imgui_rl;
mod mesh;
mod scene;
mod shaders;
mod theme;
mod ui;

use std::path::{Path, PathBuf};
use std::sync::Arc;

use cs_library::Library;
use raylib::ffi;

/// Locate the `assets` folder: next to the executable (release layout), in the
/// working directory, or in the source tree (development).
fn find_assets() -> PathBuf {
    let mut candidates = Vec::new();
    if let Ok(exe) = std::env::current_exe() {
        if let Some(dir) = exe.parent() {
            candidates.push(dir.join("assets"));
            candidates.push(dir.join("../share/circuit-sim/assets"));
        }
    }
    if let Ok(cwd) = std::env::current_dir() {
        candidates.push(cwd.join("assets"));
    }
    candidates.push(Path::new(env!("CARGO_MANIFEST_DIR")).join("../../assets"));
    candidates.into_iter().find(|p| p.join("fonts").is_dir()).unwrap_or_else(|| PathBuf::from("assets"))
}

fn config_dir() -> Option<PathBuf> {
    let base = std::env::var_os("XDG_CONFIG_HOME").map(PathBuf::from).or_else(|| std::env::var_os("HOME").map(|h| PathBuf::from(h).join(".config")))?;
    let dir = base.join("circuit-sim");
    std::fs::create_dir_all(&dir).ok()?;
    Some(dir)
}

struct Args {
    file: Option<PathBuf>,
    example: Option<String>,
    screenshot: Option<(PathBuf, u32)>,
    size: (i32, i32),
}

fn parse_args() -> Args {
    let mut a = Args { file: None, example: None, screenshot: None, size: (1600, 900) };
    let mut it = std::env::args().skip(1);
    while let Some(s) = it.next() {
        match s.as_str() {
            "--example" => a.example = it.next(),
            // Render N frames, save a PNG and exit (used for automated checks).
            "--screenshot" => {
                let path = it.next().map(PathBuf::from);
                let frames = it.next().and_then(|f| f.parse().ok()).unwrap_or(120);
                a.screenshot = path.map(|p| (p, frames));
            }
            "--size" => {
                if let Some((w, h)) = it.next().and_then(|v| v.split_once('x').map(|(w, h)| (w.parse().ok(), h.parse().ok()))) {
                    a.size = (w.unwrap_or(1600), h.unwrap_or(900));
                }
            }
            // Write every built-in example as an editable project file and exit.
            "--export-examples" => {
                let dir = PathBuf::from(it.next().unwrap_or_else(|| "projects".into()));
                let lib = Library::standard();
                std::fs::create_dir_all(&dir).expect("create output directory");
                for e in cs_project::examples::all() {
                    let path = dir.join(format!("{}.json", e.id));
                    (e.build)(&lib).save(&path).expect("write example");
                    println!("{}", path.display());
                }
                std::process::exit(0);
            }
            "--help" | "-h" => {
                println!("circuit-sim [project.json] [--example <id>] [--size WxH] [--export-examples <dir>]");
                println!("examples:");
                for e in cs_project::examples::all() {
                    println!("  {:<16} {}", e.id, e.title);
                }
                std::process::exit(0);
            }
            other => a.file = Some(PathBuf::from(other)),
        }
    }
    a
}

fn main() {
    let args = parse_args();
    let assets = find_assets();
    unsafe {
        let mut flags = ffi::ConfigFlags::FLAG_MSAA_4X_HINT as u32 | ffi::ConfigFlags::FLAG_WINDOW_RESIZABLE as u32;
        if args.screenshot.is_none() {
            flags |= ffi::ConfigFlags::FLAG_VSYNC_HINT as u32;
        }
        ffi::SetConfigFlags(flags);
        ffi::SetTraceLogLevel(ffi::TraceLogLevel::LOG_WARNING as i32);
        let title = gfx::cstr("Circuit Simulator");
        ffi::InitWindow(args.size.0, args.size.1, title.as_ptr());
        ffi::SetWindowMinSize(960, 600);
        ffi::SetExitKey(0);
        ffi::SetTargetFPS(144);
    }

    let lib = Arc::new(Library::standard());
    let mut app = app::App::new(assets.clone(), lib);
    let ini = config_dir().map(|d| d.join("layout.ini"));
    let layout_exists = args.screenshot.is_none() && ini.as_ref().map(|p| p.exists()).unwrap_or(false);
    let mut gui = imgui_rl::ImguiRl::new(&assets, if args.screenshot.is_some() { None } else { ini });
    let mut st = ui::UiState::new(layout_exists);

    if let Some(f) = &args.file {
        app.open(f);
    } else {
        app.load_example(args.example.as_deref().unwrap_or("nano_oled_pot"));
    }

    let mut beeper = audio::Beeper::new(args.screenshot.is_none());
    let mut frame = 0u32;
    let perf = std::env::var_os("CS_PERF").is_some();
    let mut acc = [0f64; 4];
    while unsafe { !ffi::WindowShouldClose() } && !st.quit {
        let dt = unsafe { ffi::GetFrameTime() }.min(0.1);
        let t0 = std::time::Instant::now();
        gui.prepare_frame(app.cam.is_looking());
        let (want_mouse, want_keys) = {
            let ui = gui.ctx.new_frame();
            ui::global_shortcuts(ui, &mut st, &mut app);
            ui::draw(ui, &gui.fonts, &mut st, &mut app);
            let io = ui.io();
            let (want_mouse, text) = (io.want_capture_mouse, io.want_text_input);
            // A click in the 3D view takes the keyboard back from the panels (keyboard
            // navigation would otherwise keep the last focused panel capturing keys).
            if !want_mouse && unsafe { ffi::IsMouseButtonPressed(0) || ffi::IsMouseButtonPressed(1) } {
                unsafe { imgui::sys::igSetWindowFocus_Nil() };
            }
            let nav_focus = io.want_capture_keyboard && io.nav_visible;
            (want_mouse, text || nav_focus)
        };
        let t1 = std::time::Instant::now();
        app.update(dt, !want_mouse, !want_keys);
        beeper.update(app.buzzing());
        let t2 = std::time::Instant::now();
        unsafe {
            ffi::BeginDrawing();
            ffi::ClearBackground(if app.flying { theme::SKY_OUTDOOR } else { theme::BG0 });
        }
        app.render_3d();
        let t3 = std::time::Instant::now();
        gui.render();
        unsafe { ffi::EndDrawing() };
        if perf {
            let t4 = std::time::Instant::now();
            for (a, d) in acc.iter_mut().zip([t1 - t0, t2 - t1, t3 - t2, t4 - t3]) {
                *a += d.as_secs_f64() * 1e3 / 60.0;
            }
            if frame % 60 == 59 {
                eprintln!("frame ms: ui {:.2}  update {:.2}  3d {:.2}  gui+swap {:.2}", acc[0], acc[1], acc[2], acc[3]);
                acc = [0.0; 4];
            }
        }
        gui.update_cursor(want_mouse && !app.cam.is_looking());

        frame += 1;
        if let Some((path, frames)) = &args.screenshot {
            if frame == *frames {
                let p = gfx::cstr(&path.to_string_lossy());
                unsafe {
                    let img = ffi::LoadImageFromScreen();
                    ffi::ExportImage(img, p.as_ptr());
                    ffi::UnloadImage(img);
                }
                break;
            }
        }
    }
    drop(gui);
    drop(app);
    unsafe { ffi::CloseWindow() };
}
