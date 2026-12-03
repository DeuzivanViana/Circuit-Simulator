//! Simulation worker thread. The GUI sends [`Command`]s and reads the latest
//! [`Snapshot`]; the worker paces the simulation against the wall clock.

use std::sync::mpsc::{channel, Receiver, RecvTimeoutError, Sender};
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

use cs_library::{Library, ParamValue};

use crate::model::{Id, PadRef, Project};
use crate::runtime::{FirmwareStore, SimRuntime, Snapshot};

/// Requests from the user interface.
#[derive(Debug, Clone)]
pub enum Command {
    /// Build (or rebuild) the simulation from a project; starts paused at t = 0 unless
    /// `run` is true.
    Load { project: Box<Project>, run: bool },
    Run,
    Pause,
    /// Rebuild from the last loaded project (power cycle).
    Reset,
    /// Simulated seconds per wall second.
    SetSpeed(f64),
    SetParam { part: Id, key: String, value: ParamValue },
    Press { part: Id, pressed: bool },
    /// Matrix keypad key (row-major index).
    PressKey { part: Id, key: usize, pressed: bool },
    /// RC transmitter sticks (keyboard / gamepad).
    Sticks(crate::radio::Sticks),
    Serial { part: Id, bytes: Vec<u8> },
    SetProbes(Vec<PadRef>),
    /// Replace destroyed parts with new ones (None: all of them).
    Repair(Option<Id>),
    /// Stop the simulation and clear it.
    Unload,
    Shutdown,
}

/// Handle to the simulation thread.
pub struct SimWorker {
    tx: Sender<Command>,
    latest: Arc<Mutex<Arc<Snapshot>>>,
    handle: Option<JoinHandle<()>>,
}

impl SimWorker {
    pub fn spawn(library: Arc<Library>, firmware: FirmwareStore) -> Self {
        let (tx, rx) = channel();
        let latest = Arc::new(Mutex::new(Arc::new(Snapshot::default())));
        let shared = latest.clone();
        let handle = std::thread::Builder::new()
            .name("simulation".into())
            .spawn(move || worker_loop(rx, shared, library, firmware))
            .expect("spawn simulation thread");
        Self { tx, latest, handle: Some(handle) }
    }

    pub fn send(&self, cmd: Command) {
        let _ = self.tx.send(cmd);
    }

    /// Most recent snapshot (cheap: reference counted).
    pub fn snapshot(&self) -> Arc<Snapshot> {
        self.latest.lock().unwrap().clone()
    }
}

impl Drop for SimWorker {
    fn drop(&mut self) {
        let _ = self.tx.send(Command::Shutdown);
        if let Some(h) = self.handle.take() {
            let _ = h.join();
        }
    }
}

const FRAME: Duration = Duration::from_millis(16);
/// Wall time the worker may spend simulating per frame before it accepts running
/// slower than real time.
const BUDGET: Duration = Duration::from_millis(14);
const CHUNK: f64 = 1e-3;

fn worker_loop(rx: Receiver<Command>, latest: Arc<Mutex<Arc<Snapshot>>>, lib: Arc<Library>, fw: FirmwareStore) {
    let mut project: Option<Project> = None;
    let mut rt: Option<SimRuntime> = None;
    let mut running = false;
    let mut speed = 1.0;
    let mut generation = 0u64;
    let mut debt = 0.0f64;
    let mut last_tick = Instant::now();
    let mut last_publish = Instant::now() - FRAME;
    let mut rtf_window = (Instant::now(), 0.0f64);
    let mut rtf = 0.0;
    let mut probes: Vec<PadRef> = Vec::new();

    let build = |p: &Project, probes: &[PadRef]| {
        let mut r = SimRuntime::new(p, &lib, &fw);
        r.set_probes(probes);
        r
    };

    loop {
        let wait = if running { Duration::ZERO } else { FRAME };
        let mut cmds = Vec::new();
        match rx.recv_timeout(wait) {
            Ok(c) => cmds.push(c),
            Err(RecvTimeoutError::Disconnected) => return,
            Err(RecvTimeoutError::Timeout) => {}
        }
        while let Ok(c) = rx.try_recv() {
            cmds.push(c);
        }
        let mut force_publish = false;
        for c in cmds {
            force_publish = true;
            match c {
                Command::Shutdown => return,
                Command::Load { project: p, run } => {
                    speed = p.settings.speed.clamp(0.001, 100.0);
                    // Burnt parts stay burnt across edits (same part, same kind).
                    let mut dmg = rt.as_ref().map(|r| r.damage()).unwrap_or_default();
                    if let Some(old) = project.as_ref().filter(|o| o.name == p.name) {
                        dmg.retain(|id, _| old.part(*id).zip(p.part(*id)).is_some_and(|(a, b)| a.def == b.def));
                    } else {
                        dmg.clear();
                    }
                    let mut r = build(&p, &probes);
                    r.apply_damage(&dmg);
                    rt = Some(r);
                    project = Some(*p);
                    generation += 1;
                    running = run;
                    debt = 0.0;
                    last_tick = Instant::now();
                }
                Command::Unload => {
                    rt = None;
                    project = None;
                    running = false;
                    generation += 1;
                }
                Command::Run => {
                    if rt.is_none() {
                        if let Some(p) = &project {
                            rt = Some(build(p, &probes));
                        }
                    }
                    running = rt.is_some();
                    last_tick = Instant::now();
                    debt = 0.0;
                }
                Command::Pause => running = false,
                Command::Repair(part) => {
                    if let (Some(p), Some(r)) = (&project, rt.as_ref()) {
                        let mut dmg = r.damage();
                        match part {
                            Some(id) => {
                                dmg.remove(&id);
                            }
                            None => dmg.clear(),
                        }
                        let mut r = build(p, &probes);
                        r.apply_damage(&dmg);
                        rt = Some(r);
                        generation += 1;
                        debt = 0.0;
                    }
                }
                Command::Reset => {
                    if let Some(p) = &project {
                        // A power cycle does not repair burnt parts.
                        let dmg = rt.as_ref().map(|r| r.damage()).unwrap_or_default();
                        let mut r = build(p, &probes);
                        r.apply_damage(&dmg);
                        rt = Some(r);
                        generation += 1;
                        debt = 0.0;
                    }
                }
                Command::SetSpeed(s) => speed = s.clamp(0.001, 100.0),
                Command::SetParam { part, key, value } => {
                    if let Some(p) = project.as_mut().and_then(|p| p.part_mut(part)) {
                        p.params.insert(key.clone(), value.clone());
                    }
                    if let Some(r) = rt.as_mut() {
                        r.set_live_param(part, &key, &value);
                    }
                }
                Command::Sticks(s) => {
                    if let Some(r) = rt.as_mut() {
                        r.set_sticks(s);
                    }
                }
                Command::Press { part, pressed } => {
                    if let Some(r) = rt.as_mut() {
                        r.set_pressed(part, pressed);
                    }
                }
                Command::PressKey { part, key, pressed } => {
                    if let Some(r) = rt.as_mut() {
                        r.set_key(part, key, pressed);
                    }
                }
                Command::Serial { part, bytes } => {
                    if let Some(r) = rt.as_mut() {
                        r.send_serial(part, &bytes);
                    }
                }
                Command::SetProbes(p) => {
                    probes = p;
                    if let Some(r) = rt.as_mut() {
                        r.set_probes(&probes);
                    }
                }
            }
        }

        let frame_start = Instant::now();
        if running {
            if let Some(r) = rt.as_mut() {
                let now = Instant::now();
                debt += (now - last_tick).as_secs_f64().min(0.1) * speed;
                last_tick = now;
                let t0 = r.time();
                while debt > 1e-9 && frame_start.elapsed() < BUDGET && r.error.is_none() {
                    let chunk = debt.min(CHUNK * speed.max(1.0));
                    r.advance(chunk);
                    debt -= chunk;
                }
                // Too slow for the requested speed: drop the backlog instead of
                // accumulating an ever growing lag.
                debt = debt.min(0.02 * speed);
                rtf_window.1 += r.time() - t0;
                if r.error.is_some() {
                    running = false;
                }
            }
        }
        let since = rtf_window.0.elapsed().as_secs_f64();
        if since > 0.5 {
            rtf = rtf_window.1 / since;
            rtf_window = (Instant::now(), 0.0);
        }

        if force_publish || last_publish.elapsed() >= FRAME {
            last_publish = Instant::now();
            let snap = match rt.as_mut() {
                Some(r) => r.snapshot(generation, running, if running { rtf } else { 0.0 }),
                None => Snapshot { generation, ..Default::default() },
            };
            *latest.lock().unwrap() = Arc::new(snap);
        }
        if running {
            let spent = frame_start.elapsed();
            if spent < FRAME {
                std::thread::sleep(FRAME - spent);
            }
        }
    }
}
