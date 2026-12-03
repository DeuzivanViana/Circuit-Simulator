use std::path::PathBuf;
use std::time::Instant;

use cs_library::{Library, ParamValue};
use cs_project::examples;
use cs_project::*;

fn fw() -> FirmwareStore {
    FirmwareStore::new(vec![PathBuf::from(concat!(env!("CARGO_MANIFEST_DIR"), "/../../assets/firmware"))])
}

fn load(id: &str) -> (Project, SimRuntime) {
    let lib = Library::standard();
    let p = (examples::by_id(id).unwrap().build)(&lib);
    let rt = SimRuntime::new(&p, &lib, &fw());
    assert!(rt.layout.warnings.is_empty(), "{id}: {:?}", rt.layout.warnings);
    (p, rt)
}

fn run(rt: &mut SimRuntime, seconds: f64) -> f64 {
    let t0 = Instant::now();
    let mut t = 0.0;
    while t < seconds {
        rt.advance(1e-3);
        t += 1e-3;
        assert!(rt.error.is_none(), "{:?} at {}", rt.error, rt.time());
    }
    t0.elapsed().as_secs_f64()
}

fn readout(s: &Snapshot, part: Id, key: &str) -> String {
    s.parts[&part].readouts.iter().find(|r| r.0 == key).map(|r| r.1.clone()).unwrap_or_default()
}

#[test]
fn all_examples_build_and_run() {
    for e in examples::all() {
        let (_, mut rt) = load(e.id);
        let wall = run(&mut rt, 0.05);
        println!("{:16} unknowns={:3} wall/sim={:.2}", e.id, rt.layout.unknowns, wall / 0.05);
    }
}

#[test]
fn json_roundtrip() {
    let lib = Library::standard();
    for e in examples::all() {
        let p = (e.build)(&lib);
        let q = Project::from_json(&p.to_json()).unwrap();
        assert_eq!(p, q);
    }
}

#[test]
fn led_button_and_dimmer() {
    let (p, mut rt) = load("led_basics");
    let sw = p.part_by_refdes("SW1").unwrap().id;
    let red = p.part_by_refdes("LED1").unwrap().id;
    let green = p.part_by_refdes("LED2").unwrap().id;
    run(&mut rt, 0.01);
    let s = rt.snapshot(0, true, 1.0);
    assert!(s.parts[&red].glow < 0.01, "red LED should be off");
    let g1 = s.parts[&green].glow;
    assert!(g1 > 0.05, "green {g1}");
    rt.set_pressed(sw, true);
    run(&mut rt, 0.01);
    let s = rt.snapshot(0, true, 1.0);
    // (5 V - ~1.95 V) / 220 Ω ≈ 13.9 mA, nominal 20 mA.
    let g = s.parts[&red].glow;
    assert!((0.6..0.78).contains(&g), "red glow {g}");
    let rv = p.part_by_refdes("RV1").unwrap().id;
    rt.set_live_param(rv, "position", &ParamValue::Number(100.0));
    run(&mut rt, 0.01);
    let s = rt.snapshot(0, true, 1.0);
    assert!(s.parts[&green].glow > g1 * 1.3, "dimmer: {} vs {g1}", s.parts[&green].glow);
}

#[test]
fn flasher_555_frequency() {
    let (p, mut rt) = load("astable_555");
    let led = p.part_by_refdes("LED1").unwrap().id;
    let mut last = false;
    let mut edges = Vec::new();
    for i in 0..4000 {
        rt.advance(1e-3);
        let on = rt.snapshot(0, true, 1.0).parts[&led].glow > 0.3;
        if on && !last && i > 0 {
            edges.push(rt.time());
        }
        last = on;
    }
    assert!(edges.len() >= 4, "edges {edges:?}");
    let f = (edges.len() - 2) as f64 / (edges[edges.len() - 1] - edges[1]);
    // 1.44 / ((1k + 94k) · 10 µF) = 1.516 Hz
    assert!((f - 1.516).abs() < 0.12, "f = {f}");
}

#[test]
fn motor_spins_up_in_box3d() {
    let (p, mut rt) = load("motor_driver");
    let sw = p.part_by_refdes("SW1").unwrap().id;
    let m = p.part_by_refdes("M1").unwrap().id;
    run(&mut rt, 0.05);
    rt.set_live_param(sw, "position", &ParamValue::Bool(true));
    run(&mut rt, 1.5);
    let s = rt.snapshot(0, true, 1.0);
    let rpm: f64 = readout(&s, m, "Speed").trim_end_matches(" rpm").parse().unwrap();
    println!("motor {:?}", s.parts[&m].readouts);
    assert!(rpm > 8000.0 && rpm < 25000.0, "rpm {rpm}");
    rt.set_live_param(sw, "position", &ParamValue::Bool(false));
    run(&mut rt, 2.0);
    let s = rt.snapshot(0, true, 1.0);
    let rpm2: f64 = readout(&s, m, "Speed").trim_end_matches(" rpm").parse().unwrap();
    assert!(rpm2 < rpm * 0.2, "coasting rpm {rpm2}");
}

#[test]
fn night_light_reacts_to_darkness() {
    let (p, mut rt) = load("night_light");
    let ldr = p.part_by_refdes("LDR1").unwrap().id;
    let led = p.part_by_refdes("LED1").unwrap().id;
    run(&mut rt, 0.02);
    let bright = rt.snapshot(0, true, 1.0).parts[&led].glow;
    rt.set_live_param(ldr, "lux", &ParamValue::Number(2.0));
    run(&mut rt, 0.02);
    let dark = rt.snapshot(0, true, 1.0).parts[&led].glow;
    assert!(bright < 0.05 && dark > 0.3, "bright {bright} dark {dark}");
}

#[test]
fn digispark_drives_oled_over_bitbang_i2c() {
    let (p, mut rt) = load("digispark_oled");
    let oled = p.part_by_refdes("DS1").unwrap().id;
    let wall = run(&mut rt, 1.5);
    let s = rt.snapshot(0, true, 1.0);
    let d = &s.displays[&oled];
    let lit = d.pixels.iter().filter(|p| **p != 0).count();
    println!("digispark: wall {wall:.2}s for 1.5 s, lit {lit}, newton/s {:.0}", s.newton_per_second);
    assert!(d.lit && lit > 200, "lit {lit} {:?}", s.parts[&oled].readouts);
}

#[test]
fn nano_oled_pot_full_board() {
    let (p, mut rt) = load("nano_oled_pot");
    let u = p.part_by_refdes("U1").unwrap().id;
    let oled = p.part_by_refdes("DS1").unwrap().id;
    let wall = run(&mut rt, 1.2);
    let s = rt.snapshot(0, true, 1.0);
    let serial = &s.serial[&u];
    println!("nano: wall {wall:.2}s for 1.2 s; {:?}\n{serial}", s.parts[&u].readouts);
    assert!(serial.contains("A0=5"), "serial: {serial}");
    let d = &s.displays[&oled];
    assert!(d.lit && d.pixels.iter().filter(|p| **p != 0).count() > 300);
    // PWM LED on D9 at ~50 % duty: average current about half of the DC value.
    let led = p.part_by_refdes("LED3").unwrap().id;
    let g = s.parts[&led].glow;
    assert!(g > 0.15 && g < 0.6, "pwm glow {g}");
}

#[test]
fn nano_servo_and_drone_motor() {
    let (p, mut rt) = load("nano_servo_esc");
    let rv = p.part_by_refdes("RV1").unwrap().id;
    let servo = p.part_by_refdes("M1").unwrap().id;
    let motor = p.part_by_refdes("M2").unwrap().id;
    run(&mut rt, 2.5);
    // Pot at 0 %: minimum throttle, so the ESC arms and the motor stays still.
    let s0 = rt.snapshot(0, true, 1.0);
    let rpm0: f64 = readout(&s0, motor, "Speed").trim_end_matches(" rpm").parse().unwrap();
    assert!(rpm0 < 100.0, "motor should idle at minimum throttle, rpm {rpm0}");
    rt.set_live_param(rv, "position", &ParamValue::Number(50.0));
    let wall = run(&mut rt, 2.0);
    let s = rt.snapshot(0, true, 1.0);
    println!("servo {:?}\nmotor {:?}\nwall {wall:.2}", s.parts[&servo].readouts, s.parts[&motor].readouts);
    let angle: f64 = readout(&s, servo, "Angle").trim_end_matches('°').parse().unwrap();
    assert!((angle - 90.0).abs() < 6.0, "servo angle {angle}");
    let rpm: f64 = readout(&s, motor, "Speed").trim_end_matches(" rpm").parse().unwrap();
    assert!(rpm > 8000.0, "rpm {rpm}");
}

#[test]
fn worker_thread_runs_in_real_time() {
    let lib = std::sync::Arc::new(Library::standard());
    let p = (examples::by_id("nano_blink").unwrap().build)(&lib);
    let w = SimWorker::spawn(lib, fw());
    w.send(Command::Load { project: Box::new(p), run: true });
    std::thread::sleep(std::time::Duration::from_millis(1500));
    let s = w.snapshot();
    println!("t = {:.3}, rtf = {:.2}", s.time, s.realtime_factor);
    assert!(s.time > 1.0, "sim time {}", s.time);
}

#[test]
fn breadboard_strips_and_contacts() {
    let lib = Library::standard();
    let p = (examples::by_id("breadboard_555").unwrap().build)(&lib);
    let nl = cs_project::netlist::build(&p, &lib);
    assert!(nl.warnings.is_empty(), "{:?}", nl.warnings);
    let u = p.parts.iter().find(|x| x.def == "timer555").unwrap().id;
    let bb = p.parts.iter().find(|x| x.def == "breadboard").unwrap().id;
    // Every 555 pin sits in a hole and joins that hole's strip.
    for pin in ["1", "2", "3", "4", "5", "6", "7", "8"] {
        let n = nl.pad_net[&PadRef::new(u, pin)];
        assert!(nl.nets[n].pads.iter().any(|q| q.part == bb), "pin {pin} not in a hole");
    }
    // Holes of one clip share a net, the two halves of a column do not.
    let net = |h: &str| nl.pad_net[&PadRef::new(bb, h)];
    assert_eq!(net("a5"), net("e5"));
    assert_ne!(net("e5"), net("f5"));
    assert_eq!(net("T+1"), net("T+25"));
}

#[test]
fn breadboard_555_flashes() {
    let (p, mut rt) = load("breadboard_555");
    let lib = Library::standard();
    let d = p.parts.iter().find(|x| x.def == "led").unwrap().id;
    let fp = footprint_of(&lib, p.part(d).unwrap()).unwrap();
    let a = PadRef::new(d, fp.pads[0].name.clone());
    let mut lo = f64::MAX;
    let mut hi = f64::MIN;
    for _ in 0..3000 {
        rt.advance(1e-3);
        assert!(rt.error.is_none());
        let v = rt.pad_voltage(&a).unwrap_or(0.0);
        lo = lo.min(v);
        hi = hi.max(v);
    }
    assert!(hi > 1.7 && lo < 1.0, "LED anode {lo}..{hi}");
}

#[test]
fn rf_link_carries_packets() {
    let (p, mut rt) = load("rf_link");
    run(&mut rt, 1.5);
    let rx = p.parts.iter().filter(|x| x.def == "atmega328p").nth(1).unwrap().id;
    let log = rt.serial_log(rx);
    assert!(log.contains("pot="), "receiver log: {log:?}");
}

#[test]
fn esp32_devkit_powers_up() {
    let (p, mut rt) = load("esp32_breadboard");
    run(&mut rt, 0.05);
    let esp = p.parts.iter().find(|x| x.def == "esp32_devkit").unwrap().id;
    let v = rt.pad_voltage(&PadRef::new(esp, "30")).unwrap();
    assert!((v - 3.3).abs() < 0.1, "3V3 = {v}");
    // The lower header sits in the other breadboard: the blue LED on its rail lights.
    let led = p.parts.iter().find(|x| x.def == "led").unwrap().id;
    let glow = rt.snapshot(0, true, 1.0).parts.get(&led).map_or(0.0, |s| s.glow);
    assert!(glow > 0.03, "LED glow {glow}");
}

#[test]
fn quad_takes_off_level() {
    let (_p, mut rt) = load("quad_flight");
    assert!(rt.has_rc());
    let mut t = 0.0;
    while t < 4.5 {
        let mut st = radio::Sticks::default();
        st.arm = t > 2.0;
        st.throttle = if t > 2.5 { (0.45f64).min((t - 2.5) * 0.8) } else { 0.0 };
        rt.set_sticks(st);
        rt.advance(1e-3);
        t += 1e-3;
        assert!(rt.error.is_none(), "{:?}", rt.error);
    }
    let snap = rt.snapshot(0, true, 1.0);
    let (_, r) = &snap.airframes[0];
    let num = |k: &str| -> f64 {
        let v = &r.iter().find(|x| x.0 == k).unwrap().1;
        v.trim_end_matches(|c: char| !c.is_ascii_digit()).parse().unwrap()
    };
    let (alt, tilt) = (num("Altitude"), num("Tilt"));
    assert!(alt > 0.5, "altitude {alt} m");
    assert!(tilt < 15.0, "tilt {tilt}°");
}

fn damaged(rt: &mut SimRuntime) -> Vec<(Id, String)> {
    let s = rt.snapshot(0, true, 1.0);
    s.parts.iter().filter_map(|(id, st)| st.damaged.clone().map(|d| (*id, d))).collect()
}

#[test]
fn led_without_resistor_burns_open() {
    let lib = Library::standard();
    let mut p = (examples::by_id("led_basics").unwrap().build)(&lib);
    // Replace the red LED's 220 Ω with a near short.
    let r = p.parts.iter().find(|x| x.def == "resistor" && x.params.get("value").map(|v| v.as_f64()) == Some(220.0)).unwrap().id;
    p.part_mut(r).unwrap().params.insert("value".into(), ParamValue::Number(0.1));
    let mut rt = SimRuntime::new(&p, &lib, &fw());
    let sw = p.part_by_refdes("SW1").unwrap().id;
    let red = p.part_by_refdes("LED1").unwrap().id;
    rt.set_pressed(sw, true);
    run(&mut rt, 0.4);
    let d = damaged(&mut rt);
    assert!(d.iter().any(|(id, _)| *id == red), "damaged: {d:?}");
    let s = rt.snapshot(0, true, 1.0);
    assert!(s.parts[&red].glow < 0.01);
}

#[test]
fn examples_survive_normal_operation() {
    for e in examples::all() {
        let (_, mut rt) = load(e.id);
        run(&mut rt, 0.6);
        let d = damaged(&mut rt);
        assert!(d.is_empty(), "{}: {d:?}", e.id);
    }
}

#[test]
fn example_boards_pass_drc() {
    let lib = Library::standard();
    for e in examples::all() {
        let p = (e.build)(&lib);
        let nl = netlist::build(&p, &lib);
        assert!(nl.drc.is_empty(), "{}: {:?}", e.id, nl.drc.first());
        // Every connection is copper, none is a bodge wire.
        assert!(!p.wires.iter().any(|w| w.awg >= 28), "{}: bodge wires", e.id);
    }
}

#[test]
fn crossing_traces_short_the_nets() {
    // Two LEDs fed by separate supplies; their tracks cross on one board.
    let lib = Library::standard();
    let mut p = (examples::by_id("led_basics").unwrap().build)(&lib);
    let board = p.boards[0].id;
    let before = netlist::build(&p, &lib).nets.len();
    // A straight track across the whole board from one pad to another of a different net.
    let pads: Vec<_> = cs_project::drc::board_pads(&p, &lib, p.board(board).unwrap()).into_iter().collect();
    let nl = netlist::build(&p, &lib);
    let (a, b) = pads
        .iter()
        .flat_map(|x| pads.iter().map(move |y| (x, y)))
        .filter(|(x, y)| nl.pad_net.get(&x.pad) != nl.pad_net.get(&y.pad) && x.pad.part != y.pad.part)
        .max_by(|(x1, y1), (x2, y2)| (x1.pos[0] - y1.pos[0]).hypot(x1.pos[1] - y1.pos[1]).total_cmp(&(x2.pos[0] - y2.pos[0]).hypot(x2.pos[1] - y2.pos[1])))
        .unwrap();
    p.add_trace(board, a.pad.clone(), b.pad.clone(), 0.5);
    let nl = netlist::build(&p, &lib);
    assert!(!nl.drc.is_empty(), "a straight track across a populated board must hit something");
    assert!(nl.nets.len() < before, "the short merges nets");
    assert!(nl.warnings.iter().any(|w| w.starts_with("DRC:")));
}

#[test]
fn gear_train_turns_at_one_twelfth() {
    let lib = Library::standard();
    let (p, mut rt) = load("gear_train");
    let motor = p.parts.iter().find(|x| x.def == "dc_motor").unwrap().id;
    let gears: Vec<_> = p.parts.iter().filter(|x| x.def == "gear").collect();
    let out = gears.iter().find(|g| (g.params.get("teeth").unwrap().as_f64() - 48.0).abs() < 0.5).unwrap().id;
    // Four gears, three meshes (12:36, 12:48; the 36 and the 12 on top are glued).
    let m0 = cs_project::assembly::solve(&p, &lib, &std::collections::HashMap::from([(motor, 0.0f32)]));
    assert_eq!(m0.meshes.len(), 2, "{:?}", m0.meshes);
    // The gears and the arm load the motor.
    let j = cs_project::assembly::reflected_inertia(&p, &lib)[&motor];
    assert!(j > 1e-9, "reflected inertia {j}");
    run(&mut rt, 0.8);
    let snap = rt.snapshot(0, true, 1.0);
    let a = snap.parts[&motor].angle;
    assert!(a.abs() > 20.0, "motor angle {a}");
    // Output gear rotation from the solved motion: angle of its local X axis.
    let m = cs_project::assembly::solve(&p, &lib, &std::collections::HashMap::from([(motor, a)]));
    let x = m.xform.get(&out).copied().unwrap_or(cs_project::Xform::IDENTITY).rotate([1.0, 0.0, 0.0]);
    let got = x[1].atan2(x[0]);
    let want = (a / 12.0 + std::f32::consts::PI).rem_euclid(2.0 * std::f32::consts::PI) - std::f32::consts::PI;
    // Same direction as the motor (two meshes), 1/12 of its angle (plus a fixed phase).
    let m_small = cs_project::assembly::solve(&p, &lib, &std::collections::HashMap::from([(motor, 0.0f32)]));
    let x0 = m_small.xform.get(&out).copied().unwrap_or(cs_project::Xform::IDENTITY).rotate([1.0, 0.0, 0.0]);
    let phase = x0[1].atan2(x0[0]);
    let d = ((got - phase) - want + 3.0 * std::f32::consts::PI).rem_euclid(2.0 * std::f32::consts::PI) - std::f32::consts::PI;
    assert!(d.abs() < 0.05, "output {got} phase {phase} want {want}");
}

#[test]
fn prop_timer_arms_and_defuses() {
    let (p, mut rt) = load("prop_timer");
    let id = |def: &str| p.parts.iter().find(|x| x.def == def).unwrap().id;
    let (lcd, kp, bz) = (id("lcd1602_i2c"), id("keypad_4x3"), id("buzzer"));
    let u = p.parts.iter().find(|x| x.def == "atmega328p").unwrap().id;
    let wall = run(&mut rt, 0.4);
    let text = rt.lcd_text(lcd).unwrap();
    println!("prop timer: wall {wall:.2}s for 0.4 s: {text:?}");
    assert_eq!(text[0].trim(), "TOY PROP TIMER", "{text:?} serial {}", rt.serial_log(u));
    assert!(text[1].starts_with("Code:"), "{text:?}");
    let mut beeped = false;
    let mut type_keys = |rt: &mut SimRuntime, keys: &[usize]| {
        for &k in keys {
            rt.set_key(kp, k, true);
            for _ in 0..6 {
                run(rt, 0.01);
                let s = rt.snapshot(0, true, 1.0);
                beeped |= s.parts[&bz].actuated;
            }
            rt.set_key(kp, k, false);
            run(rt, 0.06);
        }
    };
    // Code 7355 then #.
    type_keys(&mut rt, &[6, 2, 4, 4, 11]);
    let text = rt.lcd_text(lcd).unwrap();
    assert!(text[0].starts_with("ARMED"), "{text:?} serial {}", rt.serial_log(u));
    assert!(rt.serial_log(u).contains("ARMED code=7355"));
    run(&mut rt, 1.0);
    let t1 = rt.lcd_text(lcd).unwrap();
    assert!(t1[0] != text[0], "countdown runs: {t1:?}");
    // Wrong code first, then the right one.
    type_keys(&mut rt, &[0, 1, 2, 3, 11]);
    assert!(rt.serial_log(u).contains("wrong code"));
    run(&mut rt, 0.9);
    type_keys(&mut rt, &[6, 2, 4, 4, 11]);
    let text = rt.lcd_text(lcd).unwrap();
    assert_eq!(text[0].trim(), "DEFUSED", "{text:?}");
    assert!(text[1].starts_with("Time left 3"), "{text:?}");
    assert!(beeped, "key clicks drive the buzzer");
    let s = rt.snapshot(0, true, 1.0);
    let green = p.parts.iter().find(|x| x.def == "led" && x.params.get("color").map(|c| c.as_str() == "Green").unwrap_or(false) && x.placement.board.is_some_and(|b| p.board(b).unwrap().is_breadboard())).unwrap().id;
    assert!(s.parts[&green].glow > 0.3, "green LED on");
    assert!(readout(&s, lcd, "Backlight") == "on");
}

