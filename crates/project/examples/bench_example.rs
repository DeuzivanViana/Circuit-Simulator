//! Time how fast an example simulates: `cargo run --release -p cs_project --example bench_example -- rf_link 0.2`
use std::path::PathBuf;
fn main() {
    let mut args = std::env::args().skip(1);
    let id = args.next().unwrap_or_else(|| "rf_link".into());
    let secs: f64 = args.next().and_then(|s| s.parse().ok()).unwrap_or(0.2);
    let lib = cs_library::Library::standard();
    let mut p = (cs_project::examples::by_id(&id).expect("example").build)(&lib);
    if let Ok(drop) = std::env::var("DROP") {
        let ids: Vec<u32> = p.parts.iter().filter(|x| drop.split(',').any(|d| d == x.def)).map(|x| x.id).collect();
        for i in ids {
            p.remove_part(i);
        }
    }
    let fw = cs_project::FirmwareStore::new(vec![PathBuf::from(concat!(env!("CARGO_MANIFEST_DIR"), "/../../assets/firmware"))]);
    let mut rt = cs_project::SimRuntime::new(&p, &lib, &fw);
    println!("warnings: {:?}", rt.layout.warnings);
    let t0 = std::time::Instant::now();
    let ppm_pad = p.parts.iter().find(|x| x.def == "rc_receiver").map(|x| cs_project::PadRef::new(x.id, "3"));
    let mut last_level = None;
    let mut last_edge = 0.0;
    let mut edges = 0;
    let mut next = 0.0;
    while rt.time() < secs {
        if std::env::var("PPMDUMP").is_ok() && rt.time() > 3.0 && edges < 40 {
            for _ in 0..100 {
                rt.advance(10e-6);
                if let Some(v) = ppm_pad.as_ref().and_then(|p| rt.pad_voltage(p)) {
                    let l = v > 2.5;
                    if last_level != Some(l) {
                        if !l {
                            println!("fall t={:.6} dt={:.0}us", rt.time(), (rt.time() - last_edge) * 1e6);
                            last_edge = rt.time();
                            edges += 1;
                        }
                        last_level = Some(l);
                    }
                }
            }
            continue;
        }
        rt.advance(1e-3);
        if let Some(e) = &rt.error {
            println!("error: {e}");
            break;
        }
        if let Ok(thr) = std::env::var("FLY") {
            let thr: f64 = thr.parse().unwrap_or(0.55);
            let t = rt.time();
            let mut st = cs_project::radio::Sticks::default();
            st.arm = t > 2.0;
            st.throttle = if t > 2.5 { thr.min((t - 2.5) * 0.8) } else { 0.0 };
            if let Ok(r) = std::env::var("ROLL") {
                if t > 5.0 && t < 6.0 {
                    st.roll = r.parse().unwrap_or(0.0);
                }
            }
            rt.set_sticks(st);
            if (t * 1000.0).round() as i64 % 250 == 0 {
                let snap = rt.snapshot(0, true, 1.0);
                for part in p.parts.iter().filter(|x| x.def == "quad_motor") {
                    if let Some(st) = snap.parts.get(&part.id) {
                        print!("  {}:{}", part.refdes, st.readouts.iter().filter(|(k, _)| k == "Speed" || k == "Throttle").map(|(_, v)| v.clone()).collect::<Vec<_>>().join("/"));
                    }
                }
                println!();
                for (_, r) in &snap.airframes {
                    println!("  t={t:.2} {}", r.iter().map(|(k, v)| format!("{k}={v}")).collect::<Vec<_>>().join("  "));
                }
            }
        }
        if rt.time() >= next {
            println!("t={:.3}s wall={:.2}s steps={} newton={}", rt.time(), t0.elapsed().as_secs_f64(), rt.sim.accepted_steps, rt.sim.newton_iterations);
            next += secs / 10.0;
        }
    }
    for part in &p.parts {
        if part.def == "atmega328p" {
            println!("{} serial: {:?}", part.refdes, { let s = rt.serial_log(part.id); s.chars().rev().take(1500).collect::<String>().chars().rev().collect::<String>() });
        }
    }
}
