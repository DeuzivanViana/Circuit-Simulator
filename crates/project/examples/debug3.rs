use cs_library::Library;
use cs_project::*;
fn main() {
    let id = std::env::args().nth(1).unwrap();
    let t: f64 = std::env::args().nth(2).map(|s| s.parse().unwrap()).unwrap_or(0.2);
    let lib = Library::standard();
    let p = (examples::by_id(&id).unwrap().build)(&lib);
    let fw = FirmwareStore::new(vec!["assets/firmware".into()]);
    let mut rt = SimRuntime::new(&p, &lib, &fw);
    let mut k = 0.0;
    while k < t { rt.advance(1e-3); k += 1e-3; }
    let s = rt.snapshot(0, true, 1.0);
    println!("t={} err={:?} warn={:?}", s.time, s.error, s.warnings);
    for part in &p.parts { if let Some(st) = s.parts.get(&part.id) { if !st.readouts.is_empty() || st.glow > 0.0 { println!("{:6} glow={:.3} {:?}", part.refdes, st.glow, st.readouts); } } }
    for (i, n) in s.layout.nets.iter().enumerate() { let v = n.pads.iter().find_map(|pd| s.pad_voltage(pd)); println!("net {i} {} {:?}", n.name, v); }
}
