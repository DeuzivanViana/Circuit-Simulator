use cs_engine::devices::BenchSupply;
use cs_library::Library;
use cs_project::*;
fn main() {
    let id = std::env::args().nth(1).unwrap();
    let skip: Vec<String> = std::env::args().skip(2).collect();
    let lib = Library::standard();
    let mut p = (examples::by_id(&id).unwrap().build)(&lib);
    p.parts.retain(|x| !skip.contains(&x.refdes));
    let fw = FirmwareStore::new(vec!["assets/firmware".into()]);
    let mut rt = SimRuntime::new(&p, &lib, &fw);
    // power off, DC, power on
    let n = rt.sim.circuit().devices().len();
    let mut sups = vec![];
    for i in 0..n { if rt.sim.device::<BenchSupply>(cs_engine::DeviceId(i)).is_some() { sups.push(i); } }
    for &i in &sups { rt.sim.device_mut::<BenchSupply>(cs_engine::DeviceId(i)).unwrap().enabled = false; }
    println!("dc off: {:?}", rt.sim.dc_operating_point().is_ok());
    for _ in 0..3 { println!("{:?}", rt.sim.step(1e-6)); }
    for &i in &sups { rt.sim.device_mut::<BenchSupply>(cs_engine::DeviceId(i)).unwrap().enabled = true; }
    for _ in 0..5 { println!("on {:?} t={}", rt.sim.step(1e-6), rt.sim.time()); }
}
