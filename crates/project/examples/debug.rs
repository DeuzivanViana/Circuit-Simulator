use cs_library::Library;
use cs_project::*;
fn main() {
    let id = std::env::args().nth(1).unwrap();
    let lib = Library::standard();
    let p = (examples::by_id(&id).unwrap().build)(&lib);
    let fw = FirmwareStore::new(vec!["assets/firmware".into()]);
    let mut rt = SimRuntime::new(&p, &lib, &fw);
    let c = rt.sim.circuit();
    for d in c.devices() { println!("{} {:?}", d.name(), d.terminals().iter().map(|n| c.node_name(*n).to_string()).collect::<Vec<_>>()); }
    println!("dc: {:?}", rt.sim.dc_operating_point().map(|s| s.x.clone()));
    for i in 0..40 {
        rt.advance(1e-4);
        if let Some(e) = &rt.error { println!("err {e}"); break; }
        if i % 4 == 0 {
            let s = rt.snapshot(0, true, 1.0);
            let glows: Vec<String> = p.parts.iter().filter_map(|pp| s.parts.get(&pp.id).filter(|x| x.glow > 0.0).map(|x| format!("{}={:.2}", pp.refdes, x.glow))).collect();
            println!("t={:.4} {:?}", rt.time(), glows);
        }
    }
}
