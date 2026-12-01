fn main() {
    let mut args = std::env::args().skip(1);
    let id = args.next().unwrap();
    let def = args.next().unwrap();
    let lib = cs_library::Library::standard();
    let p = (cs_project::examples::by_id(&id).unwrap().build)(&lib);
    let nl = cs_project::netlist::build(&p, &lib);
    for part in p.parts.iter().filter(|x| x.def == def) {
        let fp = cs_project::footprint_of(&lib, part).unwrap();
        for pad in &fp.pads {
            let n = nl.pad_net[&cs_project::PadRef::new(part.id, pad.name.clone())];
            let net = &nl.nets[n];
            let names: Vec<String> = net.pads.iter().filter(|q| p.part(q.part).map_or(true, |x| x.def != "breadboard")).map(|q| format!("{}.{}", p.part(q.part).unwrap().refdes, q.pad)).collect();
            println!("{}.{} ({}) -> {} [{}] {}", part.refdes, pad.name, pad.label, net.name, net.pads.len(), names.join(" "));
        }
    }
}
