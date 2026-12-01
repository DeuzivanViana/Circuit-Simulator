fn main() {
    let lib = cs_library::Library::standard();
    for d in lib.all() {
        let p = d.default_params();
        let fp = (d.footprint)(&p);
        let pads: Vec<String> = fp.pads.iter().map(|x| format!("{}:{}@({:.2},{:.2})", x.name, x.label, x.pos[0], x.pos[1])).collect();
        let params: Vec<String> = (d.params)().iter().map(|s| format!("{}={:?}", s.key, s.kind)).collect();
        println!("{} [{}] court={:?}\n  pads: {}\n  params: {}", d.id, d.prefix, fp.courtyard, pads.join(" "), params.join(" | "));
    }
}
