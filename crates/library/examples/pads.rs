fn main() {
    let lib = cs_library::Library::standard();
    for id in std::env::args().skip(1) {
        let d = lib.get(&id).expect("def");
        let fp = (d.footprint)(&d.default_params());
        let pads: Vec<String> = fp.pads.iter().map(|p| format!("{}({}) {:.2},{:.2}", p.name, p.label, p.pos[0], p.pos[1])).collect();
        println!("{id}: {}", pads.join(" | "));
    }
}
