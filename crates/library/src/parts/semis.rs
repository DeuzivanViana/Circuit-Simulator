use cs_engine::devices::*;

use crate::*;

pub fn defs() -> Vec<ComponentDef> {
    vec![
        ComponentDef {
            id: "diode",
            name: "Diode",
            category: Category::Semiconductor,
            description: "Rectifier, signal, Schottky and Zener diodes with SPICE models (junction capacitance, recovery, breakdown).",
            prefix: "D",
            params: || {
                vec![
                    ParamSpec::choice("part", "Part", &["1N4148", "1N4007", "1N5819", "Zener 3V3", "Zener 5V1", "Zener 12V"], "1N4148"),
                    ParamSpec::choice("package", "Package", &["THT", "SMD"], "THT"),
                ]
            },
            footprint: |p| {
                let smd = p.s("package") == "SMD";
                let part = p.s("part");
                if smd {
                    let code = if part == "1N4148" || part.starts_with("Zener") { "SOD-123" } else { "SMA" };
                    let mut f = chip_smd(code, Material::Epoxy, ["A", "K"], Some(part.replace("Zener ", "Z")));
                    let (l, w, h, _, _) = chip_dims(code);
                    f.body.push(Primitive::cuboid([l * 0.28, 0.0, h + 0.01], [0.3, w * 0.9, 0.02], Material::Plastic([200, 200, 200])));
                    f
                } else if part == "1N4148" || part.starts_with("Zener") {
                    // DO-35 glass with black cathode band.
                    let mut f = axial(3.8, 1.9, 7.62, 0.5, Material::Bands { base: [200, 90, 60], bands: vec![(0.82, [20, 20, 20])] }, ["A", "K"]);
                    f.pads[1].shape = PadShape::Rect;
                    f
                } else {
                    let mut f = axial(5.2, 2.7, 10.16, 0.8, Material::Bands { base: [30, 30, 32], bands: vec![(0.85, [200, 200, 200])] }, ["A", "K"]);
                    f.pads[1].shape = PadShape::Rect;
                    f
                }
            },
            build: |p, ctx| {
                let (a, k) = (ctx.pin("1"), ctx.pin("2"));
                let (model, imax) = match p.s("part") {
                    "1N4007" => (DiodeModel::d1n4007(), 1.0),
                    "1N5819" => (DiodeModel::d1n5819(), 1.0),
                    "Zener 3V3" => (DiodeModel::zener(3.3), 0.15),
                    "Zener 5V1" => (DiodeModel::zener(5.1), 0.1),
                    "Zener 12V" => (DiodeModel::zener(12.0), 0.04),
                    _ => (DiodeModel::d1n4148(), 0.3),
                };
                let name = ctx.name("");
                let id = ctx.circuit.add_device(Diode::new(name, a, k, model));
                let pmax = if p.s("part").starts_with("Zener") { 0.5 } else { imax * 0.9 };
                ctx.bind(Binding::Rating { device: id, what: RatingKind::Power, limit: pmax });
            },
            summary: |p| format!("{} {}", p.s("part"), p.s("package")),
            interaction: Interaction::None,
            free_standing: false,
        },
        ComponentDef {
            id: "led",
            name: "LED",
            category: Category::Semiconductor,
            description: "Light emitting diode. Forward voltage and I-V slope per colour from typical datasheets; brightness follows the real current. Over-current is flagged.",
            prefix: "LED",
            params: || {
                vec![
                    ParamSpec::choice("color", "Colour", &["Red", "Green", "Blue", "Yellow", "White", "Orange", "Infrared"], "Red"),
                    ParamSpec::choice("package", "Package", &["5mm", "3mm", "0603", "0805", "1206"], "5mm"),
                ]
            },
            footprint: |p| {
                let rgb = led_rgb(p.s("color"));
                match p.s("package") {
                    "5mm" | "3mm" => {
                        let d = if p.s("package") == "5mm" { 5.0 } else { 3.0 };
                        let lift = 1.0;
                        let h = if d > 4.0 { 8.6 } else { 5.3 };
                        let tint = [rgb[0] / 2 + 100, rgb[1] / 2 + 100, rgb[2] / 2 + 100];
                        let body = vec![
                            Primitive::cylinder([0.0, 0.0, lift + 0.5], Axis::Z, d + 0.8, 1.0, Material::Lens(tint)),
                            Primitive::cylinder([0.0, 0.0, lift + 1.0 + (h - 1.0 - d * 0.5) * 0.5], Axis::Z, d, h - 1.0 - d * 0.5, Material::Lens(tint)),
                            Primitive::dome([0.0, 0.0, lift + h - d * 0.5], d, d * 0.5, Material::Lens(tint)),
                            vertical_lead(-1.27, 0.0, lift + 2.0, 0.5, Material::Tin),
                            vertical_lead(1.27, 0.0, lift + 2.0, 0.5, Material::Tin),
                        ];
                        let pads = vec![Pad::tht("1", "A", -1.27, 0.0, 1.6, 0.8), Pad::tht("2", "K", 1.27, 0.0, 1.6, 0.8).square()];
                        Footprint { pads, body, courtyard: [d + 1.0, d + 1.0], is_module: false }
                    }
                    code => {
                        let mut f = chip_smd(code, Material::Plastic([235, 235, 230]), ["A", "K"], None);
                        let (l, w, h, _, _) = chip_dims(code);
                        f.body.push(Primitive::cuboid([0.0, 0.0, h + 0.05], [l * 0.6, w * 0.8, 0.1], Material::Lens([rgb[0] / 2 + 120, rgb[1] / 2 + 120, rgb[2] / 2 + 120])));
                        f
                    }
                }
            },
            build: |p, ctx| {
                let (a, k) = (ctx.pin("1"), ctx.pin("2"));
                let (vf, n, rs) = match p.s("color") {
                    "Green" => (2.2, 2.0, 12.0),
                    "Blue" => (3.1, 3.0, 15.0),
                    "White" => (3.1, 3.0, 15.0),
                    "Yellow" => (2.1, 1.9, 10.0),
                    "Orange" => (2.05, 1.9, 10.0),
                    "Infrared" => (1.25, 1.6, 2.5),
                    _ => (2.0, 1.9, 10.0),
                };
                let tht = matches!(p.s("package"), "5mm" | "3mm");
                let inom = if tht { 0.02 } else { 0.01 };
                let imax = if tht { 0.03 } else { 0.025 };
                let name = ctx.name("");
                let id = ctx.circuit.add_device(Diode::new(name, a, k, DiodeModel::led(vf, 0.02, n, rs)));
                ctx.bind(Binding::Led { device: id, color: led_rgb(p.s("color")), nominal_current: inom });
                ctx.bind(Binding::Rating { device: id, what: RatingKind::Current, limit: imax });
            },
            summary: |p| format!("{} {}", p.s("color"), p.s("package")),
            interaction: Interaction::None,
            free_standing: false,
        },
        ComponentDef {
            id: "bjt",
            name: "Bipolar transistor",
            category: Category::Semiconductor,
            description: "NPN / PNP BJT with Gummel-Poon parameters from the manufacturers' SPICE models (Early effect, high injection roll-off, capacitances).",
            prefix: "Q",
            params: || {
                vec![
                    ParamSpec::choice("part", "Part", &["2N2222", "2N3904", "2N3906", "BC547", "BC557", "S8050", "TIP120"], "2N2222"),
                    ParamSpec::choice("package", "Package", &["TO-92", "TO-92 (2.54 mm formed leads)", "SOT-23"], "TO-92"),
                ]
            },
            footprint: |p| {
                let part = p.s("part");
                // Pinout: 2N-series EBC, BC-series CBE, S8050 EBC, TIP120 BCE.
                let pins = bjt_pinout(part);
                if part == "TIP120" {
                    to220(pins, part)
                } else if p.s("package") == "SOT-23" {
                    sot23(["B", "E", "C"], &part[part.len().saturating_sub(3)..])
                } else if p.s("package").starts_with("TO-92 (") {
                    to92_pitch(pins, part, 2.54)
                } else {
                    to92(pins, part)
                }
            },
            build: |p, ctx| {
                let part = p.s("part");
                let fp_pins = if part != "TIP120" && p.s("package") == "SOT-23" { ["B", "E", "C"] } else { bjt_pinout(part) };
                let find = |name: &str| (fp_pins.iter().position(|x| *x == name).unwrap() + 1).to_string();
                let (c, b, e) = (find("C"), find("B"), find("E"));
                let (c, b, e) = (ctx.pin(&c), ctx.pin(&b), ctx.pin(&e));
                let (model, pmax) = match part {
                    "2N3904" => (BjtModel::npn_2n3904(), 0.625),
                    "2N3906" => (BjtModel::pnp_2n3906(), 0.625),
                    "BC547" => (BjtModel::npn_bc547(), 0.5),
                    "BC557" => (BjtModel::pnp_bc557(), 0.5),
                    "S8050" => (BjtModel::npn_s8050(), 1.0),
                    "TIP120" => (BjtModel::npn_tip120_effective(), 2.0),
                    _ => (BjtModel::npn_2n2222(), 0.625),
                };
                let pmax = if p.s("package") == "SOT-23" && part != "TIP120" { 0.3 } else { pmax };
                let name = ctx.name("");
                let id = ctx.circuit.add_device(Bjt::new(name, c, b, e, model));
                ctx.bind(Binding::Rating { device: id, what: RatingKind::Power, limit: pmax });
            },
            summary: |p| format!("{} {}", p.s("part"), if p.s("part") == "TIP120" { "TO-220" } else { p.s("package") }),
            interaction: Interaction::None,
            free_standing: false,
        },
        ComponentDef {
            id: "mosfet",
            name: "MOSFET",
            category: Category::Semiconductor,
            description: "N / P channel enhancement MOSFET (level 1 model fitted to datasheet VGS(th) and RDS(on)) with body diode and gate capacitance.",
            prefix: "Q",
            params: || vec![ParamSpec::choice("part", "Part", &["2N7000", "BSS138", "AO3400", "AO3401", "IRLZ44N", "IRF540N"], "IRLZ44N")],
            footprint: |p| match p.s("part") {
                "2N7000" => to92(["S", "G", "D"], "2N7000"),
                "BSS138" => sot23(["G", "S", "D"], "SS"),
                "AO3400" => sot23(["G", "S", "D"], "A0"),
                "AO3401" => sot23(["G", "S", "D"], "A1"),
                part => to220(["G", "D", "S"], part),
            },
            build: |p, ctx| {
                let part = p.s("part");
                let pins: [&str; 3] = match part {
                    "2N7000" => ["S", "G", "D"],
                    "BSS138" | "AO3400" | "AO3401" => ["G", "S", "D"],
                    _ => ["G", "D", "S"],
                };
                let find = |name: &str| (pins.iter().position(|x| *x == name).unwrap() + 1).to_string();
                let (d, g, s) = (find("D"), find("G"), find("S"));
                let (d, g, s) = (ctx.pin(&d), ctx.pin(&g), ctx.pin(&s));
                let (model, pmax) = match part {
                    "2N7000" => (MosfetModel::n_2n7000(), 0.4),
                    "BSS138" => (MosfetModel::n_bss138(), 0.36),
                    "AO3400" => (MosfetModel::n_ao3400(), 1.4),
                    "AO3401" => (MosfetModel::p_ao3401(), 1.4),
                    "IRF540N" => (MosfetModel::n_irf540n(), 2.0),
                    _ => (MosfetModel::n_irlz44n(), 2.0),
                };
                let pchan = model.polarity == Polarity::P;
                let name = ctx.name("");
                let id = ctx.circuit.add_device(Mosfet::new(name, d, g, s, model));
                // Body diode: source -> drain for N, drain -> source for P.
                let bd = DiodeModel { is: 1e-12, n: 1.2, rs: 0.01, bv: None, ibv: 1e-3, cj0: 100e-12, vj: 0.8, m: 0.4, tt: 50e-9 };
                let (an, ca) = if pchan { (d, s) } else { (s, d) };
                let bname = ctx.name("body");
                ctx.circuit.add_device(Diode::new(bname, an, ca, bd));
                ctx.bind(Binding::Rating { device: id, what: RatingKind::Power, limit: pmax });
            },
            summary: |p| p.s("part").to_string(),
            interaction: Interaction::None,
            free_standing: false,
        },
    ]
}

pub fn led_rgb(color: &str) -> [u8; 3] {
    match color {
        "Green" => [40, 255, 80],
        "Blue" => [40, 110, 255],
        "Yellow" => [255, 220, 30],
        "White" => [240, 245, 255],
        "Orange" => [255, 130, 20],
        "Infrared" => [90, 20, 40],
        _ => [255, 30, 20],
    }
}

fn bjt_pinout(part: &str) -> [&'static str; 3] {
    match part {
        "BC547" | "BC557" => ["C", "B", "E"],
        "TIP120" => ["B", "C", "E"],
        _ => ["E", "B", "C"],
    }
}
