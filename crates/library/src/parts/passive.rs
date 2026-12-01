use cs_engine::devices::*;
use cs_engine::units::ESeries;

use super::si;
use crate::*;

pub fn defs() -> Vec<ComponentDef> {
    vec![
        ComponentDef {
            id: "resistor",
            name: "Resistor",
            category: Category::Passive,
            description: "Fixed resistor. Through-hole carbon/metal film or SMD thick film, E24/E96 values, colour code and marking generated from the value.",
            prefix: "R",
            params: || {
                vec![
                    ParamSpec::value("value", "Resistance", "Ω", Some(ESeries::E24), 0.1, 10e6, 1000.0),
                    ParamSpec::choice("tolerance", "Tolerance", &["0.1%", "1%", "5%", "10%"], "5%"),
                    ParamSpec::choice("package", "Package", &["Axial 1/4W", "Axial 1/2W", "Axial 1W", "0402", "0603", "0805", "1206", "2512"], "Axial 1/4W"),
                ]
            },
            footprint: |p| {
                let tol = tolerance(p);
                let v = p.f("value");
                match p.s("package") {
                    "Axial 1/4W" | "Axial 1/2W" | "Axial 1W" => {
                        let (len, dia, pitch) = match p.s("package") {
                            "Axial 1/2W" => (9.0, 3.2, 12.7),
                            "Axial 1W" => (11.0, 4.5, 15.24),
                            _ => (6.3, 2.5, 10.16),
                        };
                        let bands = resistor_bands(v, tol * 100.0);
                        let n = bands.len() as f32;
                        let placed: Vec<(f32, [u8; 3])> = bands
                            .into_iter()
                            .enumerate()
                            .map(|(i, c)| {
                                let pos = if (i as f32) < n - 1.0 { 0.18 + i as f32 * 0.13 } else { 0.82 };
                                (pos, c)
                            })
                            .collect();
                        let base = if tol < 0.02 { [70, 120, 190] } else { [214, 190, 150] };
                        axial(len, dia, pitch, 0.6, Material::Bands { base, bands: placed }, ["1", "2"])
                    }
                    code => chip_smd(code, Material::Plastic([25, 25, 25]), ["1", "2"], Some(smd_marking(v, tol * 100.0))),
                }
            },
            build: |p, ctx| {
                let (a, b) = (ctx.pin("1"), ctx.pin("2"));
                let r = ctx.toleranced(p.f("value"), tolerance(p));
                let name = ctx.name("");
                let id = ctx.circuit.add_device(Resistor::new(name, a, b, r));
                ctx.bind(Binding::Rating { device: id, what: RatingKind::Power, limit: resistor_power(p.s("package")) });
            },
            summary: |p| format!("{} {} {}", si(p.f("value"), "Ω"), p.s("tolerance"), p.s("package")),
            interaction: Interaction::None,
            free_standing: false,
        },
        ComponentDef {
            id: "capacitor_ceramic",
            name: "Ceramic capacitor",
            category: Category::Passive,
            description: "Multilayer ceramic (MLCC) or disc capacitor. Very low ESR; C0G/X7R/Y5V dielectrics.",
            prefix: "C",
            params: || {
                vec![
                    ParamSpec::value("value", "Capacitance", "F", Some(ESeries::E12), 1e-12, 100e-6, 100e-9),
                    ParamSpec::choice("voltage", "Rated voltage", &["6.3V", "10V", "16V", "25V", "50V", "100V"], "50V"),
                    ParamSpec::choice("dielectric", "Dielectric", &["C0G", "X7R", "X5R", "Y5V"], "X7R"),
                    ParamSpec::choice("package", "Package", &["Disc 5mm", "0402", "0603", "0805", "1206"], "0805"),
                ]
            },
            footprint: |p| {
                let marking = cap_code(p.f("value"));
                match p.s("package") {
                    "Disc 5mm" => ceramic_disc(5.0, 5.08, marking, ["1", "2"]),
                    code => chip_smd(code, Material::Ceramic([176, 140, 96]), ["1", "2"], None),
                }
            },
            build: |p, ctx| {
                let (a, b) = (ctx.pin("1"), ctx.pin("2"));
                let tol = if p.s("dielectric") == "C0G" { 0.05 } else if p.s("dielectric") == "Y5V" { 0.2 } else { 0.1 };
                let c = ctx.toleranced(p.f("value"), tol);
                let name = ctx.name("");
                let id = ctx.circuit.add_device(Capacitor::new(name, a, b, c).with_esr(0.01));
                ctx.bind(Binding::Rating { device: id, what: RatingKind::Voltage, limit: p.get("voltage").map(|v| v.as_f64()).unwrap_or(50.0) });
            },
            summary: |p| format!("{} {} {} {}", si(p.f("value"), "F"), p.s("voltage"), p.s("dielectric"), p.s("package")),
            interaction: Interaction::None,
            free_standing: false,
        },
        ComponentDef {
            id: "capacitor_electrolytic",
            name: "Electrolytic capacitor",
            category: Category::Passive,
            description: "Aluminium electrolytic, radial. Polarised: reverse voltage and over-voltage are flagged. ESR scales with can size.",
            prefix: "C",
            params: || {
                vec![
                    ParamSpec::value("value", "Capacitance", "F", Some(ESeries::E6), 0.1e-6, 10e-3, 100e-6),
                    ParamSpec::choice("voltage", "Rated voltage", &["6.3V", "10V", "16V", "25V", "35V", "50V", "63V"], "16V"),
                ]
            },
            footprint: |p| {
                let (d, h, pitch) = can_size(p.f("value"), p.get("voltage").map(|v| v.as_f64()).unwrap_or(16.0));
                radial_can(d, h, pitch, [30, 40, 90], ["+", "-"])
            },
            build: |p, ctx| {
                let (a, b) = (ctx.pin("1"), ctx.pin("2"));
                let c = ctx.toleranced(p.f("value"), 0.2);
                let vr = p.get("voltage").map(|v| v.as_f64()).unwrap_or(16.0);
                let (d, _, _) = can_size(p.f("value"), vr);
                let esr = (2.5 / d as f64).powi(2) * 0.6 + 0.02;
                let name = ctx.name("");
                let id = ctx.circuit.add_device(Capacitor::new(name, a, b, c).with_esr(esr).with_leakage((vr / (0.01e-6 * c * 1e6 * vr + 3e-6)).max(1e5)));
                ctx.bind(Binding::Rating { device: id, what: RatingKind::Voltage, limit: vr });
                ctx.bind(Binding::Rating { device: id, what: RatingKind::ReverseVoltage, limit: 1.0 });
            },
            summary: |p| format!("{} {}", si(p.f("value"), "F"), p.s("voltage")),
            interaction: Interaction::None,
            free_standing: false,
        },
        ComponentDef {
            id: "inductor",
            name: "Inductor",
            category: Category::Passive,
            description: "Inductor with DC resistance. Axial choke or SMD power inductor.",
            prefix: "L",
            params: || {
                vec![
                    ParamSpec::value("value", "Inductance", "H", Some(ESeries::E12), 100e-9, 1.0, 10e-6),
                    ParamSpec::choice("package", "Package", &["Axial", "1210", "CD54"], "Axial"),
                ]
            },
            footprint: |p| match p.s("package") {
                "1210" => chip_smd("1210", Material::Plastic([60, 60, 62]), ["1", "2"], None),
                "CD54" => {
                    let mut f = chip_smd("2512", Material::Plastic([40, 40, 40]), ["1", "2"], None);
                    f.body = vec![
                        Primitive::cylinder([0.0, 0.0, 2.25], Axis::Z, 5.4, 4.5, Material::Plastic([35, 35, 35])),
                        Primitive::cylinder([0.0, 0.0, 2.25], Axis::Z, 4.4, 4.52, Material::Copper),
                    ];
                    f.pads = vec![Pad::smd("1", "1", -2.0, 0.0, 1.6, 4.0), Pad::smd("2", "2", 2.0, 0.0, 1.6, 4.0)];
                    f.courtyard = [6.0, 6.0];
                    f
                }
                _ => axial(8.0, 3.5, 12.7, 0.6, Material::Plastic([40, 120, 80]), ["1", "2"]),
            },
            build: |p, ctx| {
                let (a, b) = (ctx.pin("1"), ctx.pin("2"));
                let l = p.f("value");
                let dcr = (l * 1e6).sqrt() * 0.03 + 0.01;
                let name = ctx.name("");
                ctx.circuit.add_device(Inductor::new(name, a, b, l).with_dcr(dcr));
            },
            summary: |p| format!("{} {}", si(p.f("value"), "H"), p.s("package")),
            interaction: Interaction::None,
            free_standing: false,
        },
        ComponentDef {
            id: "potentiometer",
            name: "Potentiometer",
            category: Category::Passive,
            description: "Rotary potentiometer or trimmer. Scroll over it while simulating to turn the knob.",
            prefix: "RV",
            params: || {
                vec![
                    ParamSpec::value("value", "Resistance", "Ω", Some(ESeries::E6), 100.0, 1e6, 10e3),
                    ParamSpec::choice("taper", "Taper", &["Linear (B)", "Log (A)"], "Linear (B)"),
                    ParamSpec::choice("package", "Package", &["RV09 rotary", "3362 trimmer"], "RV09 rotary"),
                    ParamSpec::number("position", "Wiper position", "%", 0.0, 100.0, 1.0, 50.0).live(),
                ]
            },
            footprint: |p| {
                let mut prims = Vec::new();
                let pads;
                if p.s("package") == "3362 trimmer" {
                    prims.push(Primitive::cuboid([0.0, 0.0, 2.4], [6.6, 7.0, 4.8], Material::Plastic([40, 70, 170])));
                    prims.push(Primitive::cylinder([0.0, 0.0, 4.9], Axis::Z, 3.0, 0.4, Material::WHITE_PLASTIC).tagged(Tag::Knob));
                    prims.push(Primitive::cuboid([0.0, 0.0, 5.15], [2.6, 0.5, 0.15], Material::Plastic([30, 30, 30])).tagged(Tag::Knob));
                    pads = vec![Pad::tht("1", "A", -2.54, -1.27, 1.6, 0.8), Pad::tht("2", "W", 0.0, 1.27, 1.6, 0.8), Pad::tht("3", "B", 2.54, -1.27, 1.6, 0.8)];
                } else {
                    prims.push(Primitive::cuboid([0.0, 0.0, 3.25], [9.8, 11.0, 6.5], Material::Plastic([30, 50, 120])));
                    prims.push(Primitive::cylinder([0.0, 0.0, 7.5], Axis::Z, 7.0, 2.0, Material::STEEL));
                    prims.push(Primitive::cylinder([0.0, 0.0, 11.0], Axis::Z, 6.0, 5.0, Material::Plastic([220, 220, 222])).tagged(Tag::Knob));
                    prims.push(Primitive::cuboid([0.0, 2.2, 13.55], [0.8, 1.6, 0.1], Material::Plastic([30, 30, 30])).tagged(Tag::Knob));
                    pads = vec![Pad::tht("1", "A", -2.5, -6.5, 1.8, 1.0), Pad::tht("2", "W", 0.0, -6.5, 1.8, 1.0), Pad::tht("3", "B", 2.5, -6.5, 1.8, 1.0)];
                    for x in [-2.5f32, 0.0, 2.5] {
                        prims.push(Primitive::cuboid([x, -6.0, 0.0], [0.8, 0.3, 4.4], Material::Tin));
                    }
                }
                Footprint { pads, body: prims, courtyard: [10.0, 14.0], is_module: false }
            },
            build: |p, ctx| {
                let (a, w, b) = (ctx.pin("1"), ctx.pin("2"), ctx.pin("3"));
                let r = ctx.toleranced(p.f("value"), 0.2);
                let name = ctx.name("");
                let mut pot = Potentiometer::new(name, a, w, b, r);
                pot.log_taper = p.s("taper").starts_with("Log");
                pot.position = p.f("position") / 100.0;
                let id = ctx.circuit.add_device(pot);
                ctx.bind(Binding::Pot { device: id });
            },
            summary: |p| format!("{} {} {:.0}%", si(p.f("value"), "Ω"), p.s("taper"), p.f("position")),
            interaction: Interaction::Knob("position"),
            free_standing: false,
        },
        ComponentDef {
            id: "ldr",
            name: "Photoresistor (LDR)",
            category: Category::Passive,
            description: "GL5528 light dependent resistor: ~10 kΩ at 10 lux, ~1 MΩ in darkness. Scroll to change the light level.",
            prefix: "LDR",
            params: || vec![ParamSpec::number("lux", "Illuminance", "lux", 0.1, 10000.0, 10.0, 100.0).live()],
            footprint: |_| {
                let body = vec![
                    Primitive::cylinder([0.0, 0.0, 4.0], Axis::Z, 5.1, 2.0, Material::Ceramic([230, 225, 215])),
                    Primitive::cuboid([0.0, 0.0, 5.02], [3.6, 3.0, 0.04], Material::Plastic([190, 60, 40])),
                    vertical_lead(-1.7, 0.0, 3.0, 0.5, Material::Tin),
                    vertical_lead(1.7, 0.0, 3.0, 0.5, Material::Tin),
                ];
                Footprint { pads: vec![Pad::tht("1", "1", -1.7, 0.0, 1.5, 0.8), Pad::tht("2", "2", 1.7, 0.0, 1.5, 0.8)], body, courtyard: [5.5, 5.5], is_module: false }
            },
            build: |p, ctx| {
                let (a, b) = (ctx.pin("1"), ctx.pin("2"));
                let curve = ResistanceCurve::Ldr { r10: 10e3, gamma: 0.7 };
                let name = ctx.name("");
                let id = ctx.circuit.add_device(Resistor::new(name, a, b, curve.resistance(p.f("lux"))));
                ctx.bind(Binding::VariableResistor { device: id, curve });
            },
            summary: |p| format!("GL5528 @ {:.0} lux", p.f("lux")),
            interaction: Interaction::Knob("lux"),
            free_standing: false,
        },
        ComponentDef {
            id: "ntc",
            name: "NTC thermistor",
            category: Category::Passive,
            description: "10 kΩ NTC, B = 3950 K. Scroll to change its temperature.",
            prefix: "TH",
            params: || vec![ParamSpec::number("temp", "Temperature", "°C", -40.0, 150.0, 1.0, 25.0).live()],
            footprint: |_| {
                let body = vec![
                    Primitive::dome([0.0, 0.0, 4.0], 3.0, 2.0, Material::Plastic([40, 40, 45])),
                    Primitive::cylinder([0.0, 0.0, 3.5], Axis::Z, 3.0, 1.0, Material::Plastic([40, 40, 45])),
                    vertical_lead(-1.27, 0.0, 3.0, 0.4, Material::Tin),
                    vertical_lead(1.27, 0.0, 3.0, 0.4, Material::Tin),
                ];
                Footprint { pads: vec![Pad::tht("1", "1", -1.27, 0.0, 1.4, 0.7), Pad::tht("2", "2", 1.27, 0.0, 1.4, 0.7)], body, courtyard: [4.0, 4.0], is_module: false }
            },
            build: |p, ctx| {
                let (a, b) = (ctx.pin("1"), ctx.pin("2"));
                let curve = ResistanceCurve::Ntc { r25: 10e3, beta: 3950.0 };
                let name = ctx.name("");
                let id = ctx.circuit.add_device(Resistor::new(name, a, b, curve.resistance(p.f("temp"))));
                ctx.bind(Binding::VariableResistor { device: id, curve });
            },
            summary: |p| format!("10k NTC @ {:.0} °C", p.f("temp")),
            interaction: Interaction::Knob("temp"),
            free_standing: false,
        },
    ]
}

fn tolerance(p: &Params) -> f64 {
    p.s("tolerance").trim_end_matches('%').parse::<f64>().unwrap_or(5.0) / 100.0
}

fn resistor_power(package: &str) -> f64 {
    match package {
        "Axial 1/2W" => 0.5,
        "Axial 1W" => 1.0,
        "0402" => 0.0625,
        "0603" => 0.1,
        "0805" => 0.125,
        "1206" => 0.25,
        "2512" => 1.0,
        _ => 0.25,
    }
}

/// EIA capacitor code ("104" = 100 nF).
fn cap_code(f: f64) -> String {
    let pf = f * 1e12;
    if pf < 10.0 {
        return format!("{pf:.0}");
    }
    let exp = pf.log10().floor() as i32 - 1;
    let mant = (pf / 10f64.powi(exp)).round() as i64;
    format!("{mant}{exp}")
}

/// Typical radial can (diameter, height, lead pitch) for a value / voltage.
fn can_size(c: f64, v: f64) -> (f32, f32, f32) {
    let cv = c * 1e6 * v;
    if cv <= 50.0 {
        (4.0, 7.0, 1.5)
    } else if cv <= 250.0 {
        (5.0, 11.0, 2.0)
    } else if cv <= 1000.0 {
        (6.3, 11.0, 2.5)
    } else if cv <= 3000.0 {
        (8.0, 12.0, 3.5)
    } else if cv <= 8000.0 {
        (10.0, 16.0, 5.0)
    } else if cv <= 25000.0 {
        (13.0, 21.0, 5.0)
    } else {
        (16.0, 26.0, 7.5)
    }
}
