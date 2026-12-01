use cs_engine::devices::*;

use crate::*;

const DUAL_OPAMP: [&str; 8] = ["OUTA", "INA-", "INA+", "V-", "INB+", "INB-", "OUTB", "V+"];
const SINGLE_OPAMP: [&str; 8] = ["NULL", "IN-", "IN+", "V-", "NULL", "OUT", "V+", "NC"];
const NE555: [&str; 8] = ["GND", "TRIG", "OUT", "RESET", "CTRL", "THRES", "DISCH", "VCC"];

fn dip_or_soic(package: &str, labels: &[&str], marking: &str) -> Footprint {
    if package == "SOIC-8" {
        soic(labels, marking)
    } else {
        dip(labels, marking)
    }
}

pub fn defs() -> Vec<ComponentDef> {
    vec![
        ComponentDef {
            id: "opamp",
            name: "Operational amplifier",
            category: Category::Integrated,
            description: "Op-amp macro model: open-loop gain, GBW pole, slew rate, output swing to the rails, short-circuit current and supply current from the datasheet.",
            prefix: "U",
            params: || {
                vec![
                    ParamSpec::choice("part", "Part", &["LM358 (dual)", "TL072 (dual)", "MCP6002 (dual, RRIO)", "LM741"], "LM358 (dual)"),
                    ParamSpec::choice("package", "Package", &["DIP-8", "SOIC-8"], "DIP-8"),
                ]
            },
            footprint: |p| {
                let part = p.s("part");
                let marking = part.split(' ').next().unwrap_or("OPAMP");
                let labels: &[&str] = if part == "LM741" { &SINGLE_OPAMP } else { &DUAL_OPAMP };
                dip_or_soic(p.s("package"), labels, marking)
            },
            build: |p, ctx| {
                let part = p.s("part");
                let model = match part {
                    "TL072 (dual)" => OpAmpModel::tl072(),
                    "MCP6002 (dual, RRIO)" => OpAmpModel::mcp6002(),
                    "LM741" => OpAmpModel::lm741(),
                    _ => OpAmpModel::lm358(),
                };
                if part == "LM741" {
                    let (inn, inp, vee, out, vcc) = (ctx.pin("2"), ctx.pin("3"), ctx.pin("4"), ctx.pin("6"), ctx.pin("7"));
                    let name = ctx.name("");
                    ctx.circuit.add_device(OpAmp::new(name, inp, inn, out, vcc, vee, model));
                } else {
                    let (vcc, vee) = (ctx.pin("8"), ctx.pin("4"));
                    let (oa, ina_n, ina_p) = (ctx.pin("1"), ctx.pin("2"), ctx.pin("3"));
                    let (inb_p, inb_n, ob) = (ctx.pin("5"), ctx.pin("6"), ctx.pin("7"));
                    let na = ctx.name("A");
                    let nb = ctx.name("B");
                    ctx.circuit.add_device(OpAmp::new(na, ina_p, ina_n, oa, vcc, vee, model.clone()));
                    ctx.circuit.add_device(OpAmp::new(nb, inb_p, inb_n, ob, vcc, vee, model));
                }
            },
            summary: |p| format!("{} {}", p.s("part"), p.s("package")),
            interaction: Interaction::None,
            free_standing: false,
        },
        ComponentDef {
            id: "comparator",
            name: "Comparator LM393",
            category: Category::Integrated,
            description: "Dual open-collector comparator. Needs a pull-up resistor on each output, like the real part.",
            prefix: "U",
            params: || vec![ParamSpec::choice("package", "Package", &["DIP-8", "SOIC-8"], "DIP-8")],
            footprint: |p| dip_or_soic(p.s("package"), &DUAL_OPAMP, "LM393"),
            build: |_, ctx| {
                let (vcc, gnd) = (ctx.pin("8"), ctx.pin("4"));
                let (oa, ina_n, ina_p) = (ctx.pin("1"), ctx.pin("2"), ctx.pin("3"));
                let (inb_p, inb_n, ob) = (ctx.pin("5"), ctx.pin("6"), ctx.pin("7"));
                let na = ctx.name("A");
                let nb = ctx.name("B");
                ctx.circuit.add_device(Comparator::new(na, ina_p, ina_n, oa, vcc, gnd));
                ctx.circuit.add_device(Comparator::new(nb, inb_p, inb_n, ob, vcc, gnd));
            },
            summary: |p| format!("LM393 {}", p.s("package")),
            interaction: Interaction::None,
            free_standing: false,
        },
        ComponentDef {
            id: "timer555",
            name: "555 timer",
            category: Category::Integrated,
            description: "NE555 (bipolar, 1.7 V output drop, 3 mA supply) or TLC555 (CMOS, rail-to-rail). Internal 5k-5k-5k divider and threshold comparators.",
            prefix: "U",
            params: || {
                vec![
                    ParamSpec::choice("part", "Part", &["NE555", "TLC555"], "NE555"),
                    ParamSpec::choice("package", "Package", &["DIP-8", "SOIC-8"], "DIP-8"),
                ]
            },
            footprint: |p| dip_or_soic(p.s("package"), &NE555, p.s("part")),
            build: |p, ctx| {
                let pins: Vec<_> = (1..=8).map(|i| ctx.pin(&i.to_string())).collect();
                let name = ctx.name("");
                let cmos = p.s("part") == "TLC555";
                ctx.circuit.add_device(Timer555::new(name, [pins[0], pins[1], pins[2], pins[3], pins[4], pins[5], pins[6], pins[7]], cmos));
            },
            summary: |p| format!("{} {}", p.s("part"), p.s("package")),
            interaction: Interaction::None,
            free_standing: false,
        },
        ComponentDef {
            id: "regulator",
            name: "Linear regulator",
            category: Category::Power,
            description: "78xx, LM317 and AMS1117 / MCP1700 LDOs: dropout, load regulation, current limit and ground current. Dissipation is checked against the package.",
            prefix: "U",
            params: || vec![ParamSpec::choice("part", "Part", &["7805", "7812", "LM317", "AMS1117-5.0", "AMS1117-3.3", "MCP1700-3.3"], "7805")],
            footprint: |p| match p.s("part") {
                "LM317" => to220(["ADJ", "OUT", "IN"], "LM317T"),
                "AMS1117-5.0" | "AMS1117-3.3" => sot223(["GND", "OUT", "IN", "OUT"], &format!("AMS1117 {}", &p.s("part")[8..])),
                "MCP1700-3.3" => to92(["GND", "IN", "OUT"], "1700"),
                part => to220(["IN", "GND", "OUT"], &format!("L{part}CV")),
            },
            build: |p, ctx| {
                let part = p.s("part");
                let (model, inp, rf, out, pmax) = match part {
                    "LM317" => (RegulatorModel::lm317(), "3", "1", "2", 2.0),
                    "AMS1117-5.0" => (RegulatorModel::ams1117(5.0), "3", "1", "2", 1.0),
                    "AMS1117-3.3" => (RegulatorModel::ams1117(3.3), "3", "1", "2", 1.0),
                    "MCP1700-3.3" => (RegulatorModel::mcp1700(3.3), "2", "1", "3", 0.5),
                    "7812" => (RegulatorModel::lm7812(), "1", "2", "3", 2.0),
                    _ => (RegulatorModel::lm7805(), "1", "2", "3", 2.0),
                };
                let (i, r, o) = (ctx.pin(inp), ctx.pin(rf), ctx.pin(out));
                if part.starts_with("AMS1117") {
                    // Tab is internally the output.
                    let tab = ctx.pin("4");
                    let n = ctx.name("tab");
                    ctx.circuit.add_device(Resistor::new(n, o, tab, 0.001));
                }
                let name = ctx.name("");
                let id = ctx.circuit.add_device(LinearRegulator::new(name, i, r, o, model));
                ctx.bind(Binding::Rating { device: id, what: RatingKind::Power, limit: pmax });
            },
            summary: |p| p.s("part").to_string(),
            interaction: Interaction::None,
            free_standing: false,
        },
    ]
}
