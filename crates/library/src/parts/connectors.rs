use cs_engine::devices::*;

use crate::*;

pub fn defs() -> Vec<ComponentDef> {
    vec![
        ComponentDef {
            id: "pin_header",
            name: "Pin header",
            category: Category::Connector,
            description: "2.54 mm male pin header or female socket, 1 or 2 rows. Header pins are the board's terminals (the 'group' interface).",
            prefix: "J",
            params: || {
                vec![
                    ParamSpec::number("pins", "Pins per row", "", 1.0, 40.0, 1.0, 4.0),
                    ParamSpec::choice("rows", "Rows", &["1", "2"], "1"),
                    ParamSpec::choice("gender", "Type", &["Male", "Female"], "Male"),
                    ParamSpec::choice("labels", "Pin names (comma separated)", &[""], ""),
                ]
            },
            footprint: |p| {
                let cols = p.f("pins").round().clamp(1.0, 40.0) as usize;
                let rows = if p.s("rows") == "2" { 2 } else { 1 };
                let labels: Vec<String> = p.s("labels").split(',').map(|s| s.trim().to_string()).filter(|s| !s.is_empty()).collect();
                header(cols, rows, p.s("gender") == "Female", &labels)
            },
            build: |_, _| {},
            summary: |p| format!("{}x{} {}", p.s("rows"), p.f("pins").round(), p.s("gender")),
            interaction: Interaction::None,
            free_standing: false,
        },
        ComponentDef {
            id: "screw_terminal",
            name: "Screw terminal",
            category: Category::Connector,
            description: "5.08 mm pitch PCB screw terminal block.",
            prefix: "J",
            params: || vec![ParamSpec::choice("pins", "Positions", &["2", "3"], "2")],
            footprint: |p| {
                let n: usize = p.s("pins").parse().unwrap_or(2);
                let w = n as f32 * 5.08;
                let mut body = vec![Primitive::cuboid([0.0, 0.0, 5.0], [w, 7.6, 10.0], Material::Plastic([40, 120, 60]))];
                let mut pads = Vec::new();
                for i in 0..n {
                    let x = -w * 0.5 + 2.54 + i as f32 * 5.08;
                    pads.push(Pad::tht((i + 1).to_string(), (i + 1).to_string(), x, 0.0, 2.4, 1.3));
                    body.push(Primitive::cylinder([x, 1.5, 10.1], Axis::Z, 3.2, 0.4, Material::STEEL));
                    body.push(Primitive::cuboid([x, 1.5, 10.35], [2.6, 0.5, 0.2], Material::Plastic([20, 20, 20])));
                }
                Footprint { pads, body, courtyard: [w, 8.0], is_module: false }
            },
            build: |_, _| {},
            summary: |p| format!("{}-pin 5.08 mm", p.s("pins")),
            interaction: Interaction::None,
            free_standing: false,
        },
        ComponentDef {
            id: "crystal",
            name: "Quartz crystal",
            category: Category::Passive,
            description: "HC-49/S crystal (16 MHz). The MCU clock is taken from its configured frequency; electrically it is a few pF of shunt capacitance.",
            prefix: "Y",
            params: || vec![ParamSpec::choice("freq", "Frequency", &["16MHz", "8MHz", "12MHz", "32.768kHz"], "16MHz")],
            footprint: |p| {
                let body = vec![
                    Primitive::cuboid([0.0, 0.0, 0.3 + 1.75], [11.0, 4.65, 3.5], Material::STEEL).labeled(p.s("freq")),
                    vertical_lead(-2.44, 0.0, 0.3, 0.45, Material::Tin),
                    vertical_lead(2.44, 0.0, 0.3, 0.45, Material::Tin),
                ];
                Footprint { pads: vec![Pad::tht("1", "1", -2.44, 0.0, 1.5, 0.8), Pad::tht("2", "2", 2.44, 0.0, 1.5, 0.8)], body, courtyard: [11.5, 5.0], is_module: false }
            },
            build: |_, ctx| {
                let (a, b) = (ctx.pin("1"), ctx.pin("2"));
                let name = ctx.name("");
                ctx.circuit.add_device(Capacitor::new(name, a, b, 5e-12));
            },
            summary: |p| p.s("freq").to_string(),
            interaction: Interaction::None,
            free_standing: false,
        },
    ]
}
