use cs_engine::devices::*;

use crate::*;

pub fn defs() -> Vec<ComponentDef> {
    vec![
        ComponentDef {
            id: "push_button",
            name: "Tactile push button",
            category: Category::Switch,
            description: "6 × 6 mm tactile switch. Pins 1-2 and 3-4 are internally connected; pressing joins both pairs. Hold the mouse button on it while simulating.",
            prefix: "SW",
            params: || vec![ParamSpec::choice("size", "Size", &["6x6 THT", "12x12 THT", "4x3 SMD"], "6x6 THT")],
            footprint: |p| {
                if p.s("size") == "4x3 SMD" {
                    // 4 × 3 mm SMD tact switch (the reset button of Nano-style boards).
                    let body = vec![
                        Primitive::cuboid([0.0, 0.0, 0.8], [4.0, 3.0, 1.6], Material::STEEL),
                        Primitive::cuboid([0.0, 0.0, 1.0], [3.0, 2.2, 1.9], Material::Plastic([240, 240, 235])),
                        Primitive::cylinder([0.0, 0.0, 2.2], Axis::Z, 1.4, 0.8, Material::Plastic([30, 30, 32])).tagged(Tag::Actuator),
                    ];
                    let pads = vec![
                        Pad::smd("1", "1", -2.5, -0.9, 0.9, 0.7),
                        Pad::smd("2", "2", 2.5, -0.9, 0.9, 0.7),
                        Pad::smd("3", "3", -2.5, 0.9, 0.9, 0.7),
                        Pad::smd("4", "4", 2.5, 0.9, 0.9, 0.7),
                    ];
                    return Footprint { pads, body, courtyard: [5.6, 3.4], is_module: false };
                }
                let big = p.s("size") == "12x12 THT";
                let (s, h, act, px, py) = if big { (12.0, 4.3, 7.0, 6.25, 2.5) } else { (6.0, 3.5, 3.5, 3.25, 2.25) };
                let body = vec![
                    Primitive::cuboid([0.0, 0.0, h * 0.5], [s, s, h], Material::BLACK_PLASTIC),
                    Primitive::cuboid([0.0, 0.0, h + 0.1], [s - 0.2, s - 0.2, 0.2], Material::STEEL),
                    Primitive::cylinder([0.0, 0.0, h + 0.85], Axis::Z, act, 1.5, Material::Plastic([30, 30, 32])).tagged(Tag::Actuator),
                ];
                let pads = vec![
                    Pad::tht("1", "1", -px, -py, 2.0, 1.1),
                    Pad::tht("2", "2", px, -py, 2.0, 1.1),
                    Pad::tht("3", "3", -px, py, 2.0, 1.1),
                    Pad::tht("4", "4", px, py, 2.0, 1.1),
                ];
                Footprint { pads, body, courtyard: [s + 1.5, s + 0.5], is_module: false }
            },
            build: |_, ctx| {
                let (p1, p2, p3, p4) = (ctx.pin("1"), ctx.pin("2"), ctx.pin("3"), ctx.pin("4"));
                let n12 = ctx.name("12");
                let n34 = ctx.name("34");
                ctx.circuit.add_device(Resistor::new(n12, p1, p2, 0.01));
                ctx.circuit.add_device(Resistor::new(n34, p3, p4, 0.01));
                let name = ctx.name("");
                let mut sw = Switch::new(name, p1, p3, false);
                sw.r_on = 0.1;
                let id = ctx.circuit.add_device(sw);
                ctx.bind(Binding::Switch { device: id });
            },
            summary: |p| p.s("size").to_string(),
            interaction: Interaction::Momentary,
            free_standing: false,
        },
        ComponentDef {
            id: "slide_switch",
            name: "Slide switch SPDT",
            category: Category::Switch,
            description: "SS12D00 slide switch: common pin 2 connects to pin 1 or pin 3. Click to toggle.",
            prefix: "SW",
            params: || vec![ParamSpec::boolean("position", "Position (1-2 / 2-3)", false).live()],
            footprint: |p| {
                let pos = if p.b("position") { 0.75 } else { -0.75 };
                let body = vec![
                    Primitive::cuboid([0.0, 0.0, 1.75], [8.6, 3.6, 3.5], Material::STEEL),
                    Primitive::cuboid([pos, 0.0, 3.5 + 2.0], [1.5, 1.5, 4.0], Material::BLACK_PLASTIC).tagged(Tag::Slider),
                ];
                let pads = vec![Pad::tht("1", "A", -2.0, 0.0, 1.5, 0.9), Pad::tht("2", "COM", 0.0, 0.0, 1.5, 0.9), Pad::tht("3", "B", 2.0, 0.0, 1.5, 0.9)];
                Footprint { pads, body, courtyard: [9.0, 4.0], is_module: false }
            },
            build: |p, ctx| {
                let (a, c, b) = (ctx.pin("1"), ctx.pin("2"), ctx.pin("3"));
                let na = ctx.name("A");
                let nb = ctx.name("B");
                let sa = ctx.circuit.add_device(Switch::new(na, c, a, !p.b("position")));
                let sb = ctx.circuit.add_device(Switch::new(nb, c, b, p.b("position")));
                ctx.bind(Binding::Spdt { a: sa, b: sb });
            },
            summary: |p| if p.b("position") { "2-3".into() } else { "1-2".into() },
            interaction: Interaction::Toggle,
            free_standing: false,
        },
    ]
}
