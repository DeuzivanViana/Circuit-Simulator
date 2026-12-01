use cs_engine::devices::*;

use crate::*;

fn binding_post(x: f32, y: f32, z: f32, color: [u8; 3]) -> Vec<Primitive> {
    vec![
        Primitive::cylinder([x, y, z + 5.0], Axis::Z, 9.0, 10.0, Material::Plastic(color)),
        Primitive::cylinder([x, y, z + 11.0], Axis::Z, 4.0, 2.0, Material::Gold),
    ]
}

pub fn defs() -> Vec<ComponentDef> {
    vec![
        ComponentDef {
            id: "bench_supply",
            name: "Bench power supply",
            category: Category::Instrument,
            description: "Laboratory DC supply 0-30 V / 0-5 A with constant-voltage / constant-current regulation. Click to switch the output on/off; scroll to change the voltage.",
            prefix: "PSU",
            params: || {
                vec![
                    ParamSpec::number("voltage", "Voltage set", "V", 0.0, 30.0, 0.1, 5.0).live(),
                    ParamSpec::number("current", "Current limit", "A", 0.01, 5.0, 0.01, 1.0).live(),
                    ParamSpec::boolean("on", "Output on", true).live(),
                ]
            },
            footprint: |_| {
                let (w, d, h) = (140.0, 110.0, 65.0);
                let mut body = vec![
                    Primitive::cuboid([0.0, 0.0, h * 0.5], [w, d, h], Material::Metal { color: [52, 54, 58], roughness: 0.55 }),
                    Primitive::cuboid([0.0, -d * 0.5 - 0.5, h * 0.5], [w - 6.0, 1.0, h - 6.0], Material::Plastic([24, 25, 27])),
                    Primitive::cuboid([-25.0, -d * 0.5 - 1.1, h * 0.65], [60.0, 0.3, 18.0], Material::Screen),
                    Primitive::cylinder([35.0, -d * 0.5 - 4.0, h * 0.7], Axis::Y, 14.0, 7.0, Material::Plastic([40, 40, 42])).tagged(Tag::Knob),
                    Primitive::cylinder([55.0, -d * 0.5 - 4.0, h * 0.7], Axis::Y, 10.0, 7.0, Material::Plastic([40, 40, 42])),
                ];
                body.extend(binding_post(30.0, -40.0, h, [200, 30, 30]));
                body.extend(binding_post(50.0, -40.0, h, [25, 25, 25]));
                for i in 0..6 {
                    body.push(Primitive::cuboid([-40.0 + i as f32 * 14.0, 20.0, h + 0.1], [8.0, 30.0, 0.2], Material::Plastic([30, 30, 32])));
                }
                let pads = vec![Pad::terminal("+", "+", 30.0, -40.0, h + 12.0, 4.0), Pad::terminal("-", "-", 50.0, -40.0, h + 12.0, 4.0)];
                Footprint { pads, body, courtyard: [w, d], is_module: true }
            },
            build: |p, ctx| {
                let (pos, neg) = (ctx.pin("+"), ctx.pin("-"));
                let name = ctx.name("");
                let mut s = BenchSupply::new(name, pos, neg, p.f("voltage"), p.f("current"));
                s.enabled = p.b("on");
                let id = ctx.circuit.add_device(s);
                ctx.bind(Binding::BenchSupply { device: id });
            },
            summary: |p| format!("{:.2} V / {:.2} A {}", p.f("voltage"), p.f("current"), if p.b("on") { "ON" } else { "OFF" }),
            interaction: Interaction::Knob("voltage"),
            free_standing: true,
        },
        ComponentDef {
            id: "battery",
            name: "Battery",
            category: Category::Power,
            description: "Battery or cell with realistic open-circuit voltage and internal resistance (9 V PP3, 2×AA, CR2032, 18650 Li-ion, 3S LiPo).",
            prefix: "BT",
            params: || vec![ParamSpec::choice("type", "Type", &["9V PP3", "2xAA", "CR2032", "18650 Li-ion", "LiPo 3S 2200mAh", "LiPo 1S 500mAh"], "9V PP3")],
            footprint: |p| {
                let (w, d, h, color, label): (f32, f32, f32, [u8; 3], &str) = match p.s("type") {
                    "2xAA" => (31.0, 57.0, 15.0, [30, 30, 30], "2xAA"),
                    "CR2032" => (24.0, 24.0, 5.0, [190, 190, 195], "CR2032"),
                    "18650 Li-ion" => (21.0, 70.0, 21.0, [40, 90, 180], "18650"),
                    "LiPo 3S 2200mAh" => (34.0, 105.0, 24.0, [30, 30, 34], "3S 2200"),
                    "LiPo 1S 500mAh" => (20.0, 48.0, 8.0, [200, 200, 205], "1S 500"),
                    _ => (26.5, 48.5, 17.5, [30, 30, 32], "9V"),
                };
                let mut body = Vec::new();
                if p.s("type") == "18650 Li-ion" || p.s("type") == "CR2032" {
                    if p.s("type") == "CR2032" {
                        body.push(Primitive::cylinder([0.0, 0.0, h * 0.5], Axis::Z, 20.0, 3.2, Material::STEEL).labeled(label));
                        body.push(Primitive::cuboid([0.0, 0.0, 1.0], [w, d, 2.0], Material::BLACK_PLASTIC));
                    } else {
                        body.push(Primitive::cylinder([0.0, 0.0, h * 0.5], Axis::Y, 18.5, 65.0, Material::Plastic(color)));
                        body.push(Primitive::cuboid([0.0, 0.0, 2.0], [w, d + 6.0, 4.0], Material::BLACK_PLASTIC));
                    }
                } else {
                    body.push(Primitive::cuboid([0.0, 0.0, h * 0.5], [w, d, h], Material::Plastic(color)).labeled(label));
                }
                let pads = vec![Pad::terminal("+", "+", -w * 0.25, d * 0.5 + 3.0, 2.0, 2.0), Pad::terminal("-", "-", w * 0.25, d * 0.5 + 3.0, 2.0, 2.0)];
                body.push(Primitive::cylinder([-w * 0.25, d * 0.5 + 1.5, 2.0], Axis::Y, 1.6, 3.0, Material::Plastic([200, 30, 30])));
                body.push(Primitive::cylinder([w * 0.25, d * 0.5 + 1.5, 2.0], Axis::Y, 1.6, 3.0, Material::Plastic([25, 25, 25])));
                Footprint { pads, body, courtyard: [w, d + 6.0], is_module: true }
            },
            build: |p, ctx| {
                let (pos, neg) = (ctx.pin("+"), ctx.pin("-"));
                let (v, r) = match p.s("type") {
                    "2xAA" => (3.1, 0.3),
                    "CR2032" => (3.0, 15.0),
                    "18650 Li-ion" => (3.9, 0.045),
                    "LiPo 3S 2200mAh" => (11.7, 0.02),
                    "LiPo 1S 500mAh" => (3.9, 0.08),
                    _ => (9.3, 1.7),
                };
                let name = ctx.name("");
                let id = ctx.circuit.add_device(VoltageSource::dc(name, pos, neg, v).with_internal_resistance(r));
                ctx.bind(Binding::Source { device: id });
            },
            summary: |p| p.s("type").to_string(),
            interaction: Interaction::None,
            free_standing: true,
        },
        ComponentDef {
            id: "usb_micro",
            name: "Micro-USB connector",
            category: Category::Power,
            description: "Board-mounted micro-B receptacle. When 'cable plugged' is on, a USB 2.0 host supplies 5.0 V with a 500 mA limit through VBUS.",
            prefix: "J",
            params: || vec![ParamSpec::boolean("plugged", "Cable plugged", true).live(), ParamSpec::number("vbus", "Host VBUS", "V", 4.4, 5.25, 0.01, 5.0)],
            footprint: |p| {
                let labels = ["VBUS", "D-", "D+", "ID", "GND"];
                let mut pads = Vec::new();
                for (i, l) in labels.iter().enumerate() {
                    pads.push(Pad::smd((i + 1).to_string(), *l, -1.3 + i as f32 * 0.65, 2.0, 0.4, 1.35));
                }
                let mut body = vec![
                    Primitive::cuboid([0.0, 0.0, 1.5], [7.5, 5.0, 3.0], Material::STEEL),
                    Primitive::cuboid([0.0, -2.4, 1.6], [6.0, 0.3, 1.9], Material::Plastic([20, 20, 20])),
                ];
                if p.b("plugged") {
                    body.push(Primitive::cuboid([0.0, -8.0, 1.6], [10.0, 12.0, 6.0], Material::BLACK_PLASTIC));
                    body.push(Primitive::cylinder([0.0, -24.0, 1.6], Axis::Y, 3.5, 20.0, Material::BLACK_PLASTIC));
                }
                Footprint { pads, body, courtyard: [8.0, 6.0], is_module: false }
            },
            build: |p, ctx| {
                let (vbus, gnd) = (ctx.pin("1"), ctx.pin("5"));
                let name = ctx.name("host");
                let mut s = BenchSupply::new(name, vbus, gnd, p.f("vbus"), 0.5);
                s.r_out = 0.25;
                s.enabled = p.b("plugged");
                let id = ctx.circuit.add_device(s);
                ctx.bind(Binding::BenchSupply { device: id });
            },
            summary: |p| if p.b("plugged") { "USB 5 V / 500 mA".into() } else { "unplugged".into() },
            interaction: Interaction::Toggle,
            free_standing: false,
        },
        ComponentDef {
            id: "barrel_jack",
            name: "DC barrel jack",
            category: Category::Power,
            description: "5.5 × 2.1 mm DC jack. With the adapter plugged in it supplies the chosen voltage (wall adapter with 2 A limit).",
            prefix: "J",
            params: || {
                vec![
                    ParamSpec::boolean("plugged", "Adapter plugged", true).live(),
                    ParamSpec::choice("adapter", "Adapter", &["5V 2A", "9V 2A", "12V 2A"], "9V 2A"),
                ]
            },
            footprint: |_| {
                let body = vec![
                    Primitive::cuboid([0.0, 0.0, 5.5], [9.0, 14.0, 11.0], Material::BLACK_PLASTIC),
                    Primitive::cylinder([0.0, -7.0, 6.5], Axis::Y, 5.5, 0.4, Material::Plastic([5, 5, 5])),
                ];
                let pads = vec![
                    Pad::tht("1", "+ (pin)", 0.0, 6.0, 3.0, 1.6),
                    Pad::tht("2", "- (sleeve)", 0.0, 0.0, 3.0, 1.6),
                    Pad::tht("3", "switch", 4.7, 3.0, 3.0, 1.6),
                ];
                Footprint { pads, body, courtyard: [10.0, 15.0], is_module: false }
            },
            build: |p, ctx| {
                let (pos, neg) = (ctx.pin("1"), ctx.pin("2"));
                let v = p.s("adapter").split('V').next().and_then(|s| s.parse::<f64>().ok()).unwrap_or(9.0);
                let name = ctx.name("adapter");
                let mut s = BenchSupply::new(name, pos, neg, v, 2.0);
                s.r_out = 0.1;
                s.enabled = p.b("plugged");
                let id = ctx.circuit.add_device(s);
                ctx.bind(Binding::BenchSupply { device: id });
            },
            summary: |p| format!("{} {}", p.s("adapter"), if p.b("plugged") { "" } else { "(unplugged)" }),
            interaction: Interaction::Toggle,
            free_standing: false,
        },
    ]
}
