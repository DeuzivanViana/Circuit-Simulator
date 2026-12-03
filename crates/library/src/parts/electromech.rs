use cs_engine::devices::*;

use crate::*;

pub fn defs() -> Vec<ComponentDef> {
    vec![
        ComponentDef {
            id: "dc_motor",
            name: "DC motor",
            category: Category::Electromechanical,
            description: "Brushed DC motor: armature R and L, back-EMF and rotor dynamics (inertia, viscous and static friction). Remember the flyback diode!",
            prefix: "M",
            params: || {
                vec![
                    ParamSpec::choice("model", "Model", &["130 (3-6V)", "N20 (6V)"], "130 (3-6V)"),
                    ParamSpec::choice("mount", "Mounting", &["Horizontal", "Vertical (shaft up)"], "Horizontal"),
                    ParamSpec::choice("shaft", "On the shaft", &["Flag", "Bare (for a gear or wheel)"], "Flag"),
                ]
            },
            footprint: |p| {
                let small = p.s("model").starts_with("N20");
                let (dia, len) = if small { (12.0, 15.0) } else { (20.0, 25.0) };
                let flag = p.s("shaft") == "Flag";
                if p.s("mount").starts_with("Vertical") {
                    let mut body = vec![
                        Primitive::cylinder([0.0, 0.0, len * 0.5], Axis::Z, dia, len, Material::STEEL),
                        Primitive::cylinder([0.0, 0.0, len + 1.0], Axis::Z, dia * 0.5, 2.0, Material::WHITE_PLASTIC),
                        Primitive::cylinder([0.0, 0.0, len + 6.0], Axis::Z, 2.0, 9.0, Material::STEEL).tagged(Tag::Rotor),
                    ];
                    if flag {
                        body.push(Primitive::cuboid([0.0, 0.0, len + 9.5], [dia * 1.6, 3.0, 1.5], Material::Plastic([230, 160, 20])).tagged(Tag::Rotor));
                    }
                    let pads = vec![Pad::terminal("1", "+", -3.0, -dia * 0.5 - 1.5, 3.0, 1.5), Pad::terminal("2", "-", 3.0, -dia * 0.5 - 1.5, 3.0, 1.5)];
                    return Footprint { pads, body, courtyard: [dia + 2.0, dia + 4.0], is_module: true };
                }
                let mut body = vec![
                    Primitive::cylinder([0.0, 0.0, dia * 0.5], Axis::Y, dia, len, Material::STEEL),
                    Primitive::cylinder([0.0, len * 0.5 + 1.0, dia * 0.5], Axis::Y, dia * 0.5, 2.0, Material::WHITE_PLASTIC),
                    Primitive::cylinder([0.0, len * 0.5 + 6.0, dia * 0.5], Axis::Y, 2.0, 9.0, Material::STEEL).tagged(Tag::Rotor),
                ];
                if flag {
                    body.push(Primitive::cuboid([0.0, len * 0.5 + 9.5, dia * 0.5], [dia * 1.6, 1.5, 3.0], Material::Plastic([230, 160, 20])).tagged(Tag::Rotor));
                }
                let pads = vec![Pad::terminal("1", "+", -3.0, -len * 0.5 - 2.0, dia * 0.5, 1.5), Pad::terminal("2", "-", 3.0, -len * 0.5 - 2.0, dia * 0.5, 1.5)];
                Footprint { pads, body, courtyard: [dia, len + 12.0], is_module: true }
            },
            build: |p, ctx| {
                let (a, b) = (ctx.pin("1"), ctx.pin("2"));
                let model = if p.s("model").starts_with("N20") { DcMotorModel::n20() } else { DcMotorModel::motor_130() };
                let name = ctx.name("");
                let id = ctx.circuit.add_device(DcMotor::new(name, a, b, model));
                ctx.bind(Binding::Motor { device: id });
            },
            summary: |p| p.s("model").to_string(),
            interaction: Interaction::None,
            free_standing: true,
        },
        ComponentDef {
            id: "servo",
            name: "Hobby servo",
            category: Category::Electromechanical,
            description: "SG90 / MG996R servo. Decodes the real pulse width on the signal wire (544-2400 µs → 0-180°), moves at the datasheet speed and draws motion current from V+.",
            prefix: "M",
            params: || vec![ParamSpec::choice("model", "Model", &["SG90", "MG996R"], "SG90")],
            footprint: |p| {
                let big = p.s("model") == "MG996R";
                let (w, d, h) = if big { (40.7, 19.7, 37.0) } else { (22.8, 12.2, 22.5) };
                let color = if big { [25, 25, 28] } else { [30, 90, 200] };
                let body = vec![
                    Primitive::cuboid([0.0, 0.0, h * 0.5], [w, d, h], Material::Plastic(color)).labeled(p.s("model")),
                    Primitive::cuboid([0.0, 0.0, h * 0.72], [w + 9.4, d, 2.5], Material::Plastic(color)),
                    Primitive::cylinder([w * 0.5 - d * 0.5, 0.0, h + 2.0], Axis::Z, d * 0.9, 4.0, Material::Plastic(color)),
                    Primitive::cylinder([w * 0.5 - d * 0.5, 0.0, h + 4.6], Axis::Z, 4.6, 1.2, Material::WHITE_PLASTIC),
                    Primitive::cuboid([w * 0.5 - d * 0.5 + 7.0, 0.0, h + 5.2], [18.0, 4.0, 1.4], Material::WHITE_PLASTIC).tagged(Tag::Horn),
                ];
                let pads = vec![
                    Pad::terminal("1", "GND (brown)", -w * 0.5 - 8.0, -2.54, 1.5, 1.2),
                    Pad::terminal("2", "V+ (red)", -w * 0.5 - 8.0, 0.0, 1.5, 1.2),
                    Pad::terminal("3", "SIG (orange)", -w * 0.5 - 8.0, 2.54, 1.5, 1.2),
                ];
                Footprint { pads, body, courtyard: [w + 10.0, d], is_module: true }
            },
            build: |p, ctx| {
                let (g, v, s) = (ctx.pin("1"), ctx.pin("2"), ctx.pin("3"));
                let name = ctx.name("");
                let servo = if p.s("model") == "MG996R" { Servo::mg996r(name, s, v, g) } else { Servo::sg90(name, s, v, g) };
                let id = ctx.circuit.add_device(servo);
                ctx.bind(Binding::Servo { device: id });
            },
            summary: |p| p.s("model").to_string(),
            interaction: Interaction::None,
            free_standing: true,
        },
        ComponentDef {
            id: "drone_motor",
            name: "Drone motor + ESC",
            category: Category::Electromechanical,
            description: "Brushless outrunner with propeller driven by an ESC (servo-style 1000-2000 µs throttle, arms at minimum throttle). Battery current, RPM and thrust follow the motor KV, winding resistance and propeller load.",
            prefix: "M",
            params: || vec![ParamSpec::choice("model", "Motor / prop", &["2204 2300KV + 5045", "2207 1750KV + 5\" tri", "1104 7500KV + 2\""], "2204 2300KV + 5045")],
            footprint: |p| {
                let (bell, h, prop) = match p.s("model") {
                    "2207 1750KV + 5\" tri" => (28.0, 20.0, 127.0),
                    "1104 7500KV + 2\"" => (14.0, 10.0, 51.0),
                    _ => (28.0, 18.0, 127.0),
                };
                let body = vec![
                    Primitive::cylinder([0.0, 40.0, 2.0], Axis::Z, bell + 4.0, 4.0, Material::Metal { color: [60, 60, 65], roughness: 0.4 }),
                    Primitive::cylinder([0.0, 40.0, 4.0 + h * 0.5], Axis::Z, bell, h, Material::Metal { color: [180, 40, 40], roughness: 0.3 }).tagged(Tag::Rotor),
                    Primitive::cylinder([0.0, 40.0, 4.0 + h + 2.5], Axis::Z, 5.0, 5.0, Material::STEEL),
                    Primitive::cuboid([0.0, 40.0, 4.0 + h + 2.0], [prop, prop * 0.09, 1.2], Material::Plastic([30, 160, 220])).tagged(Tag::Rotor),
                    Primitive::cuboid([0.0, 0.0, 3.0], [26.0, 13.0, 6.0], Material::Plastic([40, 40, 46])).labeled("ESC 20A"),
                    Primitive::cylinder([-6.0, 20.0, 2.0], Axis::Y, 1.6, 26.0, Material::Plastic([20, 20, 20])),
                    Primitive::cylinder([0.0, 20.0, 2.0], Axis::Y, 1.6, 26.0, Material::Plastic([20, 20, 20])),
                    Primitive::cylinder([6.0, 20.0, 2.0], Axis::Y, 1.6, 26.0, Material::Plastic([20, 20, 20])),
                ];
                let mut body = body;
                // Input side: 16 AWG battery leads with tinned ends, and the servo lead
                // (brown GND, red BEC unused on this opto ESC, orange signal) ending in a
                // female 3-pin housing.
                for (x, c) in [(-5.0, [200, 30, 30]), (-1.5, [25, 25, 25])] {
                    body.push(Primitive::cylinder([x, -21.25, 2.5], Axis::Y, 2.6, 29.5, Material::Plastic(c)));
                    body.push(Primitive::cylinder([x, -37.0, 2.5], Axis::Y, 1.4, 2.0, Material::Tin));
                }
                for (x, c) in [(2.0, [120, 70, 35]), (4.54, [200, 40, 40]), (7.08, [235, 140, 30])] {
                    body.push(Primitive::cylinder([x, -16.25, 1.5], Axis::Y, 1.0, 19.5, Material::Plastic(c)));
                }
                body.push(Primitive::cuboid([4.54, -33.0, 1.5], [7.62, 14.0, 2.5], Material::BLACK_PLASTIC));
                let pads = vec![
                    Pad::terminal("1", "BAT+ (red lead)", -5.0, -38.0, 2.5, 1.4),
                    Pad::terminal("2", "BAT- (black lead)", -1.5, -38.0, 2.5, 1.4),
                    Pad::terminal("3", "SIGNAL (orange)", 7.08, -40.0, 1.5, 1.0),
                    Pad::terminal("4", "GND (brown)", 2.0, -40.0, 1.5, 1.0),
                ];
                Footprint { pads, body, courtyard: [30.0, 84.0], is_module: true }
            },
            build: |p, ctx| {
                let (bp, bn, sig) = (ctx.pin("1"), ctx.pin("2"), ctx.pin("3"));
                // The servo-lead ground is the battery negative inside the ESC.
                let sg = ctx.pin("4");
                let n = ctx.name("sig_gnd");
                ctx.circuit.add_device(Resistor::new(n, sg, bn, 0.02));
                let model = match p.s("model") {
                    "2207 1750KV + 5\" tri" => BldcModel::quad_2207_1750kv(),
                    "1104 7500KV + 2\"" => BldcModel::micro_1104_7500kv(),
                    _ => BldcModel::quad_2204_2300kv_5045(),
                };
                let name = ctx.name("");
                let id = ctx.circuit.add_device(EscMotor::new(name, bp, bn, sig, Some(model)));
                ctx.bind(Binding::Esc { device: id });
            },
            summary: |p| p.s("model").to_string(),
            interaction: Interaction::None,
            free_standing: true,
        },
        ComponentDef {
            id: "relay",
            name: "Relay SRD-05VDC",
            category: Category::Electromechanical,
            description: "5 V sugar-cube relay: 70 Ω / 0.2 H coil, pull-in 75 %, drop-out 10 % of nominal current, 10 A contacts.",
            prefix: "K",
            params: || vec![ParamSpec::choice("coil", "Coil", &["5V", "12V"], "5V")],
            footprint: |p| {
                let body = vec![Primitive::cuboid([0.0, 0.0, 7.65], [19.0, 15.5, 15.3], Material::Plastic([30, 80, 190])).labeled(format!("SRD-{}DC", p.s("coil").replace('V', "VDC")))];
                let pads = vec![
                    Pad::tht("1", "COIL1", -6.0, -6.0, 2.0, 1.2),
                    Pad::tht("2", "COIL2", -6.0, 6.0, 2.0, 1.2),
                    Pad::tht("3", "COM", -8.0, 0.0, 2.2, 1.3),
                    Pad::tht("4", "NC", 6.0, -6.0, 2.2, 1.3),
                    Pad::tht("5", "NO", 6.0, 6.0, 2.2, 1.3),
                ];
                Footprint { pads, body, courtyard: [19.5, 16.0], is_module: false }
            },
            build: |p, ctx| {
                let pins = [ctx.pin("1"), ctx.pin("2"), ctx.pin("3"), ctx.pin("5"), ctx.pin("4")];
                let (v, r) = if p.s("coil") == "12V" { (12.0, 400.0) } else { (5.0, 70.0) };
                let name = ctx.name("");
                let id = ctx.circuit.add_device(Relay::new(name, pins, v, r));
                ctx.bind(Binding::Relay { device: id });
            },
            summary: |p| format!("SRD-{}DC", p.s("coil")),
            interaction: Interaction::None,
            free_standing: false,
        },
        ComponentDef {
            id: "buzzer",
            name: "Active buzzer",
            category: Category::Electromechanical,
            description: "12 mm active buzzer (internal oscillator), ~30 mA at 5 V.",
            prefix: "BZ",
            params: || vec![ParamSpec::choice("voltage", "Rated", &["5V", "3.3V"], "5V")],
            footprint: |_| {
                let body = vec![
                    Primitive::cylinder([0.0, 0.0, 4.75], Axis::Z, 12.0, 9.5, Material::BLACK_PLASTIC),
                    Primitive::cylinder([0.0, 0.0, 9.52], Axis::Z, 2.0, 0.05, Material::Plastic([5, 5, 5])),
                ];
                Footprint { pads: vec![Pad::tht("1", "+", -3.8, 0.0, 1.6, 0.8), Pad::tht("2", "-", 3.8, 0.0, 1.6, 0.8)], body, courtyard: [12.0, 12.0], is_module: false }
            },
            build: |p, ctx| {
                let (a, b) = (ctx.pin("1"), ctx.pin("2"));
                let i = if p.s("voltage") == "3.3V" { 0.025 } else { 0.03 };
                let name = ctx.name("");
                let mut load = SupplyLoad::new(name, a, b, i);
                load.knee = 1.5;
                let id = ctx.circuit.add_device(load);
                ctx.bind(Binding::Buzzer { device: id, nominal_current: i });
            },
            summary: |p| format!("active {}", p.s("voltage")),
            interaction: Interaction::None,
            free_standing: false,
        },
    ]
}
