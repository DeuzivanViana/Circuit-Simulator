//! Radio modules: 433 MHz ASK transmitter / receiver pair and an RC (PPM) receiver.

use cs_engine::devices::*;

use crate::*;

/// Pins of an upright module: square posts from under the surface up into the board.
fn pin_row(labels: &[&str], lift: f32, body: &mut Vec<Primitive>) -> Vec<Pad> {
    let n = labels.len();
    let mut pads = Vec::new();
    for (i, l) in labels.iter().enumerate() {
        let x = (i as f32 - (n as f32 - 1.0) * 0.5) * 2.54;
        pads.push(Pad::tht((i + 1).to_string(), *l, x, 0.0, 1.7, 1.0));
        body.push(square_post(x, 0.0, -3.0, lift + 2.0));
        // Solder fillet on the module side.
        body.push(Primitive::cuboid([x, -0.7, lift + 1.0], [1.4, 0.3, 1.4], Material::Tin));
    }
    pads
}

pub fn defs() -> Vec<ComponentDef> {
    vec![
        ComponentDef {
            id: "rf_tx_433",
            name: "433 MHz transmitter (FS1000A)",
            category: Category::Connector,
            description: "ASK/OOK transmitter module: the carrier is on while DATA is high. 3-12 V, up to ~10 kbit/s. Pair it with a receiver on the same frequency: the radio link is simulated, the receiver output follows the transmitted data (with its bandwidth limit).",
            prefix: "RF",
            params: || vec![ParamSpec::choice("freq", "Frequency", &["433.92MHz", "315MHz"], "433.92MHz")],
            footprint: |p| {
                let lift = 2.5;
                // Board, coiled antenna, pads and passives: Blender model.
                let mut body = vec![Primitive::model("fs1000a_board", [0.0; 3], Material::Pcb([24, 110, 60]))];
                let pads = pin_row(&["DATA", "VCC", "GND"], lift, &mut body);
                // SAW resonator can and the RF transistor.
                body.push(Primitive::cylinder([-3.0, -1.4, lift + 12.0], Axis::Y, 7.6, 1.6, Material::STEEL).labeled(if p.s("freq") == "315MHz" { "R315" } else { "R433" }));
                body.push(Primitive::cuboid([4.0, -0.95, lift + 6.0], [2.9, 0.7, 1.3], Material::Epoxy));
                Footprint { pads, body, courtyard: [19.5, 5.0], is_module: true }
            },
            build: |p, ctx| {
                let (data, vcc, gnd) = (ctx.pin("1"), ctx.pin("2"), ctx.pin("3"));
                // DATA drives the oscillator transistor's base through ~10 kΩ.
                let n = ctx.name("in");
                ctx.circuit.add_device(Resistor::new(n, data, gnd, 47e3));
                let name = ctx.name("");
                let mut load = SupplyLoad::new(name, vcc, gnd, 0.009);
                load.knee = 2.0;
                let id = ctx.circuit.add_device(load);
                ctx.bind(Binding::Rating { device: id, what: RatingKind::Voltage, limit: 12.5 });
                let mhz = if p.s("freq") == "315MHz" { 315.0 } else { 433.92 };
                ctx.bind(Binding::RfTx { data, vcc, gnd, mhz });
            },
            summary: |p| format!("ASK TX {}", p.s("freq")),
            interaction: Interaction::None,
            free_standing: false,
        },
        ComponentDef {
            id: "rf_rx_433",
            name: "433 MHz receiver (XY-MK-5V)",
            category: Category::Connector,
            description: "Superregenerative ASK receiver, 5 V. Its DATA output (both middle pins) reproduces the carrier of a transmitter on the same frequency. With no carrier the AGC turns the gain up and the output shows random noise, so firmware must frame its packets (preamble, start byte, checksum) like real code does.",
            prefix: "RF",
            params: || {
                vec![
                    ParamSpec::choice("freq", "Frequency", &["433.92MHz", "315MHz"], "433.92MHz"),
                    ParamSpec::boolean("noise", "Noise when no carrier", true),
                ]
            },
            footprint: |_| {
                let lift = 2.5;
                // Board, air-core tuning coil, coiled antenna and passives: Blender model.
                let mut body = vec![Primitive::model("xymk5v_board", [0.0; 3], Material::Pcb([24, 110, 60]))];
                let pads = pin_row(&["VCC", "DATA", "DATA", "GND"], lift, &mut body);
                // LM358 data slicer and the trimmer.
                body.push(Primitive::cuboid([-7.0, -1.4, lift + 7.0], [5.0, 1.6, 4.0], Material::Epoxy).labeled("358"));
                body.push(Primitive::cylinder([10.0, -1.6, lift + 6.0], Axis::Y, 3.0, 1.6, Material::Plastic([40, 90, 200])));
                Footprint { pads, body, courtyard: [30.5, 5.0], is_module: true }
            },
            build: |p, ctx| {
                let (vcc, d1, d2, gnd) = (ctx.pin("1"), ctx.pin("2"), ctx.pin("3"), ctx.pin("4"));
                let n = ctx.name("dlink");
                ctx.circuit.add_device(Resistor::new(n, d1, d2, 0.05));
                let name = ctx.name("");
                let mut load = SupplyLoad::new(name, vcc, gnd, 0.004);
                load.knee = 1.5;
                let id = ctx.circuit.add_device(load);
                ctx.bind(Binding::Rating { device: id, what: RatingKind::Voltage, limit: 5.5 });
                // LM358 output stage: weak pull-up, stronger sink.
                let mut io = IoElectrical::avr_5v();
                io.r_out_high = 600.0;
                io.r_out_low = 150.0;
                io.supply_current = 0.0;
                let bname = ctx.name("out");
                let bank = ctx.circuit.add_device(DigitalIoBank::new(bname, vcc, gnd, &[d1], io));
                let mhz = if p.s("freq") == "315MHz" { 315.0 } else { 433.92 };
                ctx.bind(Binding::RfRx { bank, vcc, gnd, mhz, noise: p.b("noise") });
            },
            summary: |p| format!("ASK RX {}", p.s("freq")),
            interaction: Interaction::None,
            free_standing: false,
        },
        ComponentDef {
            id: "rc_receiver",
            name: "RC receiver (PPM)",
            category: Category::Connector,
            description: "2.4 GHz radio-control receiver with a PPM sum output: 8 channels of 1000-2000 µs in a 22.5 ms frame. The sticks come from the keyboard (W/S throttle, A/D yaw, arrow keys pitch and roll) or a gamepad while the bench runs in flight mode.",
            prefix: "RX",
            params: || vec![],
            footprint: |_| {
                let mut body = vec![
                    Primitive::cuboid([0.0, 4.0, 6.5], [22.0, 13.0, 9.0], Material::BLACK_PLASTIC).labeled("PPM 8CH"),
                    Primitive::cuboid([0.0, 4.0, 1.25], [22.0, 13.0, 2.5], Material::Pcb([30, 30, 34])),
                    Primitive::cylinder([9.0, 10.0, 25.0], Axis::Z, 1.2, 40.0, Material::Plastic([20, 20, 20])),
                    Primitive::cylinder([9.0, 10.0, 48.0], Axis::Z, 0.6, 6.0, Material::Gold),
                ];
                let mut pads = Vec::new();
                for (i, l) in ["GND", "VCC", "PPM"].iter().enumerate() {
                    let x = (i as f32 - 1.0) * 2.54;
                    pads.push(Pad::tht((i + 1).to_string(), *l, x, -2.54, 1.7, 1.0));
                    body.push(square_post(x, -2.54, -3.0, 8.0));
                }
                Footprint { pads, body, courtyard: [22.5, 18.0], is_module: true }
            },
            build: |_, ctx| {
                let (gnd, vcc, ppm) = (ctx.pin("1"), ctx.pin("2"), ctx.pin("3"));
                let name = ctx.name("");
                let mut load = SupplyLoad::new(name, vcc, gnd, 0.03);
                load.knee = 1.5;
                let id = ctx.circuit.add_device(load);
                ctx.bind(Binding::Rating { device: id, what: RatingKind::Voltage, limit: 6.5 });
                let bname = ctx.name("ppm");
                let bank = ctx.circuit.add_device(DigitalIoBank::new(bname, vcc, gnd, &[ppm], IoElectrical { supply_current: 0.0, ..IoElectrical::avr_5v() }));
                ctx.bind(Binding::RcReceiver { bank, vcc, gnd });
            },
            summary: |_| "8 ch PPM".into(),
            interaction: Interaction::None,
            free_standing: false,
        },
    ]
}
