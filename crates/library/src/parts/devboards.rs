//! Development boards that are a single module (they plug into a breadboard).

use cs_engine::devices::*;

use crate::*;

const ESP32_LEFT: [&str; 15] = ["EN", "VP/IO36", "VN/IO39", "IO34", "IO35", "IO32", "IO33", "IO25", "IO26", "IO27", "IO14", "IO12", "IO13", "GND", "VIN"];
const ESP32_RIGHT: [&str; 15] = ["IO23", "IO22", "TX0/IO1", "RX0/IO3", "IO21", "IO19", "IO18", "IO5", "TX2/IO17", "RX2/IO16", "IO4", "IO2", "IO15", "GND", "3V3"];

pub fn defs() -> Vec<ComponentDef> {
    vec![ComponentDef {
        id: "esp32_devkit",
        name: "ESP32 DevKit V1 (30 pin)",
        category: Category::Microcontroller,
        description: "ESP32-WROOM-32 development board (DOIT DevKit V1, 30 pins, rows 25.4 mm apart: too wide for one breadboard, it straddles two with the inner rails removed). AMS1117-3.3 regulator from VIN or USB, EN pull-up, power LED. Electrical model of the supply only: Xtensa firmware is not executed yet, so the GPIOs stay high-impedance.",
        prefix: "U",
        params: || {
            vec![
                ParamSpec::number("load_ma", "Average supply current", "mA", 1.0, 500.0, 1.0, 80.0),
                ParamSpec::boolean("plugged", "USB cable plugged (click)", false).live(),
            ]
        },
        footprint: |p| {
            let lift = 2.5;
            let top = lift + 1.6;
            let mut pads = Vec::new();
            // Board, WROOM carrier with its antenna, USB, buttons and passives: Blender model.
            let mut body = vec![Primitive::model("esp32_devkit_pcb", [0.0; 3], Material::Pcb([22, 22, 26]))];
            for (row, (labels, y)) in [(ESP32_LEFT, 12.7f32), (ESP32_RIGHT, -12.7)].into_iter().enumerate() {
                for (i, l) in labels.iter().enumerate() {
                    let x = 17.78 - i as f32 * 2.54;
                    let mut pad = Pad::tht((row * 15 + i + 1).to_string(), *l, x, y, 1.7, 1.0);
                    if i == 0 && row == 0 {
                        pad = pad.square();
                    }
                    pads.push(pad);
                    body.push(Primitive::cuboid([x, y, lift * 0.5], [2.54, 2.54, lift], Material::BLACK_PLASTIC));
                    body.push(square_post(x, y, -3.0, top + 0.6));
                }
            }
            // WROOM-32 shield can (marked), CP2102, AMS1117 and the LEDs.
            body.push(Primitive::model("esp32_shield", [0.0; 3], Material::STEEL).labeled("ESP32-WROOM-32"));
            body.push(Primitive::cuboid([-15.0, 4.0, top + 0.5], [5.0, 5.0, 1.0], Material::Epoxy).labeled("CP2102"));
            body.push(Primitive::cuboid([-15.0, -6.0, top + 0.8], [6.5, 3.5, 1.6], Material::Epoxy).labeled("AMS1117"));
            body.push(Primitive::cuboid([-9.0, 8.0, top + 0.3], [1.6, 0.8, 0.6], Material::Lens([255, 40, 30])));
            body.push(Primitive::cuboid([-9.0, -8.0, top + 0.3], [1.6, 0.8, 0.6], Material::Lens([40, 120, 255])));
            if p.b("plugged") {
                body.extend(usb_micro_plug([-26.4, 0.0, top + 1.4], Axis::X));
            }
            Footprint { pads, body, courtyard: [52.0, 29.0], is_module: true }
        },
        build: |p, ctx| {
            let (gnd, vin, v33, en) = (ctx.pin("14"), ctx.pin("15"), ctx.pin("30"), ctx.pin("1"));
            let gnd2 = ctx.pin("29");
            let n = ctx.name("gnd2");
            ctx.circuit.add_device(Resistor::new(n, gnd, gnd2, 0.01));
            // USB: host 5 V through the reverse-protection Schottky onto VIN.
            let vbus = ctx.internal("vbus");
            let n = ctx.name("usb");
            let mut host = BenchSupply::new(n, vbus, gnd, 5.0, 0.5);
            host.r_out = 0.25;
            host.enabled = p.b("plugged");
            let id = ctx.circuit.add_device(host);
            ctx.bind(Binding::BenchSupply { device: id });
            let n = ctx.name("D1");
            ctx.circuit.add_device(Diode::new(n, vbus, vin, DiodeModel::d1n5819()));
            let n = ctx.name("U2");
            let reg = ctx.circuit.add_device(LinearRegulator::new(n, vin, gnd, v33, RegulatorModel::ams1117(3.3)));
            ctx.bind(Binding::Rating { device: reg, what: RatingKind::Power, limit: 1.0 });
            let n = ctx.name("C");
            ctx.circuit.add_device(Capacitor::new(n, v33, gnd, 22e-6));
            let n = ctx.name("R_EN");
            ctx.circuit.add_device(Resistor::new(n, v33, en, 10e3));
            // Power LED: red, 1 kΩ from 3V3.
            let led_a = ctx.internal("led");
            let n = ctx.name("R_LED");
            ctx.circuit.add_device(Resistor::new(n, v33, led_a, 1e3));
            let n = ctx.name("LED");
            let led = ctx.circuit.add_device(Diode::new(n, led_a, gnd, DiodeModel::led(2.0, 0.02, 1.9, 10.0)));
            ctx.bind(Binding::Led { device: led, color: [255, 40, 30], nominal_current: 0.002 });
            let n = ctx.name("");
            let mut load = SupplyLoad::new(n, v33, gnd, p.f("load_ma") * 1e-3);
            load.knee = 1.0;
            let id = ctx.circuit.add_device(load);
            ctx.bind(Binding::Rating { device: id, what: RatingKind::Voltage, limit: 3.6 });
        },
        summary: |p| format!("DevKit, {:.0} mA (firmware not emulated)", p.f("load_ma")),
        interaction: Interaction::Toggle,
        free_standing: false,
    }]
}
