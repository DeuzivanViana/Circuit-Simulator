use cs_engine::devices::*;

use crate::*;

pub fn defs() -> Vec<ComponentDef> {
    vec![ComponentDef {
        id: "oled_ssd1306",
        name: "OLED SSD1306 module",
        category: Category::Display,
        description: "0.96\" 128×64 or 0.91\" 128×32 I²C OLED breakout (SSD1306 controller, on-board charge pump and 10 kΩ pull-ups). The controller is emulated: init sequence, addressing modes, contrast, inversion, remap. Current draw follows the number of lit pixels.",
        prefix: "DS",
        params: || {
            vec![
                ParamSpec::choice("size", "Panel", &["0.96\" 128x64", "0.91\" 128x32"], "0.96\" 128x64"),
                ParamSpec::choice("address", "I2C address", &["0x3C", "0x3D"], "0x3C"),
                ParamSpec::choice("color", "Colour", &["White", "Blue", "Yellow/Blue"], "White"),
            ]
        },
        footprint: |p| {
            let small = p.s("size").starts_with("0.91");
            let (pw, pd) = if small { (38.0, 12.0) } else { (27.3, 27.8) };
            let (gw, gd) = if small { (30.0, 11.5) } else { (26.7, 19.3) };
            let (aw, ad) = if small { (22.4, 5.6) } else { (21.7, 10.9) };
            let lift = 2.5;
            let labels = ["GND", "VCC", "SCL", "SDA"];
            let mut pads = Vec::new();
            let mut body = Vec::new();
            let header_y = pd * 0.5 - 1.5;
            let header_x0 = if small { -pw * 0.5 + 2.0 } else { -3.81 };
            for (i, l) in labels.iter().enumerate() {
                let (x, y) = if small { (header_x0, 3.81 - i as f32 * 2.54) } else { (header_x0 + i as f32 * 2.54, header_y) };
                pads.push(Pad::tht((i + 1).to_string(), *l, x, y, 1.7, 1.0));
                body.push(Primitive::cuboid([x, y, lift * 0.5], [2.54, 2.54, lift], Material::BLACK_PLASTIC));
                body.push(square_post(x, y, -3.0, lift + 1.5));
            }
            let glass_off = if small { 2.5 } else { -2.0 };
            let (gx, gy) = if small { (glass_off, 0.0) } else { (0.0, glass_off) };
            body.push(Primitive::cuboid([0.0, 0.0, lift + 0.6], [pw, pd, 1.2], Material::Pcb([20, 40, 120])));
            body.push(Primitive::cuboid([gx, gy, lift + 1.2 + 0.7], [gw, gd, 1.4], Material::Plastic([12, 12, 14])));
            body.push(Primitive::cuboid([gx, gy + if small { 0.0 } else { 1.0 }, lift + 1.2 + 1.42], [aw, ad, 0.02], Material::Screen));
            Footprint { pads, body, courtyard: [pw, pd], is_module: true }
        },
        build: |p, ctx| {
            let (gnd, vcc, scl, sda) = (ctx.pin("1"), ctx.pin("2"), ctx.pin("3"), ctx.pin("4"));
            let n1 = ctx.name("R_SCL");
            let n2 = ctx.name("R_SDA");
            ctx.circuit.add_device(Resistor::new(n1, scl, vcc, 10e3));
            ctx.circuit.add_device(Resistor::new(n2, sda, vcc, 10e3));
            let name = ctx.name("");
            let mut load = SupplyLoad::new(name, vcc, gnd, 0.004);
            load.knee = 1.2;
            let id = ctx.circuit.add_device(load);
            let address = if p.s("address") == "0x3D" { 0x3D } else { 0x3C };
            let height = if p.s("size").starts_with("0.91") { 32 } else { 64 };
            ctx.bind(Binding::Oled { vcc, gnd, sda, scl, address, height, load: id });
            ctx.bind(Binding::Rating { device: id, what: RatingKind::Voltage, limit: 6.0 });
        },
        summary: |p| format!("{} @{}", p.s("size"), p.s("address")),
        interaction: Interaction::None,
        free_standing: false,
    },
    ComponentDef {
        id: "lcd1602_i2c",
        name: "LCD1602 + I²C backpack",
        category: Category::Display,
        description: "16×2 character LCD (HD44780 controller, blue backlight) with the usual PCF8574 I²C backpack soldered on the back: P0 RS, P1 RW, P2 E, P3 backlight, P4..P7 D4..D7, 4.7 kΩ pull-ups. Both chips are emulated: the firmware must toggle E over I²C and run the 4-bit init sequence like on the real module. An uninitialised panel shows the classic row of dark boxes. Lies on the desk; connect its 4 header pins with jumper wires.",
        prefix: "DS",
        params: || vec![ParamSpec::choice("address", "I2C address", &["0x27 (PCF8574T)", "0x3F (PCF8574AT)"], "0x27 (PCF8574T)")],
        footprint: |_| {
            let labels = ["GND", "VCC", "SDA", "SCL"];
            let mut pads = Vec::new();
            let mut body = vec![
                // Backpack under the left end, the LCD board resting on it.
                Primitive::cuboid([-27.0, 0.0, 1.6], [42.0, 19.0, 1.6], Material::Pcb([20, 20, 24])),
                Primitive::cuboid([-25.0, -2.0, 3.0], [10.0, 7.5, 1.6], Material::Epoxy).labeled("PCF8574T"),
                Primitive::cuboid([-14.0, 5.0, 3.5], [9.5, 9.5, 4.0], Material::Plastic([40, 90, 200])),
                Primitive::cuboid([-27.0, 7.0, 6.0], [40.6, 2.54, 8.0], Material::BLACK_PLASTIC),
                Primitive::cuboid([0.0, 0.0, 10.8], [80.0, 36.0, 1.6], Material::Pcb([20, 110, 45])),
                Primitive::cuboid([0.0, -1.0, 15.1], [71.2, 26.0, 7.0], Material::STEEL),
                Primitive::cuboid([0.0, -1.0, 18.62], [64.5, 16.0, 0.05], Material::Plastic([30, 60, 150])),
                Primitive::cuboid([0.0, -1.0, 18.66], [56.2, 11.5, 0.02], Material::Screen),
                // Header housing on the backpack's short edge, pins out to the left.
                Primitive::cuboid([-47.5, 0.0, 3.0], [2.54, 10.2, 2.54], Material::BLACK_PLASTIC),
            ];
            for (i, l) in labels.iter().enumerate() {
                let y = 3.81 - i as f32 * 2.54;
                pads.push(Pad::terminal((i + 1).to_string(), *l, -52.0, y, 3.0, 1.2));
                body.push(Primitive::cuboid([-50.0, y, 3.0], [8.0, 0.64, 0.64], Material::Gold));
            }
            Footprint { pads, body, courtyard: [80.0, 36.0], is_module: true }
        },
        build: |p, ctx| {
            let (gnd, vcc, sda, scl) = (ctx.pin("1"), ctx.pin("2"), ctx.pin("3"), ctx.pin("4"));
            let n1 = ctx.name("R_SCL");
            let n2 = ctx.name("R_SDA");
            ctx.circuit.add_device(Resistor::new(n1, scl, vcc, 4.7e3));
            ctx.circuit.add_device(Resistor::new(n2, sda, vcc, 4.7e3));
            let name = ctx.name("");
            let mut load = SupplyLoad::new(name, vcc, gnd, 0.0015);
            load.knee = 2.0;
            let id = ctx.circuit.add_device(load);
            let address = if p.s("address").starts_with("0x3F") { 0x3F } else { 0x27 };
            ctx.bind(Binding::Lcd { vcc, gnd, sda, scl, address, load: id });
            ctx.bind(Binding::Rating { device: id, what: RatingKind::Voltage, limit: 7.0 });
        },
        summary: |p| format!("16×2 @{}", &p.s("address")[..4]),
        interaction: Interaction::None,
        free_standing: true,
    }]
}

/// Panel colour for rendering.
pub fn oled_color(name: &str) -> [u8; 3] {
    match name {
        "Blue" => [80, 180, 255],
        "Yellow/Blue" => [255, 220, 60],
        _ => [235, 240, 255],
    }
}
