use cs_avr::McuKind;
use cs_engine::devices::*;

use crate::*;

/// (physical pin label, MCU pin index or special)
#[derive(Clone, Copy)]
enum PinFn {
    Io(u8, &'static str),
    Vcc,
    Gnd,
    Avcc,
    Aref,
}

const M328_DIP: [PinFn; 28] = [
    PinFn::Io(14, "PC6/RESET"),
    PinFn::Io(16, "PD0/RXD"),
    PinFn::Io(17, "PD1/TXD"),
    PinFn::Io(18, "PD2/INT0"),
    PinFn::Io(19, "PD3/INT1"),
    PinFn::Io(20, "PD4"),
    PinFn::Vcc,
    PinFn::Gnd,
    PinFn::Io(6, "PB6/XTAL1"),
    PinFn::Io(7, "PB7/XTAL2"),
    PinFn::Io(21, "PD5/OC0B"),
    PinFn::Io(22, "PD6/OC0A"),
    PinFn::Io(23, "PD7"),
    PinFn::Io(0, "PB0"),
    PinFn::Io(1, "PB1/OC1A"),
    PinFn::Io(2, "PB2/OC1B"),
    PinFn::Io(3, "PB3/MOSI"),
    PinFn::Io(4, "PB4/MISO"),
    PinFn::Io(5, "PB5/SCK"),
    PinFn::Avcc,
    PinFn::Aref,
    PinFn::Gnd,
    PinFn::Io(8, "PC0/ADC0"),
    PinFn::Io(9, "PC1/ADC1"),
    PinFn::Io(10, "PC2/ADC2"),
    PinFn::Io(11, "PC3/ADC3"),
    PinFn::Io(12, "PC4/SDA"),
    PinFn::Io(13, "PC5/SCL"),
];

const M328_TQFP: [PinFn; 32] = [
    PinFn::Io(19, "PD3/INT1"),
    PinFn::Io(20, "PD4"),
    PinFn::Gnd,
    PinFn::Vcc,
    PinFn::Gnd,
    PinFn::Vcc,
    PinFn::Io(6, "PB6/XTAL1"),
    PinFn::Io(7, "PB7/XTAL2"),
    PinFn::Io(21, "PD5/OC0B"),
    PinFn::Io(22, "PD6/OC0A"),
    PinFn::Io(23, "PD7"),
    PinFn::Io(0, "PB0"),
    PinFn::Io(1, "PB1/OC1A"),
    PinFn::Io(2, "PB2/OC1B"),
    PinFn::Io(3, "PB3/MOSI"),
    PinFn::Io(4, "PB4/MISO"),
    PinFn::Io(5, "PB5/SCK"),
    PinFn::Avcc,
    PinFn::Io(24, "ADC6"),
    PinFn::Aref,
    PinFn::Gnd,
    PinFn::Io(25, "ADC7"),
    PinFn::Io(8, "PC0/ADC0"),
    PinFn::Io(9, "PC1/ADC1"),
    PinFn::Io(10, "PC2/ADC2"),
    PinFn::Io(11, "PC3/ADC3"),
    PinFn::Io(12, "PC4/SDA"),
    PinFn::Io(13, "PC5/SCL"),
    PinFn::Io(14, "PC6/RESET"),
    PinFn::Io(16, "PD0/RXD"),
    PinFn::Io(17, "PD1/TXD"),
    PinFn::Io(18, "PD2/INT0"),
];

const T85: [PinFn; 8] = [
    PinFn::Io(5, "PB5/RESET"),
    PinFn::Io(3, "PB3/ADC3"),
    PinFn::Io(4, "PB4/ADC2"),
    PinFn::Gnd,
    PinFn::Io(0, "PB0/SDA"),
    PinFn::Io(1, "PB1/OC0B"),
    PinFn::Io(2, "PB2/SCL"),
    PinFn::Vcc,
];

fn label(f: &PinFn) -> &'static str {
    match f {
        PinFn::Io(_, l) => l,
        PinFn::Vcc => "VCC",
        PinFn::Gnd => "GND",
        PinFn::Avcc => "AVCC",
        PinFn::Aref => "AREF",
    }
}

fn table(kind: McuKind, package: &str) -> &'static [PinFn] {
    match (kind, package) {
        (McuKind::Atmega328p, "TQFP-32") => &M328_TQFP,
        (McuKind::Atmega328p, _) => &M328_DIP,
        (McuKind::Attiny85, _) => &T85,
    }
}

fn build_mcu(kind: McuKind, package: &str, ctx: &mut BuildCtx) {
    let t = table(kind, package);
    // Supply pins are bonded to the same die rails: tie duplicates with milliohm links.
    let mut vcc = None;
    let mut gnd = None;
    let mut pins = Vec::new();
    let mut nodes = Vec::new();
    for (i, f) in t.iter().enumerate() {
        let pad = (i + 1).to_string();
        if matches!(f, PinFn::Io(..) | PinFn::Aref) && ctx.is_floating(&pad) {
            // Unconnected I/O: nothing outside the chip sees it, keep it out of the matrix.
            continue;
        }
        let node = ctx.pin(&pad);
        match f {
            PinFn::Vcc | PinFn::Avcc => match vcc {
                None => vcc = Some(node),
                Some(v) => {
                    let n = ctx.name(&format!("vccbond{i}"));
                    let r = if matches!(f, PinFn::Avcc) { 5.0 } else { 0.05 };
                    ctx.circuit.add_device(Resistor::new(n, v, node, r));
                }
            },
            PinFn::Gnd => match gnd {
                None => gnd = Some(node),
                Some(g) => {
                    let n = ctx.name(&format!("gndbond{i}"));
                    ctx.circuit.add_device(Resistor::new(n, g, node, 0.05));
                }
            },
            PinFn::Aref => {
                // AREF has a 32 kΩ input to the internal reference mux.
                let n = ctx.name("aref");
                let g = gnd.unwrap_or(node);
                ctx.circuit.add_device(Resistor::new(n, node, g, 32e3));
            }
            PinFn::Io(p, _) => {
                pins.push(*p);
                nodes.push(node);
            }
        }
    }
    let (vcc, gnd) = (vcc.unwrap(), gnd.unwrap());
    let name = ctx.name("");
    let bank = ctx.circuit.add_device(DigitalIoBank::new(name, vcc, gnd, &nodes, IoElectrical::avr_5v()));
    // Absolute maximum ratings (ATmega328P / ATtiny85 datasheets): 6.0 V on VCC,
    // 40 mA per I/O pin.
    ctx.bind(Binding::Rating { device: bank, what: RatingKind::Voltage, limit: 6.0 });
    ctx.bind(Binding::Rating { device: bank, what: RatingKind::PinCurrent, limit: 0.040 });
    ctx.bind(Binding::Mcu { kind, bank, pins, vcc, gnd });
}

pub fn defs() -> Vec<ComponentDef> {
    vec![
        ComponentDef {
            id: "atmega328p",
            name: "ATmega328P",
            category: Category::Microcontroller,
            description: "8-bit AVR @ 16 MHz (Arduino Uno / Nano). Fully emulated: runs real .hex firmware (Arduino IDE: Sketch > Export compiled Binary). GPIO, timers/PWM, USART, ADC, TWI, EEPROM, interrupts.",
            prefix: "U",
            params: || {
                vec![
                    ParamSpec::choice("package", "Package", &["DIP-28", "TQFP-32"], "DIP-28"),
                    ParamSpec::choice("firmware", "Firmware (.hex)", &["(none)", "nano_blink.hex", "nano_oled_pot.hex", "nano_servo_esc.hex", "bomb_prop.hex"], "(none)"),
                ]
            },
            footprint: |p| {
                let t = table(McuKind::Atmega328p, p.s("package"));
                let labels: Vec<&str> = t.iter().map(label).collect();
                if p.s("package") == "TQFP-32" {
                    tqfp(&labels, 7.0, 0.8, "ATMEGA 328P")
                } else {
                    dip(&labels, "ATMEGA328P-PU")
                }
            },
            build: |p, ctx| build_mcu(McuKind::Atmega328p, p.s("package"), ctx),
            summary: |p| format!("{} · {}", p.s("package"), p.s("firmware")),
            interaction: Interaction::None,
            free_standing: false,
        },
        ComponentDef {
            id: "attiny85",
            name: "ATtiny85",
            category: Category::Microcontroller,
            description: "8-bit AVR (Digispark: 16.5 MHz). Emulated: GPIO, Timer0/1 PWM, ADC, EEPROM, interrupts. USI is not emulated yet (use software I2C).",
            prefix: "U",
            params: || {
                vec![
                    ParamSpec::choice("package", "Package", &["DIP-8", "SOIC-8"], "SOIC-8"),
                    ParamSpec::choice("firmware", "Firmware (.hex)", &["(none)", "digispark_oled.hex"], "(none)"),
                ]
            },
            footprint: |p| {
                let labels: Vec<&str> = T85.iter().map(label).collect();
                if p.s("package") == "DIP-8" {
                    dip(&labels, "ATTINY85-20PU")
                } else {
                    soic(&labels, "ATTINY85")
                }
            },
            build: |p, ctx| build_mcu(McuKind::Attiny85, p.s("package"), ctx),
            summary: |p| format!("{} · {}", p.s("package"), p.s("firmware")),
            interaction: Interaction::None,
            free_standing: false,
        },
        ComponentDef {
            id: "esp32_wroom",
            name: "ESP32-WROOM-32",
            category: Category::Microcontroller,
            description: "ESP32 module (18 × 25.5 mm). Electrical model of the 3.3 V supply (≈80 mA average with Wi-Fi). Xtensa firmware execution is planned, not implemented yet.",
            prefix: "U",
            params: || vec![ParamSpec::number("current", "Average supply current", "mA", 1.0, 500.0, 1.0, 80.0)],
            footprint: |_| {
                let labels = [
                    "GND", "3V3", "EN", "SENSOR_VP", "SENSOR_VN", "IO34", "IO35", "IO32", "IO33", "IO25", "IO26", "IO27", "IO14", "IO12", "GND", "IO13", "SD2", "SD3", "CMD", "CLK", "SD0", "SD1", "IO15", "IO2", "IO0", "IO4", "IO16", "IO17", "IO5", "IO18", "IO19", "NC", "IO21", "RXD0", "TXD0", "IO22", "IO23", "GND",
                ];
                let mut pads = Vec::new();
                for i in 0..14 {
                    let y = 8.0 - i as f32 * 1.27 - 4.0;
                    pads.push(Pad::smd((i + 1).to_string(), labels[i], -8.75, y, 1.8, 0.9));
                    pads.push(Pad::smd((38 - i).to_string(), labels[37 - i], 8.75, y, 1.8, 0.9));
                }
                for i in 0..10 {
                    let x = -5.715 + i as f32 * 1.27;
                    pads.push(Pad::smd((15 + i).to_string(), labels[14 + i], x, -12.6, 0.9, 1.8));
                }
                pads.sort_by_key(|p| p.name.parse::<u32>().unwrap_or(0));
                let body = vec![
                    Primitive::cuboid([0.0, 0.0, 0.4], [18.0, 25.5, 0.8], Material::Pcb([20, 20, 22])),
                    Primitive::cuboid([0.0, -3.0, 0.8 + 1.6], [15.8, 17.6, 3.2], Material::Metal { color: [190, 192, 196], roughness: 0.25 }).labeled("ESP32-WROOM-32"),
                    Primitive::cuboid([0.0, 9.0, 0.85], [16.0, 5.5, 0.1], Material::Copper),
                ];
                Footprint { pads, body, courtyard: [19.0, 26.0], is_module: true }
            },
            build: |p, ctx| {
                let (g, v) = (ctx.pin("1"), ctx.pin("2"));
                for extra in ["15", "38"] {
                    let n = ctx.pin(extra);
                    let name = ctx.name(&format!("gnd{extra}"));
                    ctx.circuit.add_device(Resistor::new(name, g, n, 0.05));
                }
                let name = ctx.name("");
                let mut load = SupplyLoad::new(name, v, g, p.f("current") * 1e-3);
                load.knee = 1.0;
                let id = ctx.circuit.add_device(load);
                ctx.bind(Binding::Rating { device: id, what: RatingKind::Voltage, limit: 3.6 });
            },
            summary: |p| format!("module, {:.0} mA (firmware not emulated)", p.f("current")),
            interaction: Interaction::None,
            free_standing: false,
        },
    ]
}
