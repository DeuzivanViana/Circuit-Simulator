//! Built-in example benches. Each one is an ordinary [`Project`] built through the
//! public API, so they double as documentation of how to compose boards in code.

use cs_library::{Library, ParamValue};

use crate::model::{footprint_of, Id, PadRef, Project, SolderMask};

/// Catalogue entry.
pub struct Example {
    pub id: &'static str,
    pub title: &'static str,
    pub description: &'static str,
    pub build: fn(&Library) -> Project,
}

pub fn all() -> Vec<Example> {
    vec![
        Example { id: "led_basics", title: "LED, button & dimmer", description: "Bench supply, push button switching a red LED and a potentiometer dimming a green one. Try the knob and the button.", build: led_basics },
        Example { id: "astable_555", title: "555 LED flasher", description: "NE555 astable at ~1.5 Hz from a 9 V battery. f = 1.44 / ((R1 + 2·R2)·C).", build: astable_555 },
        Example { id: "motor_driver", title: "MOSFET motor driver", description: "Logic-level MOSFET switching a 130 DC motor with a Schottky flyback diode. Rotor dynamics run in Box3D.", build: motor_driver },
        Example { id: "night_light", title: "LDR night light", description: "9 V → 7805 → 5 V, LDR divider into an LM393 comparator with a pot threshold. Lower the light level with the scroll wheel.", build: night_light },
        Example { id: "digispark_oled", title: "Digispark ATtiny85 + OLED", description: "Replica of the Digispark board (ATtiny85 @ 16.5 MHz, USB power path, LEDs) running real firmware: software I²C to an SSD1306 OLED, LED on P1.", build: digispark_oled },
        Example { id: "nano_oled_pot", title: "Arduino Nano + OLED + pot", description: "Replica of the Arduino Nano (ATmega328P TQFP-32, AMS1117, 16 MHz) running the official Arduino core. Pot on A0, PWM LED on D9, button on D2, OLED on A4/A5, Serial at 115200.", build: nano_oled_pot },
        Example { id: "nano_servo_esc", title: "Nano: servo + drone motor", description: "Nano generating servo and ESC pulses with Timer1. 3S LiPo powers a 2204 2300 KV motor with a 5045 prop; the pot sets angle and throttle. Mechanics in Box3D.", build: nano_servo_esc },
        Example { id: "nano_blink", title: "Arduino Nano blink", description: "The classic: D13 LED toggling every 500 ms, powered from USB, log on the serial monitor.", build: nano_blink },
    ]
}

pub fn by_id(id: &str) -> Option<Example> {
    all().into_iter().find(|e| e.id == id)
}

/// Small builder used by the examples.
pub struct Bench<'a> {
    pub p: Project,
    pub lib: &'a Library,
    board: Option<Id>,
}

pub fn num(v: f64) -> ParamValue {
    ParamValue::Number(v)
}
pub fn choice(s: &str) -> ParamValue {
    ParamValue::Choice(s.to_string())
}
pub fn flag(b: bool) -> ParamValue {
    ParamValue::Bool(b)
}

pub const RED: [u8; 3] = [200, 40, 40];
pub const BLACK: [u8; 3] = [30, 30, 30];
pub const YELLOW: [u8; 3] = [220, 190, 40];
pub const BLUE: [u8; 3] = [40, 90, 210];
pub const GREEN: [u8; 3] = [40, 160, 70];
pub const ORANGE: [u8; 3] = [230, 120, 30];
pub const WHITE: [u8; 3] = [225, 225, 225];

impl<'a> Bench<'a> {
    pub fn new(lib: &'a Library, name: &str, description: &str) -> Self {
        let mut p = Project::new(name);
        p.description = description.to_string();
        Self { p, lib, board: None }
    }

    /// Start a new board; following `part` calls place on it.
    pub fn board(&mut self, name: &str, size: [f32; 2], pos: [f32; 3], mask: SolderMask) -> Id {
        let id = self.p.add_board(name, size);
        let b = self.p.board_mut(id).unwrap();
        b.position = pos;
        b.mask = mask;
        b.holes = vec![];
        self.board = Some(id);
        id
    }

    /// Subsequent parts stand on the bench (world coordinates).
    pub fn desk(&mut self) {
        self.board = None;
    }

    pub fn part(&mut self, def: &str, x: f32, y: f32, rot: f32, params: &[(&str, ParamValue)]) -> Id {
        let id = self.p.add_part(self.lib, def, self.board, [x, y, 0.0], rot);
        for (k, v) in params {
            self.p.set_param(id, k, v.clone());
        }
        id
    }

    /// Pad of a part by label (first match) or by name.
    pub fn pad(&self, part: Id, key: &str) -> PadRef {
        let pr = self.p.part(part).expect("part");
        let fp = footprint_of(self.lib, pr).expect("footprint");
        if let Some(pad) = fp.pads.iter().find(|p| p.name == key) {
            return PadRef::new(part, pad.name.clone());
        }
        let pad = fp.pads.iter().find(|p| p.label == key || p.label.split(['/', ' ']).next() == Some(key)).unwrap_or_else(|| panic!("{}: no pad '{key}'", pr.refdes));
        PadRef::new(part, pad.name.clone())
    }

    /// Copper track on the current board.
    pub fn track(&mut self, a: (Id, &str), b: (Id, &str)) {
        self.track_w(a, b, 0.3);
    }

    pub fn track_w(&mut self, a: (Id, &str), b: (Id, &str), width: f32) {
        let board = self.board.expect("track outside a board");
        let (pa, pb) = (self.pad(a.0, a.1), self.pad(b.0, b.1));
        // Manhattan route with one bend.
        let wa = self.p.pad_world(self.lib, &pa).unwrap();
        let wb = self.p.pad_world(self.lib, &pb).unwrap();
        let bd = self.p.board(board).unwrap();
        let (la, lb) = (bd.to_local(wa), bd.to_local(wb));
        let bend = if (la[0] - lb[0]).abs() > (la[1] - lb[1]).abs() { [lb[0], la[1]] } else { [la[0], lb[1]] };
        self.p.add_trace(board, pa, pb, width);
        self.p.traces.last_mut().unwrap().points = vec![bend];
    }

    /// Chain of tracks joining several pads into one net.
    pub fn net(&mut self, pads: &[(Id, &str)]) {
        for w in pads.windows(2) {
            self.track(w[0], w[1]);
        }
    }

    pub fn power_net(&mut self, pads: &[(Id, &str)]) {
        for w in pads.windows(2) {
            self.track_w(w[0], w[1], 0.6);
        }
    }

    pub fn wire(&mut self, a: (Id, &str), b: (Id, &str), color: [u8; 3]) {
        let (pa, pb) = (self.pad(a.0, a.1), self.pad(b.0, b.1));
        self.p.add_wire(pa, pb, color);
    }

    pub fn finish(self) -> Project {
        self.p
    }
}

fn led_basics(lib: &Library) -> Project {
    let mut b = Bench::new(lib, "LED, button & dimmer", "Press the button (hold left mouse) to light the red LED. Scroll over the potentiometer to dim the green LED.");
    b.desk();
    let psu = b.part("bench_supply", -40.0, 130.0, 0.0, &[("voltage", num(5.0)), ("current", num(0.2))]);
    b.board("LED board", [50.0, 36.0], [0.0, 0.0, 3.0], SolderMask::Black);
    let j = b.part("screw_terminal", -18.0, 0.0, 90.0, &[]);
    let sw = b.part("push_button", -6.0, 8.0, 0.0, &[]);
    let r1 = b.part("resistor", 6.0, 8.0, 0.0, &[("value", num(220.0))]);
    let d1 = b.part("led", 17.0, 8.0, 0.0, &[("color", choice("Red"))]);
    let rv = b.part("potentiometer", -4.0, -7.0, 0.0, &[("value", num(1e3)), ("position", num(40.0))]);
    let r2 = b.part("resistor", 8.0, -10.0, 0.0, &[("value", num(220.0))]);
    let d2 = b.part("led", 17.0, -10.0, 0.0, &[("color", choice("Green"))]);
    // J1.1 = +5 V, J1.2 = GND
    b.power_net(&[(j, "1"), (sw, "1"), (rv, "B")]);
    b.net(&[(sw, "3"), (r1, "1")]);
    b.net(&[(r1, "2"), (d1, "A")]);
    b.net(&[(rv, "W"), (r2, "1")]);
    b.net(&[(r2, "2"), (d2, "A")]);
    b.power_net(&[(j, "2"), (d2, "K"), (d1, "K")]);
    b.wire((psu, "+"), (j, "1"), RED);
    b.wire((psu, "-"), (j, "2"), BLACK);
    b.finish()
}

fn astable_555(lib: &Library) -> Project {
    let mut b = Bench::new(lib, "555 LED flasher", "NE555 in astable mode. Change R2 or C1 in the properties panel to change the rate.");
    b.desk();
    let bat = b.part("battery", -55.0, 0.0, 90.0, &[("type", choice("9V PP3"))]);
    b.board("555 board", [46.0, 34.0], [0.0, 0.0, 3.0], SolderMask::Blue);
    let j = b.part("screw_terminal", -18.0, 0.0, 90.0, &[]);
    let u = b.part("timer555", 0.0, 0.0, 0.0, &[]);
    let r1 = b.part("resistor", -2.0, 11.0, 0.0, &[("value", num(1e3))]);
    let r2 = b.part("resistor", -2.0, -11.0, 0.0, &[("value", num(47e3))]);
    let c1 = b.part("capacitor_electrolytic", 12.0, -10.0, 0.0, &[("value", num(10e-6)), ("voltage", choice("16V"))]);
    let c2 = b.part("capacitor_ceramic", 10.0, 8.0, 90.0, &[("value", num(10e-9)), ("package", choice("Disc 5mm"))]);
    let r3 = b.part("resistor", 12.0, 2.0, 90.0, &[("value", num(470.0))]);
    let d1 = b.part("led", 18.0, 10.0, 0.0, &[("color", choice("Yellow"))]);
    b.power_net(&[(j, "1"), (u, "VCC"), (u, "RESET"), (r1, "1")]);
    b.net(&[(r1, "2"), (u, "DISCH"), (r2, "1")]);
    b.net(&[(r2, "2"), (u, "THRES"), (u, "TRIG"), (c1, "+")]);
    b.net(&[(u, "CTRL"), (c2, "1")]);
    b.net(&[(u, "OUT"), (r3, "1")]);
    b.net(&[(r3, "2"), (d1, "A")]);
    b.power_net(&[(j, "2"), (u, "GND"), (c1, "-"), (c2, "2"), (d1, "K")]);
    b.wire((bat, "+"), (j, "1"), RED);
    b.wire((bat, "-"), (j, "2"), BLACK);
    b.finish()
}

fn motor_driver(lib: &Library) -> Project {
    let mut b = Bench::new(lib, "MOSFET motor driver", "Click the slide switch to drive the gate. Watch the motor current and rpm in the inspector.");
    b.desk();
    let psu = b.part("bench_supply", -40.0, 130.0, 0.0, &[("voltage", num(6.0)), ("current", num(1.5))]);
    let m = b.part("dc_motor", 60.0, 0.0, 90.0, &[]);
    b.board("Driver board", [44.0, 32.0], [0.0, 0.0, 3.0], SolderMask::Red);
    let j = b.part("screw_terminal", -17.0, 0.0, 90.0, &[]);
    let jm = b.part("screw_terminal", 17.0, 0.0, 90.0, &[]);
    let sw = b.part("slide_switch", -6.0, 9.0, 0.0, &[]);
    let rg = b.part("resistor", -2.0, -2.0, 0.0, &[("value", num(100.0))]);
    let rpd = b.part("resistor", -4.0, -10.0, 0.0, &[("value", num(10e3))]);
    let q = b.part("mosfet", 8.0, -4.0, 0.0, &[("part", choice("IRLZ44N"))]);
    let d = b.part("diode", 8.0, 9.0, 0.0, &[("part", choice("1N5819"))]);
    // Switch: COM to gate resistor, A to GND (off), B to +V (on).
    b.power_net(&[(j, "1"), (sw, "B"), (d, "K"), (jm, "1")]);
    b.net(&[(sw, "COM"), (rg, "1")]);
    b.net(&[(rg, "2"), (q, "G"), (rpd, "1")]);
    b.power_net(&[(q, "D"), (d, "A"), (jm, "2")]);
    b.power_net(&[(j, "2"), (sw, "A"), (rpd, "2"), (q, "S")]);
    b.wire((psu, "+"), (j, "1"), RED);
    b.wire((psu, "-"), (j, "2"), BLACK);
    b.wire((jm, "1"), (m, "+"), RED);
    b.wire((jm, "2"), (m, "-"), BLACK);
    b.finish()
}

fn night_light(lib: &Library) -> Project {
    let mut b = Bench::new(lib, "LDR night light", "The LED turns on when the light level falls below the threshold set by the pot. Scroll over the LDR to change the lux.");
    b.desk();
    let bat = b.part("battery", -60.0, 0.0, 90.0, &[("type", choice("9V PP3"))]);
    b.board("Night light", [56.0, 38.0], [0.0, 0.0, 3.0], SolderMask::Green);
    let j = b.part("screw_terminal", -23.0, 0.0, 90.0, &[]);
    let reg = b.part("regulator", -12.0, 10.0, 0.0, &[("part", choice("7805"))]);
    let cin = b.part("capacitor_ceramic", -14.0, -2.0, 0.0, &[("value", num(330e-9)), ("package", choice("Disc 5mm"))]);
    let cout = b.part("capacitor_ceramic", -4.0, -2.0, 0.0, &[("value", num(100e-9)), ("package", choice("Disc 5mm"))]);
    let ldr = b.part("ldr", 4.0, 12.0, 0.0, &[("lux", num(300.0))]);
    let r1 = b.part("resistor", 4.0, 4.0, 0.0, &[("value", num(10e3))]);
    let rv = b.part("potentiometer", -6.0, -12.0, 0.0, &[("value", num(10e3)), ("package", choice("3362 trimmer")), ("position", num(35.0))]);
    let u = b.part("comparator", 12.0, -6.0, 0.0, &[]);
    let rp = b.part("resistor", 22.0, 6.0, 90.0, &[("value", num(1e3))]);
    let rl = b.part("resistor", 22.0, -10.0, 90.0, &[("value", num(330.0))]);
    let d = b.part("led", 22.0, 14.0, 0.0, &[("color", choice("White"))]);
    // 5 V rail: LDR top, pot, comparator V+, pull-up; LDR/R1 divider -> IN-; pot -> IN+.
    b.power_net(&[(j, "1"), (cin, "1"), (reg, "IN")]);
    b.power_net(&[(reg, "OUT"), (cout, "1"), (ldr, "1"), (rv, "A"), (u, "V+"), (rp, "1"), (d, "A")]);
    b.net(&[(ldr, "2"), (r1, "1"), (u, "INA+")]);
    b.net(&[(rv, "W"), (u, "INA-")]);
    // Open-collector output sinks the LED current when the light is low (IN+ < IN-).
    b.net(&[(d, "K"), (rl, "1")]);
    b.net(&[(rl, "2"), (u, "OUTA"), (rp, "2")]);
    b.power_net(&[(j, "2"), (cin, "2"), (reg, "GND"), (cout, "2"), (r1, "2"), (rv, "B"), (u, "V-")]);
    b.wire((bat, "+"), (j, "1"), RED);
    b.wire((bat, "-"), (j, "2"), BLACK);
    b.finish()
}

/// Digispark-style ATtiny85 board. Returns (board, header P0..P5, power header 5V/GND/VIN, USB).
pub fn digispark_board(b: &mut Bench, at: [f32; 3], firmware: &str) -> (Id, Id, Id, Id) {
    let board = b.board("Digispark (ATtiny85)", [19.0, 26.0], at, SolderMask::Black);
    let usb = b.part("usb_micro", 0.0, 10.5, 180.0, &[]);
    let u = b.part("attiny85", 0.0, -1.0, 0.0, &[("package", choice("SOIC-8")), ("firmware", choice(firmware))]);
    let reg = b.part("regulator", -5.0, 5.0, 90.0, &[("part", choice("AMS1117-5.0"))]);
    let ds = b.part("diode", 5.0, 6.0, 90.0, &[("part", choice("1N5819")), ("package", choice("SMD"))]);
    let c1 = b.part("capacitor_ceramic", -2.5, 2.8, 0.0, &[("value", num(4.7e-6)), ("package", choice("0805"))]);
    let c2 = b.part("capacitor_ceramic", 4.0, 2.2, 0.0, &[("value", num(100e-9)), ("package", choice("0603"))]);
    let rpwr = b.part("resistor", 6.5, -1.5, 90.0, &[("value", num(1e3)), ("package", choice("0603"))]);
    let dpwr = b.part("led", 6.5, -5.0, 90.0, &[("color", choice("Red")), ("package", choice("0603"))]);
    let rled = b.part("resistor", -6.5, -1.5, 90.0, &[("value", num(1e3)), ("package", choice("0603"))]);
    let dled = b.part("led", -6.5, -5.0, 90.0, &[("color", choice("Red")), ("package", choice("0603"))]);
    let r_dm = b.part("resistor", 3.5, -5.5, 0.0, &[("value", num(1.5e3)), ("package", choice("0603"))]);
    let r_d3 = b.part("resistor", -2.0, -5.5, 0.0, &[("value", num(68.0)), ("package", choice("0603"))]);
    let r_d4 = b.part("resistor", 0.5, -7.5, 0.0, &[("value", num(68.0)), ("package", choice("0603"))]);
    let z3 = b.part("diode", -3.0, -7.8, 0.0, &[("part", choice("Zener 3V3")), ("package", choice("SMD"))]);
    let z4 = b.part("diode", 4.0, -8.0, 0.0, &[("part", choice("Zener 3V3")), ("package", choice("SMD"))]);
    let hdr = b.part("pin_header", 0.0, -11.5, 0.0, &[("pins", num(6.0)), ("labels", choice("P0,P1,P2,P3,P4,P5"))]);
    let pwr = b.part("pin_header", -8.2, 4.0, 90.0, &[("pins", num(3.0)), ("labels", choice("5V,GND,VIN"))]);

    // USB VBUS -> Schottky -> 5V; VIN -> regulator -> 5V.
    b.net(&[(usb, "VBUS"), (ds, "A")]);
    b.power_net(&[(ds, "K"), (reg, "2"), (c1, "1"), (u, "VCC"), (c2, "1"), (pwr, "1"), (rpwr, "1"), (r_dm, "1")]);
    b.power_net(&[(pwr, "3"), (reg, "IN")]);
    b.power_net(&[(usb, "GND"), (reg, "GND"), (c1, "2"), (u, "GND"), (c2, "2"), (pwr, "2"), (dpwr, "K"), (dled, "K"), (z3, "A"), (z4, "A")]);
    b.net(&[(rpwr, "2"), (dpwr, "A")]);
    // ATtiny85: PB0..PB5 to header P0..P5. LED on P1, USB D- on P3, D+ on P4.
    b.net(&[(u, "5"), (hdr, "1")]);
    b.net(&[(u, "6"), (hdr, "2"), (rled, "1")]);
    b.net(&[(rled, "2"), (dled, "A")]);
    b.net(&[(u, "7"), (hdr, "3")]);
    b.net(&[(u, "2"), (hdr, "4"), (r_d3, "1"), (r_dm, "2")]);
    b.net(&[(r_d3, "2"), (z3, "K"), (usb, "D-")]);
    b.net(&[(u, "3"), (hdr, "5"), (r_d4, "1")]);
    b.net(&[(r_d4, "2"), (z4, "K"), (usb, "D+")]);
    b.net(&[(u, "1"), (hdr, "6")]);
    (board, hdr, pwr, usb)
}

fn digispark_oled(lib: &Library) -> Project {
    let mut b = Bench::new(lib, "Digispark ATtiny85 + OLED", "The ATtiny85 has no hardware I²C on these pins: the firmware bit-bangs I²C on P0 (SDA) and P2 (SCL). Unplug the USB cable (click the connector) to cut the power.");
    let (_, hdr, pwr, _) = digispark_board(&mut b, [0.0, 0.0, 3.0], "digispark_oled.hex");
    b.desk();
    let oled = b.part("oled_ssd1306", 45.0, 0.0, 0.0, &[]);
    b.wire((pwr, "2"), (oled, "GND"), BLACK);
    b.wire((pwr, "1"), (oled, "VCC"), RED);
    b.wire((hdr, "3"), (oled, "SCL"), YELLOW);
    b.wire((hdr, "1"), (oled, "SDA"), BLUE);
    b.finish()
}

/// Arduino Nano style board. Returns (board, J1 = D1..D12 side, J2 = D13..VIN side).
pub fn nano_board(b: &mut Bench, at: [f32; 3], firmware: &str) -> (Id, Id, Id) {
    let board = b.board("Arduino Nano (ATmega328P)", [43.2, 18.0], at, SolderMask::Blue);
    let j1 = b.part("pin_header", 0.0, -7.62, 0.0, &[("pins", num(15.0)), ("labels", choice("D1/TX,D0/RX,RST,GND,D2,D3,D4,D5,D6,D7,D8,D9,D10,D11,D12"))]);
    let j2 = b.part("pin_header", 0.0, 7.62, 180.0, &[("pins", num(15.0)), ("labels", choice("D13,3V3,AREF,A0,A1,A2,A3,A4,A5,A6,A7,5V,RST,GND,VIN"))]);
    let u = b.part("atmega328p", 1.0, 0.0, 45.0, &[("package", choice("TQFP-32")), ("firmware", choice(firmware))]);
    let usb = b.part("usb_micro", 19.6, 0.0, -90.0, &[]);
    let ds = b.part("diode", 14.5, -3.6, 0.0, &[("part", choice("1N5819")), ("package", choice("SMD"))]);
    let sw = b.part("push_button", 12.0, 2.0, 0.0, &[]);
    let y = b.part("crystal", -9.5, 0.0, 90.0, &[("freq", choice("16MHz"))]);
    let cy1 = b.part("capacitor_ceramic", -6.5, 4.2, 90.0, &[("value", num(22e-12)), ("package", choice("0603")), ("dielectric", choice("C0G"))]);
    let cy2 = b.part("capacitor_ceramic", -6.5, -4.2, 90.0, &[("value", num(22e-12)), ("package", choice("0603")), ("dielectric", choice("C0G"))]);
    let reg = b.part("regulator", -16.5, 0.0, 90.0, &[("part", choice("AMS1117-5.0"))]);
    let cin = b.part("capacitor_ceramic", -13.0, -4.5, 0.0, &[("value", num(10e-6)), ("package", choice("0805")), ("dielectric", choice("X5R"))]);
    let cout = b.part("capacitor_ceramic", -13.0, 4.5, 0.0, &[("value", num(10e-6)), ("package", choice("0805")), ("dielectric", choice("X5R"))]);
    let c1 = b.part("capacitor_ceramic", 6.8, -4.6, 0.0, &[("value", num(100e-9)), ("package", choice("0603"))]);
    let c2 = b.part("capacitor_ceramic", -4.5, -5.4, 0.0, &[("value", num(100e-9)), ("package", choice("0603"))]);
    let rrst = b.part("resistor", 8.0, 5.3, 0.0, &[("value", num(10e3)), ("package", choice("0603"))]);
    let rl = b.part("resistor", 17.0, 4.6, 0.0, &[("value", num(1e3)), ("package", choice("0603"))]);
    let dl = b.part("led", 17.0, 2.9, 0.0, &[("color", choice("Yellow")), ("package", choice("0603"))]);
    let rp = b.part("resistor", 8.5, -5.8, 0.0, &[("value", num(1e3)), ("package", choice("0603"))]);
    let dp = b.part("led", 11.5, -5.8, 0.0, &[("color", choice("Blue")), ("package", choice("0603"))]);

    // TQFP-32 pin map: 1 PD3, 2 PD4, 3/5/21 GND, 4/6 VCC, 7/8 XTAL, 9 PD5, 10 PD6, 11 PD7,
    // 12 PB0, 13 PB1, 14 PB2, 15 PB3, 16 PB4, 17 PB5, 18 AVCC, 19 ADC6, 20 AREF, 22 ADC7,
    // 23..28 PC0..PC5, 29 RESET, 30 PD0, 31 PD1, 32 PD2.
    let j1_map = [("1", "31"), ("2", "30"), ("5", "32"), ("6", "1"), ("7", "2"), ("8", "9"), ("9", "10"), ("10", "11"), ("11", "12"), ("12", "13"), ("13", "14"), ("14", "15"), ("15", "16")];
    for (h, m) in j1_map {
        b.net(&[(j1, h), (u, m)]);
    }
    let j2_map = [("1", "17"), ("3", "20"), ("4", "23"), ("5", "24"), ("6", "25"), ("7", "26"), ("8", "27"), ("9", "28"), ("10", "19"), ("11", "22")];
    for (h, m) in j2_map {
        b.net(&[(j2, h), (u, m)]);
    }
    // Power: USB VBUS -> Schottky -> +5V; VIN -> AMS1117 -> +5V.
    b.net(&[(usb, "VBUS"), (ds, "A")]);
    b.power_net(&[(ds, "K"), (j2, "12"), (reg, "2"), (cout, "1"), (u, "4"), (u, "6"), (u, "18"), (c1, "1"), (c2, "1"), (rrst, "1"), (rp, "1")]);
    b.power_net(&[(j2, "15"), (reg, "IN"), (cin, "1")]);
    b.power_net(&[(usb, "GND"), (j1, "4"), (j2, "14"), (reg, "GND"), (cin, "2"), (cout, "2"), (u, "3"), (u, "5"), (u, "21"), (c1, "2"), (c2, "2"), (cy1, "2"), (cy2, "2"), (sw, "3"), (dl, "K"), (dp, "K")]);
    // Reset: 10k pull-up, button to GND, both header RST pins.
    b.net(&[(u, "29"), (rrst, "2"), (sw, "1"), (j1, "3"), (j2, "13")]);
    // Crystal.
    b.net(&[(u, "7"), (y, "1"), (cy1, "1")]);
    b.net(&[(u, "8"), (y, "2"), (cy2, "1")]);
    // "L" LED on D13 and power LED.
    b.net(&[(u, "17"), (rl, "1")]);
    b.net(&[(rl, "2"), (dl, "A")]);
    b.net(&[(rp, "2"), (dp, "A")]);
    (board, j1, j2)
}

fn nano_oled_pot(lib: &Library) -> Project {
    let mut b = Bench::new(lib, "Arduino Nano + OLED + pot", "Turn the pot (scroll) to change the reading on the OLED and the LED brightness; hold the button to invert the display. Open the serial monitor to see the log.");
    let (_, j1, j2) = nano_board(&mut b, [0.0, 0.0, 3.0], "nano_oled_pot.hex");
    // Peripheral board with its own header, connected by jumper wires.
    b.board("I/O board", [60.0, 40.0], [0.0, 45.0, 3.0], SolderMask::Black);
    let h = b.part("pin_header", -22.0, 0.0, 90.0, &[("pins", num(7.0)), ("labels", choice("5V,GND,A0,D9,D2,SDA,SCL"))]);
    let rv = b.part("potentiometer", -10.0, -10.0, 0.0, &[("value", num(10e3)), ("position", num(50.0))]);
    let r = b.part("resistor", -8.0, 4.0, 0.0, &[("value", num(330.0))]);
    let d = b.part("led", 2.0, 4.0, 0.0, &[("color", choice("Green"))]);
    let sw = b.part("push_button", 4.0, -12.0, 0.0, &[]);
    let oled = b.part("oled_ssd1306", 16.0, 2.0, 0.0, &[]);
    b.power_net(&[(h, "1"), (rv, "A"), (oled, "VCC")]);
    b.power_net(&[(h, "2"), (rv, "B"), (d, "K"), (sw, "3"), (oled, "GND")]);
    b.net(&[(h, "3"), (rv, "W")]);
    b.net(&[(h, "4"), (r, "1")]);
    b.net(&[(r, "2"), (d, "A")]);
    b.net(&[(h, "5"), (sw, "1")]);
    b.net(&[(h, "6"), (oled, "SDA")]);
    b.net(&[(h, "7"), (oled, "SCL")]);
    b.desk();
    b.wire((j2, "12"), (h, "1"), RED);
    b.wire((j2, "14"), (h, "2"), BLACK);
    b.wire((j2, "4"), (h, "3"), ORANGE);
    b.wire((j1, "12"), (h, "4"), GREEN);
    b.wire((j1, "5"), (h, "5"), WHITE);
    b.wire((j2, "8"), (h, "6"), BLUE);
    b.wire((j2, "9"), (h, "7"), YELLOW);
    b.finish()
}

fn nano_servo_esc(lib: &Library) -> Project {
    let mut b = Bench::new(lib, "Nano: servo + drone motor", "Wait for the ESC to arm (2 s), then scroll over the pot: the servo follows and the drone motor throttles up. Thrust and rpm are in the inspector.");
    let (_, j1, j2) = nano_board(&mut b, [0.0, 0.0, 3.0], "nano_servo_esc.hex");
    b.board("Servo / ESC board", [56.0, 36.0], [0.0, 42.0, 3.0], SolderMask::Green);
    let h = b.part("pin_header", -24.0, 0.0, 90.0, &[("pins", num(5.0)), ("labels", choice("5V,GND,A0,D9,D10"))]);
    let rv = b.part("potentiometer", -12.0, -8.0, 0.0, &[("value", num(10e3)), ("position", num(0.0))]);
    let jb = b.part("screw_terminal", 22.0, -8.0, 90.0, &[]);
    let reg = b.part("regulator", 8.0, 8.0, 0.0, &[("part", choice("7805"))]);
    let cin = b.part("capacitor_electrolytic", -2.0, 8.0, 0.0, &[("value", num(100e-6)), ("voltage", choice("25V"))]);
    let cout = b.part("capacitor_electrolytic", 18.0, 10.0, 0.0, &[("value", num(220e-6)), ("voltage", choice("16V"))]);
    let hs = b.part("pin_header", 4.0, -10.0, 0.0, &[("pins", num(3.0)), ("labels", choice("GND,SERVO+,SIG"))]);
    let he = b.part("pin_header", 4.0, -3.0, 0.0, &[("pins", num(3.0)), ("labels", choice("BAT+,BAT-,ESC"))]);
    b.power_net(&[(h, "1"), (rv, "B")]);
    b.net(&[(h, "3"), (rv, "W")]);
    b.net(&[(h, "4"), (hs, "3")]);
    b.net(&[(h, "5"), (he, "3")]);
    b.power_net(&[(jb, "1"), (cin, "+"), (reg, "IN"), (he, "1")]);
    b.power_net(&[(reg, "OUT"), (cout, "+"), (hs, "2")]);
    b.power_net(&[(jb, "2"), (h, "2"), (rv, "A"), (cin, "-"), (reg, "GND"), (cout, "-"), (hs, "1"), (he, "2")]);
    b.desk();
    let bat = b.part("battery", 80.0, 42.0, 90.0, &[("type", choice("LiPo 3S 2200mAh"))]);
    let servo = b.part("servo", 30.0, 95.0, 0.0, &[]);
    let motor = b.part("drone_motor", -40.0, 100.0, 0.0, &[]);
    b.wire((bat, "+"), (jb, "1"), RED);
    b.wire((bat, "-"), (jb, "2"), BLACK);
    b.wire((hs, "1"), (servo, "1"), [110, 60, 30]);
    b.wire((hs, "2"), (servo, "2"), RED);
    b.wire((hs, "3"), (servo, "3"), ORANGE);
    b.wire((he, "1"), (motor, "BAT+"), RED);
    b.wire((he, "2"), (motor, "BAT-"), BLACK);
    b.wire((he, "3"), (motor, "SIGNAL"), WHITE);
    b.wire((j2, "12"), (h, "1"), RED);
    b.wire((j2, "14"), (h, "2"), BLACK);
    b.wire((j2, "4"), (h, "3"), ORANGE);
    b.wire((j1, "12"), (h, "4"), YELLOW);
    b.wire((j1, "13"), (h, "5"), WHITE);
    b.finish()
}

fn nano_blink(lib: &Library) -> Project {
    let mut b = Bench::new(lib, "Arduino Nano blink", "Blink with Serial output at 9600 baud.");
    nano_board(&mut b, [0.0, 0.0, 3.0], "nano_blink.hex");
    b.finish()
}
