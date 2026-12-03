//! Built-in example benches. Each one is an ordinary [`Project`] built through the
//! public API, so they double as documentation of how to compose boards in code.

use cs_library::{Library, ParamValue};

use crate::model::{footprint_of, BoardKind, Id, PadRef, Project, SolderMask};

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
        Example { id: "rf_link", title: "433 MHz radio link (2 Nanos)", description: "Two Arduino Nanos on breadboards: one sends its pot and button through an FS1000A transmitter (UART 2400 baud, framed packets with checksum), the other receives them with an XY-MK-5V, shows them on an OLED, dims an LED and logs to Serial. The UART bits really travel over the pins and the radio link.", build: rf_link },
        Example { id: "breadboard_555", title: "555 flasher on a breadboard", description: "NE555 astable built on a half breadboard: the DIP straddles the centre channel, power from the rails. Same circuit as the soldered version.", build: breadboard_555 },
        Example { id: "esp32_breadboard", title: "ESP32 DevKit on two breadboards", description: "ESP32 DevKit V1 straddling two breadboards (inner rails removed), powered from its USB port (click it). Only the power path is simulated: Xtensa firmware does not run yet.", build: esp32_breadboard },
        Example { id: "quad_flight", title: "Flyable quadcopter", description: "250 mm X quad: ATmega328P flight controller (real firmware: PPM decoding, MPU-6050 over I²C, complementary filter, cascaded PID, 488 Hz ESC PWM), four 2204 motors on 5\" props, 3S LiPo. The airframe is a free Box3D rigid body pushed by the propellers. Press Fly, arm with Enter, climb with W.", build: quad_flight },
        Example { id: "gear_train", title: "Gear train (motor + spur gears)", description: "130 motor standing on a plywood base drives a two-stage spur gear train (12:36, then 12:48, 1:12 overall) with a beam glued to the output gear. The gears mesh by geometry and their inertia, reflected through the ratios, loads the motor: watch the spin-up current.", build: gear_train },
        Example { id: "prop_timer", title: "Toy prop timer (game \"bomb\")", description: "Countdown prop of the kind used in airsoft and escape-room games, made only of real, harmless parts: Arduino Nano on a 9 V battery, LCD1602 with I²C backpack, 4×3 membrane keypad and an active buzzer behind a 2N2222. Type a 4-7 digit code (click the keys, or select the keypad and type) and press # to arm; 40 s countdown with beeps that speed up; enter the code again and # to defuse. It only beeps and shows text.", build: prop_timer },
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
    bb_size: String,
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
        Self { p, lib, board: None, bb_size: "830".into() }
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

    /// Start a solderless breadboard; following `part` calls place on it. Returns the
    /// contact-strip part (its pads are the holes: "a1".."j63", "T+1", "B-7"...).
    pub fn breadboard(&mut self, size: &str, pos: [f32; 3]) -> Id {
        let id = self.p.add_breadboard(self.lib, size);
        self.p.board_mut(id).unwrap().position = pos;
        self.board = Some(id);
        self.bb_size = size.to_string();
        self.p.breadboard_contacts(id).unwrap().id
    }

    /// Board-local x of breadboard column `n` (1-based) on the current breadboard.
    pub fn col(&self, n: f32) -> f32 {
        let l = cs_library::parts::breadboard::layout(&self.bb_size);
        (n - 1.0 - (l.columns as f32 - 1.0) * 0.5) * cs_library::parts::breadboard::PITCH
    }

    /// Board-local y of breadboard row 'a'..'j'.
    pub fn row(&self, r: char) -> f32 {
        let l = cs_library::parts::breadboard::layout(&self.bb_size);
        cs_library::parts::breadboard::row_y_in(&l, (r as u8 - b'a') as usize)
    }

    /// Rail hole of the current breadboard nearest to column `col`.
    pub fn rail(&self, rail: &str, col: usize) -> String {
        cs_library::parts::breadboard::rail_hole(&self.bb_size, rail, col)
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

    /// Jumper wire with pads given by name (breadboard holes built at run time).
    pub fn jumper(&mut self, a: (Id, String), b: (Id, String), color: [u8; 3]) {
        self.wire((a.0, &a.1), (b.0, &b.1), color);
    }

    pub fn wire(&mut self, a: (Id, &str), b: (Id, &str), color: [u8; 3]) {
        let (pa, pb) = (self.pad(a.0, a.1), self.pad(b.0, b.1));
        self.p.add_wire(pa, pb, color);
    }

    /// Lay out the copper of every board for real (two layers, clearances, vias): the
    /// straight pad-to-pad traces added by `net` only describe the connections.
    pub fn finish(mut self) -> Project {
        let boards: Vec<Id> = self.p.boards.iter().filter(|b| !b.is_breadboard()).map(|b| b.id).collect();
        for b in boards {
            crate::router::autoroute(&mut self.p, self.lib, b, crate::router::RouteOptions::default());
        }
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
    let board = b.board("Digispark (ATtiny85)", [22.0, 28.0], at, SolderMask::Black);
    let usb = b.part("usb_micro", 0.0, 11.5, 180.0, &[]);
    let u = b.part("attiny85", 0.0, -1.0, 0.0, &[("package", choice("SOIC-8")), ("firmware", choice(firmware))]);
    let reg = b.part("regulator", -4.5, 5.6, 90.0, &[("part", choice("AMS1117-5.0"))]);
    let ds = b.part("diode", 5.5, 5.6, 90.0, &[("part", choice("1N5819")), ("package", choice("SMD"))]);
    let c1 = b.part("capacitor_ceramic", -6.0, 2.0, 0.0, &[("value", num(4.7e-6)), ("package", choice("0805"))]);
    let c2 = b.part("capacitor_ceramic", 4.0, 0.3, 0.0, &[("value", num(100e-9)), ("package", choice("0603"))]);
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
    let pwr = b.part("pin_header", 9.7, 3.0, 90.0, &[("pins", num(3.0)), ("labels", choice("5V,GND,VIN"))]);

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
    let usb = b.part("usb_micro", 19.6, 0.0, 90.0, &[]);
    let ds = b.part("diode", 14.5, -3.6, 0.0, &[("part", choice("1N5819")), ("package", choice("SMD"))]);
    let sw = b.part("push_button", 12.0, 2.0, 0.0, &[("size", choice("4x3 SMD"))]);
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
    let he = b.part("pin_header", 4.0, -3.0, 0.0, &[("pins", num(3.0)), ("labels", choice("GND,NC,ESC"))]);
    b.power_net(&[(h, "1"), (rv, "B")]);
    b.net(&[(h, "3"), (rv, "W")]);
    b.net(&[(h, "4"), (hs, "3")]);
    b.net(&[(h, "5"), (he, "3")]);
    b.power_net(&[(jb, "1"), (cin, "+"), (reg, "IN")]);
    b.power_net(&[(reg, "OUT"), (cout, "+"), (hs, "2")]);
    b.power_net(&[(jb, "2"), (h, "2"), (rv, "A"), (cin, "-"), (reg, "GND"), (cout, "-"), (hs, "1"), (he, "1")]);
    b.desk();
    let bat = b.part("battery", 95.0, 26.0, 90.0, &[("type", choice("LiPo 3S 2200mAh"))]);
    let servo = b.part("servo", -40.0, 100.0, 0.0, &[]);
    // A beam glued to the horn: the servo really has to swing it (mass and inertia).
    {
        let sp = b.p.part(servo).unwrap().clone();
        let fp = footprint_of(b.lib, &sp).unwrap();
        let horn = fp.body.iter().find(|q| q.tag == cs_library::Tag::Horn).unwrap();
        let (c, _) = crate::assembly::pivot_of(&b.p, b.lib, &sp).unwrap();
        let top = horn.center[2] + horn.size[2] * 0.5;
        let arm = b.part("shape_beam", c[0] + 20.0, c[1], 0.0, &[("holes", num(6.0)), ("material", choice("Aluminium"))]);
        let pa = b.p.part_mut(arm).unwrap();
        pa.placement.pos[2] = top;
        pa.attached_to = Some(servo);
    }
    let motor = b.part("drone_motor", 55.0, 115.0, 0.0, &[]);
    b.wire((bat, "+"), (jb, "1"), RED);
    b.wire((bat, "-"), (jb, "2"), BLACK);
    b.wire((hs, "1"), (servo, "1"), [110, 60, 30]);
    b.wire((hs, "2"), (servo, "2"), RED);
    b.wire((hs, "3"), (servo, "3"), ORANGE);
    // The ESC takes its power straight from the pack on 16 AWG leads (up to ~15 A),
    // and only the signal and its ground from the board.
    b.wire((bat, "+"), (motor, "1"), RED);
    b.wire((bat, "-"), (motor, "2"), BLACK);
    for w in b.p.wires.iter_mut().rev().take(2) {
        w.awg = 16;
    }
    b.wire((he, "1"), (motor, "4"), [120, 70, 35]);
    b.wire((he, "3"), (motor, "3"), ORANGE);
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

fn rf_link(lib: &Library) -> Project {
    let mut b = Bench::new(
        lib,
        "433 MHz radio link",
        "Left: transmitter Nano. Turn its pot (scroll) or hold its button; the values travel over the 433 MHz link to the receiver Nano on the right, which shows them on the OLED, dims the LED on D6 and lights the LED on D4. Open the serial monitor of U2 (the receiver) for the log. The receiver outputs noise when no carrier is present; the packet framing rejects it.",
    );
    // ---- Transmitter station.
    let (_, tj1, tj2) = nano_board(&mut b, [-75.0, -48.0, 3.0], "rf_tx.hex");
    let tbb = b.breadboard("400", [-75.0, 20.0, 0.0]);
    let (y_a, y_b) = (b.row('a'), b.row('b'));
    let tx = b.part("rf_tx_433", b.col(5.0), y_b, 0.0, &[]);
    let rv = b.part("potentiometer", b.col(13.0), y_a + 6.5, 0.0, &[("value", num(10e3)), ("position", num(30.0))]);
    let sw = b.part("push_button", b.col(19.0), 0.0, 90.0, &[]);
    let _ = (tx, rv, sw);
    b.desk();
    let h = |c: char, n: usize| format!("{c}{n}");
    b.jumper((tj2, "12".into()), (tbb, b.rail("T+", 1)), RED);
    b.jumper((tj2, "14".into()), (tbb, b.rail("T-", 1)), BLACK);
    b.jumper((tbb, b.rail("T+", 30)), (tbb, b.rail("B+", 30)), RED);
    b.jumper((tbb, b.rail("T-", 29)), (tbb, b.rail("B-", 29)), BLACK);
    // FS1000A: DATA col 4, VCC col 5, GND col 6.
    b.jumper((tbb, h('a', 5)), (tbb, b.rail("T+", 5)), RED);
    b.jumper((tbb, h('a', 6)), (tbb, b.rail("T-", 7)), BLACK);
    b.jumper((tj1, "1".into()), (tbb, h('a', 4)), YELLOW);
    // Pot: A col 12 -> GND, W col 13 -> A0, B col 14 -> 5 V.
    b.jumper((tbb, h('e', 12)), (tbb, b.rail("B-", 11)), BLACK);
    b.jumper((tbb, h('e', 14)), (tbb, b.rail("B+", 15)), RED);
    b.jumper((tbb, h('c', 13)), (tj2, "4".into()), ORANGE);
    // Button across the channel: col 20 -> D2 (INPUT_PULLUP), col 18 -> GND.
    b.jumper((tbb, h('a', 20)), (tj1, "5".into()), WHITE);
    b.jumper((tbb, h('j', 18)), (tbb, b.rail("B-", 18)), BLACK);

    // ---- Receiver station.
    let (_, rj1, rj2) = nano_board(&mut b, [75.0, -48.0, 3.0], "rf_rx.hex");
    let rbb = b.breadboard("400", [75.0, 20.0, 0.0]);
    let (y_b, y_d) = (b.row('b'), b.row('d'));
    let rx = b.part("rf_rx_433", b.col(4.5), y_b, 0.0, &[]);
    // OLED header in row j; the module overhangs the front edge with the glass upright.
    let oled = b.part("oled_ssd1306", b.col(21.5), b.row('j') - 12.4, 0.0, &[]);
    let r1 = b.part("resistor", b.col(12.0), y_d, 0.0, &[("value", num(220.0))]);
    let d1 = b.part("led", b.col(14.5), y_b, 0.0, &[("color", choice("Green"))]);
    let r2 = b.part("resistor", b.col(19.0), y_d, 0.0, &[("value", num(220.0))]);
    let d2 = b.part("led", b.col(21.5), y_b, 0.0, &[("color", choice("Red"))]);
    let _ = (rx, oled, r1, d1, r2, d2);
    b.desk();
    b.jumper((rj2, "12".into()), (rbb, b.rail("T+", 1)), RED);
    b.jumper((rj2, "14".into()), (rbb, b.rail("T-", 1)), BLACK);
    // Receiver: VCC col 3, DATA cols 4/5, GND col 6.
    b.jumper((rbb, h('a', 3)), (rbb, b.rail("T+", 3)), RED);
    b.jumper((rbb, h('a', 6)), (rbb, b.rail("T-", 7)), BLACK);
    b.jumper((rbb, h('e', 4)), (rj1, "2".into()), YELLOW);
    // LEDs: D6 -> R1 (cols 10..14) -> green LED (14/15); D4 -> R2 (17..21) -> red LED (21/22).
    b.jumper((rj1, "9".into()), (rbb, h('e', 10)), GREEN);
    b.jumper((rbb, h('a', 15)), (rbb, b.rail("T-", 15)), BLACK);
    b.jumper((rj1, "7".into()), (rbb, h('e', 17)), WHITE);
    b.jumper((rbb, h('a', 22)), (rbb, b.rail("T-", 22)), BLACK);
    // OLED (row j: GND 20, VCC 21, SCL 22, SDA 23), powered straight from the Nano.
    b.jumper((rbb, h('f', 20)), (rj2, "14".into()), BLACK);
    b.jumper((rbb, h('g', 21)), (rj2, "12".into()), RED);
    b.jumper((rbb, h('h', 22)), (rj2, "9".into()), YELLOW);
    b.jumper((rbb, h('i', 23)), (rj2, "8".into()), BLUE);
    b.finish()
}

fn breadboard_555(lib: &Library) -> Project {
    let mut b = Bench::new(lib, "555 flasher on a breadboard", "NE555 astable on a half breadboard, powered by a 9 V battery through the rails. Change R2 or C1 in the properties to change the rate.");
    let bb = b.breadboard("400", [0.0, 0.0, 0.0]);
    let h = |c: char, n: usize| format!("{c}{n}");
    // DIP-8 across the channel: pins 1-4 in row f (cols 10..13), 8-5 in row e.
    let u = b.part("timer555", b.col(11.5), 0.0, 0.0, &[]);
    let r1 = b.part("resistor", b.col(16.0), b.row('b'), 0.0, &[("value", num(1e3))]);
    let r2 = b.part("resistor", b.col(16.0), b.row('i'), 0.0, &[("value", num(47e3))]);
    let c1 = b.part("capacitor_electrolytic", b.col(6.5), b.row('i'), 0.0, &[("value", num(10e-6)), ("voltage", choice("16V"))]);
    let r3 = b.part("resistor", b.col(22.0), b.row('h'), 0.0, &[("value", num(470.0))]);
    let d1 = b.part("led", b.col(24.5), b.row('j'), 0.0, &[("color", choice("Yellow"))]);
    let _ = (u, r1, r2, c1, r3, d1);
    b.desk();
    let bat = b.part("battery", -70.0, 0.0, 90.0, &[("type", choice("9V PP3"))]);
    b.wire((bat, "+"), (bb, &b.rail("T+", 1)), RED);
    b.wire((bat, "-"), (bb, &b.rail("B-", 1)), BLACK);
    b.jumper((bb, b.rail("T-", 2)), (bb, b.rail("B-", 2)), BLACK);
    b.jumper((bb, b.rail("T+", 28)), (bb, b.rail("B+", 28)), RED);
    // Read the 555 pin columns from the footprint so the wiring follows the package.
    let pin_col = |b: &Bench, name: &str| -> (usize, bool) {
        let pr = b.p.part(u).unwrap();
        let fp = crate::model::footprint_of(b.lib, pr).unwrap();
        let p = fp.pads.iter().find(|p| p.label == name || p.name == name).unwrap();
        let x = pr.placement.pos[0] + p.pos[0];
        let l = cs_library::parts::breadboard::layout(&b.bb_size);
        let n = (x / 2.54 + (l.columns as f32 - 1.0) * 0.5).round() as usize + 1;
        (n, p.pos[1] + pr.placement.pos[1] > 0.0)
    };
    let top = |n: (usize, bool), r: char| -> String { format!("{}{}", if n.1 { r } else { (b'j' - (r as u8 - b'a')) as char }, n.0) };
    let (vcc, gnd, rst, out) = (pin_col(&b, "VCC"), pin_col(&b, "GND"), pin_col(&b, "RESET"), pin_col(&b, "OUT"));
    let (dis, thr, trg, ctl) = (pin_col(&b, "DISCH"), pin_col(&b, "THRES"), pin_col(&b, "TRIG"), pin_col(&b, "CTRL"));
    let _ = ctl;
    b.jumper((bb, top(vcc, 'a')), (bb, b.rail(if vcc.1 { "T+" } else { "B+" }, vcc.0)), RED);
    b.jumper((bb, top(rst, 'a')), (bb, b.rail(if rst.1 { "T+" } else { "B+" }, rst.0)), RED);
    b.jumper((bb, top(gnd, 'a')), (bb, b.rail(if gnd.1 { "T-" } else { "B-" }, gnd.0)), BLACK);
    // R1: 5 V (col 14 top) to DISCH; R2: DISCH to THRES/TRIG; C1 from THRES to GND.
    b.jumper((bb, h('a', 14)), (bb, b.rail("T+", 14)), RED);
    b.jumper((bb, h('c', 18)), (bb, top(dis, 'c')), ORANGE);
    b.jumper((bb, top(dis, 'd')), (bb, h('g', 14)), ORANGE);
    b.jumper((bb, h('g', 18)), (bb, top(thr, 'c')), BLUE);
    b.jumper((bb, top(thr, 'd')), (bb, top(trg, 'b')), BLUE);
    b.jumper((bb, h('g', 6)), (bb, top(trg, 'c')), BLUE);
    b.jumper((bb, h('h', 7)), (bb, b.rail("B-", 7)), BLACK);
    // OUT -> R3 (col 20..24) -> LED (24/25) -> GND.
    b.jumper((bb, top(out, 'b')), (bb, h('g', 20)), GREEN);
    b.jumper((bb, h('f', 25)), (bb, b.rail("B-", 25)), BLACK);
    b.finish()
}

fn esp32_breadboard(lib: &Library) -> Project {
    let mut b = Bench::new(lib, "ESP32 DevKit on two breadboards", "The DevKit is 25.4 mm wide, too wide for one breadboard, so it straddles two with the inner power rails peeled off: its pins sit in row j of the upper board and row a of the lower one, leaving four free holes beside every pin. Click the DevKit (or tick 'USB cable plugged') to power it from USB: the AMS1117 makes 3.3 V and the power LED lights. A 3.3 V rail feeds an LED through 330 Ω. Firmware is not executed yet.");
    // Upper board keeps its top rails, lower board its bottom rails. Their hole rows j
    // and a end up exactly 25.4 mm apart.
    let top = b.breadboard("830-T", [0.0, 31.57, 0.0]);
    let row_j = b.row('j');
    let esp = b.part("esp32_devkit", b.col(20.0), row_j - 12.7, 0.0, &[("plugged", flag(true))]);
    let bot = b.breadboard("830-B", [0.0, -31.57, 0.0]);
    let r = b.part("resistor", b.col(44.0), b.row('h'), 0.0, &[("value", num(330.0))]);
    let d = b.part("led", b.col(46.5), b.row('h'), 0.0, &[("color", choice("Blue"))]);
    let _ = (r, d, esp, top);
    // Lower header (row a of the lower board): 3V3 on column 13, GND on 14.
    let h = |c: char, n: usize| format!("{c}{n}");
    b.jumper((bot, h('d', 13)), (bot, b.rail("B+", 13)), RED);
    b.jumper((bot, h('d', 14)), (bot, b.rail("B-", 14)), BLACK);
    b.jumper((bot, b.rail("B+", 42)), (bot, h('j', 42)), RED);
    b.jumper((bot, h('j', 47)), (bot, b.rail("B-", 47)), BLACK);
    b.desk();
    b.finish()
}

fn gear_train(lib: &Library) -> Project {
    let mut b = Bench::new(lib, "Gear train (motor + spur gears)", "Module 1 spur gears: 12 teeth on the motor, 36 + 12 compound on the first axle, 48 on the output with a beam glued to it (1:12). Change a gear's teeth or move it: it only meshes at m·(z1+z2)/2.");
    b.desk();
    let base_h = 6.0;
    let base = b.part("shape_box", 20.0, 55.0, 0.0, &[("width", num(110.0)), ("depth", num(90.0)), ("height", num(base_h)), ("material", choice("Plywood"))]);
    let lift = |b: &mut Bench, id: Id, z: f32| b.p.part_mut(id).unwrap().placement.pos[2] = z;
    let glue = |b: &mut Bench, id: Id, to: Id| b.p.part_mut(id).unwrap().attached_to = Some(to);
    let m = b.part("dc_motor", 0.0, 40.0, 0.0, &[("mount", choice("Vertical (shaft up)")), ("shaft", choice("Bare (for a gear or wheel)"))]);
    lift(&mut b, m, base_h as f32);
    glue(&mut b, m, base);
    let gear = |b: &mut Bench, x: f32, y: f32, z: f32, teeth: f64, mat: &str| {
        let g = b.part("gear", x, y, 0.0, &[("module", choice("1.0")), ("teeth", num(teeth)), ("thickness", num(5.0)), ("material", choice(mat))]);
        b.p.part_mut(g).unwrap().placement.pos[2] = z;
        g
    };
    let z0 = base_h as f32 + 22.0;
    let g1 = gear(&mut b, 0.0, 40.0, z0, 12.0, "Brass");
    glue(&mut b, g1, m);
    // First axle: 36 teeth, with a 12-tooth pinion glued on top.
    let axle1 = b.part("shape_cylinder", 24.0, 40.0, 0.0, &[("diameter", num(3.0)), ("height", num(f64::from(z0 - base_h as f32) + 10.0)), ("material", choice("Steel"))]);
    lift(&mut b, axle1, base_h as f32);
    let g2 = gear(&mut b, 24.0, 40.0, z0, 36.0, "POM (white)");
    let g3 = gear(&mut b, 24.0, 40.0, z0 + 5.0, 12.0, "Nylon (black)");
    glue(&mut b, g3, g2);
    // Output axle: 48 teeth, 30 mm from the pinion.
    let axle2 = b.part("shape_cylinder", 24.0, 70.0, 0.0, &[("diameter", num(3.0)), ("height", num(f64::from(z0 - base_h as f32) + 10.0)), ("material", choice("Steel"))]);
    lift(&mut b, axle2, base_h as f32);
    let g4 = gear(&mut b, 24.0, 70.0, z0 + 5.0, 48.0, "POM (white)");
    let arm = b.part("shape_beam", 24.0 + 24.0, 70.0, 0.0, &[("holes", num(7.0)), ("material", choice("Aluminium"))]);
    lift(&mut b, arm, z0 + 10.0);
    glue(&mut b, arm, g4);
    let _ = (axle1, axle2);
    // 2 × AA straight onto the motor terminals.
    let bat = b.part("battery", -80.0, 40.0, 90.0, &[("type", choice("2xAA"))]);
    b.wire((bat, "+"), (m, "1"), RED);
    b.wire((bat, "-"), (m, "2"), BLACK);
    b.finish()
}

fn quad_flight(lib: &Library) -> Project {
    let mut b = Bench::new(
        lib,
        "Flyable quadcopter",
        "Press Fly (G) to take the RC transmitter: Enter arms (wait for the LED to stop blinking: gyro calibration), W / S throttle, arrows pitch and roll, A / D yaw, M toggles angle / acro mode. A gamepad works too. The flight controller runs real firmware on the ATmega328P; the MPU-6050 measures the Box3D rigid body.",
    );
    let legs = 34.0;
    let fc = b.board("Flight controller (airframe)", [64.0, 64.0], [0.0, 0.0, legs], SolderMask::Black);
    b.p.board_mut(fc).unwrap().kind = BoardKind::Airframe;
    b.p.board_mut(fc).unwrap().corner_radius = 4.0;
    b.part("quad_frame", 0.0, 0.0, 45.0, &[("legs", num(f64::from(legs)))]);
    // Motors on the arm ends, ESC leads pointing to the centre.
    let r = cs_library::parts::aero::WHEELBASE * 0.5 * std::f32::consts::FRAC_1_SQRT_2;
    let mut motors = Vec::new();
    for (x, y, spin) in [(r, r, "CCW"), (r, -r, "CW"), (-r, -r, "CCW"), (-r, r, "CW")] {
        let a = y.atan2(x).to_degrees();
        let m = b.part("quad_motor", x, y, a - 90.0, &[("spin", choice(spin))]);
        b.p.part_mut(m).unwrap().placement.pos[2] = -1.6;
        motors.push(m);
    }
    // LiPo strapped under the arms.
    let bat = b.part("battery", 0.0, 0.0, 0.0, &[("type", choice("LiPo 3S 2200mAh"))]);
    b.p.part_mut(bat).unwrap().placement.pos[2] = -32.5;
    // Flight controller electronics on the centre PCB.
    let u = b.part("atmega328p", 0.0, 13.0, 45.0, &[("package", choice("TQFP-32")), ("firmware", choice("quad_fc.hex"))]);
    let y = b.part("crystal", -14.0, 13.0, 90.0, &[("freq", choice("16MHz"))]);
    let cy1 = b.part("capacitor_ceramic", -10.0, 19.0, 90.0, &[("value", num(22e-12)), ("package", choice("0603")), ("dielectric", choice("C0G"))]);
    let cy2 = b.part("capacitor_ceramic", -10.0, 7.0, 90.0, &[("value", num(22e-12)), ("package", choice("0603")), ("dielectric", choice("C0G"))]);
    let c1 = b.part("capacitor_ceramic", 8.0, 21.0, 0.0, &[("value", num(100e-9)), ("package", choice("0603"))]);
    let rrst = b.part("resistor", 9.0, 5.0, 0.0, &[("value", num(10e3)), ("package", choice("0603"))]);
    let reg = b.part("regulator", 21.0, 15.0, 90.0, &[("part", choice("AMS1117-5.0"))]);
    let cin = b.part("capacitor_ceramic", 26.0, 6.0, 90.0, &[("value", num(10e-6)), ("package", choice("0805")), ("dielectric", choice("X5R"))]);
    let cout = b.part("capacitor_ceramic", 16.0, 6.0, 90.0, &[("value", num(10e-6)), ("package", choice("0805")), ("dielectric", choice("X5R"))]);
    let rl = b.part("resistor", -20.0, 24.0, 0.0, &[("value", num(1e3)), ("package", choice("0603"))]);
    let dl = b.part("led", -24.0, 20.0, 90.0, &[("color", choice("Green")), ("package", choice("0603"))]);
    let imu = b.part("mpu6050", 0.0, -14.0, 0.0, &[]);
    let rx = b.part("rc_receiver", 18.0, -14.0, 0.0, &[]);
    let pdb = b.part("screw_terminal", -24.0, -10.0, 90.0, &[]);
    let esc = b.part("pin_header", 0.0, 28.5, 0.0, &[("pins", num(4.0)), ("labels", choice("M1,M2,M3,M4"))]);
    // TQFP-32: 13 PB1/D9, 14 PB2/D10, 15 PB3/D11, 1 PD3/D3, 32 PD2/INT0, 27 SDA, 28 SCL,
    // 17 PB5/D13, 29 RESET, 4/6/18 VCC, 3/5/21 GND, 7/8 XTAL.
    b.net(&[(u, "13"), (esc, "1")]);
    b.net(&[(u, "14"), (esc, "2")]);
    b.net(&[(u, "15"), (esc, "3")]);
    b.net(&[(u, "1"), (esc, "4")]);
    b.net(&[(u, "32"), (rx, "PPM")]);
    b.net(&[(u, "27"), (imu, "SDA")]);
    b.net(&[(u, "28"), (imu, "SCL")]);
    b.net(&[(u, "17"), (rl, "1")]);
    b.net(&[(rl, "2"), (dl, "A")]);
    b.net(&[(u, "29"), (rrst, "2")]);
    b.net(&[(u, "7"), (y, "1"), (cy1, "1")]);
    b.net(&[(u, "8"), (y, "2"), (cy2, "1")]);
    b.power_net(&[(pdb, "1"), (cin, "1"), (reg, "IN")]);
    b.power_net(&[(reg, "2"), (cout, "1"), (u, "4"), (u, "6"), (u, "18"), (c1, "1"), (rrst, "1"), (imu, "VCC"), (rx, "VCC")]);
    b.power_net(&[(pdb, "2"), (cin, "2"), (reg, "GND"), (cout, "2"), (u, "3"), (u, "5"), (u, "21"), (c1, "2"), (cy1, "2"), (cy2, "2"), (dl, "K"), (imu, "GND"), (rx, "GND")]);
    // Soldered leads: battery to the power terminal, motors to the battery and ESC header.
    b.wire((bat, "+"), (pdb, "1"), RED);
    b.wire((bat, "-"), (pdb, "2"), BLACK);
    for (i, m) in motors.iter().enumerate() {
        b.wire((*m, "BAT+"), (bat, "+"), RED);
        b.wire((*m, "BAT-"), (bat, "-"), BLACK);
        b.wire((*m, "SIGNAL"), (esc, &(i + 1).to_string()), WHITE);
    }
    b.finish()
}

/// Toy game-prop countdown timer: Nano + LCD1602 (I²C) + 4×3 keypad + buzzer + LEDs.
fn prop_timer(lib: &Library) -> Project {
    let mut b = Bench::new(
        lib,
        "Toy prop timer",
        "Game prop (airsoft / escape room style) built from real parts. Type a 4-7 digit code on the keypad (click the keys, or select the keypad and type digits, Enter = #, Backspace = *) and press # to arm. The LCD counts down 40 s while the buzzer beeps faster and faster; type the code again and # to defuse, or wait for the end-of-round tone. * resets. It only shows text and beeps.",
    );
    let (_, j1, j2) = nano_board(&mut b, [-95.0, 30.0, 3.0], "bomb_prop.hex");
    let bb = b.breadboard("400", [10.0, 40.0, 0.0]);
    let h = |c: char, n: usize| format!("{c}{n}");
    // Buzzer straddles the channel at column 5: − in e5 (top half), + in f5.
    let mid = (b.row('e') + b.row('f')) * 0.5;
    let bz = b.part("buzzer", b.col(5.0), mid, 90.0, &[("voltage", choice("5V"))]);
    // 2N2222 (EBC, leads formed to 2.54 mm) turned round: C a5, B a6, E a7.
    let q = b.part("bjt", b.col(6.0), b.row('a'), 180.0, &[("part", choice("2N2222")), ("package", choice("TO-92 (2.54 mm formed leads)"))]);
    let rb = b.part("resistor", b.col(8.0), b.row('b'), 0.0, &[("value", num(1e3))]);
    // Red LED (D10) and green LED (D11), 220 Ω each.
    let rr = b.part("resistor", b.col(14.0), b.row('c'), 0.0, &[("value", num(220.0))]);
    let dr = b.part("led", b.col(16.5), b.row('a'), 0.0, &[("color", choice("Red"))]);
    let rg = b.part("resistor", b.col(22.0), b.row('c'), 0.0, &[("value", num(220.0))]);
    let dg = b.part("led", b.col(24.5), b.row('a'), 0.0, &[("color", choice("Green"))]);
    let _ = (bz, q, rb, rr, dr, rg, dg);
    b.desk();
    let bat = b.part("battery", -160.0, 30.0, 90.0, &[("type", choice("9V PP3"))]);
    let lcd = b.part("lcd1602_i2c", 20.0, -30.0, 0.0, &[]);
    let kp = b.part("keypad_4x3", -95.0, -135.0, 0.0, &[]);
    // 9 V into VIN (AMS1117 -> 5 V on the Nano).
    b.wire((bat, "+"), (j2, "15"), RED);
    b.wire((bat, "-"), (j1, "4"), BLACK);
    // Breadboard rails from the Nano's 5 V regulator.
    b.jumper((j2, "12".into()), (bb, b.rail("T+", 1)), RED);
    b.jumper((j2, "14".into()), (bb, b.rail("T-", 2)), BLACK);
    b.jumper((bb, b.rail("T+", 28)), (bb, b.rail("B+", 28)), RED);
    // Buzzer + from the bottom rail, emitter to ground, base resistor from D9.
    b.jumper((bb, h('j', 5)), (bb, b.rail("B+", 5)), RED);
    b.jumper((bb, h('b', 7)), (bb, b.rail("T-", 7)), BLACK);
    b.jumper((j1, "12".into()), (bb, h('d', 10)), ORANGE);
    // LEDs: D10 -> c12..c16 -> red LED a16/a17; D11 -> c20..c24 -> green LED a24/a25.
    b.jumper((j1, "13".into()), (bb, h('e', 12)), WHITE);
    b.jumper((bb, h('b', 17)), (bb, b.rail("T-", 17)), BLACK);
    b.jumper((j1, "14".into()), (bb, h('e', 20)), GREEN);
    b.jumper((bb, h('b', 25)), (bb, b.rail("T-", 25)), BLACK);
    // LCD backpack: GND, VCC from the rails; SDA A4, SCL A5.
    b.wire((lcd, "GND"), (bb, &b.rail("T-", 29)), BLACK);
    b.wire((lcd, "VCC"), (bb, &b.rail("T+", 30)), RED);
    b.wire((lcd, "SDA"), (j2, "8"), BLUE);
    b.wire((lcd, "SCL"), (j2, "9"), YELLOW);
    // Keypad ribbon: R1..R4 -> D2..D5, C1..C3 -> D6..D8.
    let colors = [YELLOW, ORANGE, RED, [140, 80, 40], GREEN, BLUE, [140, 60, 200]];
    for i in 0..7 {
        b.wire((kp, &(i + 1).to_string()), (j1, &(i + 5).to_string()), colors[i]);
    }
    b.finish()
}
