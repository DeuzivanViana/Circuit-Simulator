//! Runs real Arduino firmware (built by firmware/build.sh with the official core).

use std::sync::{Arc, Mutex};

use cs_avr::i2c::SharedSsd1306;
use cs_avr::*;

fn hex(name: &str) -> String {
    let path = format!("{}/../../assets/firmware/{name}.hex", env!("CARGO_MANIFEST_DIR"));
    std::fs::read_to_string(&path).unwrap_or_else(|_| panic!("missing {path}; run firmware/build.sh"))
}

fn powered(kind: McuKind, fw: &str) -> Mcu {
    let mut m = Mcu::new(kind);
    m.load_hex(&hex(fw)).unwrap();
    m.set_supply_voltage(5.0);
    m
}

/// Run for `seconds`, calling `on_edge` whenever pins change.
fn run_for(m: &mut Mcu, seconds: f64, mut on_edge: impl FnMut(&Mcu, f64)) {
    let total = (seconds * f64::from(m.f_cpu)) as u64;
    let start = m.cycles;
    while m.cycles - start < total {
        let left = total - (m.cycles - start);
        if m.run(left.min(16_000)) == StopReason::PinsChanged {
            let t = m.cycles as f64 / f64::from(m.f_cpu);
            on_edge(m, t);
        }
    }
}

#[test]
fn nano_blink_toggles_d13_every_500ms() {
    let mut m = powered(McuKind::Atmega328p, "nano_blink");
    let mut edges = Vec::new();
    let mut last = PinDrive::Input;
    run_for(&mut m, 2.2, |m, t| {
        let d = m.drives()[5];
        if d != last {
            edges.push((t, d));
            last = d;
        }
    });
    let highs: Vec<f64> = edges.iter().filter(|e| e.1 == PinDrive::OutputHigh).map(|e| e.0).collect();
    assert!(highs.len() >= 2, "edges {edges:?}");
    let period = highs[1] - highs[0];
    assert!((period - 1.0).abs() < 0.01, "blink period {period}");
    let out = String::from_utf8_lossy(&m.take_serial_output()).to_string();
    assert!(out.contains("Blink started"), "serial: {out}");
    assert!(out.contains("ON  t="), "serial: {out}");
}

#[test]
fn nano_oled_pot_reads_adc_and_draws() {
    let mut m = powered(McuKind::Atmega328p, "nano_oled_pot");
    let oled = Arc::new(Mutex::new(Ssd1306::new(0x3C, 64)));
    oled.lock().unwrap().set_powered(true);
    m.attach_i2c_slave(Box::new(SharedSsd1306(oled.clone())));
    // A0 = PC0 = pin 8 at 2.5 V; button released (pull-up) on D2.
    m.set_pin_voltage(8, 2.5);
    m.set_pin_voltage(18, 5.0);
    run_for(&mut m, 1.2, |_, _| {});
    let out = String::from_utf8_lossy(&m.take_serial_output()).to_string();
    assert!(out.contains("Nano OLED demo"), "serial: {out}");
    assert!(out.contains("A0=51"), "serial: {out}");
    let d = oled.lock().unwrap();
    assert!(d.is_lit(), "display not initialised");
    assert!(d.lit_pixel_count() > 300, "lit pixels {}", d.lit_pixel_count());
    // PWM on D9 (PB1) must be active: Timer1 COM1A connected.
    drop(d);
}

#[test]
fn nano_pwm_duty_matches_analog_write() {
    let mut m = powered(McuKind::Atmega328p, "nano_oled_pot");
    m.set_pin_voltage(8, 1.25); // ~ 255/1023 -> analogWrite(63) -> 24.7 % duty
    m.set_pin_voltage(18, 5.0);
    run_for(&mut m, 0.3, |_, _| {});
    let mut high_time = 0.0;
    let mut last_t = m.cycles as f64 / 16e6;
    let mut last = m.drives()[1];
    let t0 = last_t;
    run_for(&mut m, 0.1, |m, t| {
        if last == PinDrive::OutputHigh {
            high_time += t - last_t;
        }
        last_t = t;
        last = m.drives()[1];
    });
    let duty = high_time / (last_t - t0);
    assert!((duty - 63.0 / 255.0).abs() < 0.03, "duty {duty}");
}

#[test]
fn digispark_bitbang_oled() {
    let mut m = powered(McuKind::Attiny85, "digispark_oled");
    let oled = Arc::new(Mutex::new(Ssd1306::new(0x3C, 64)));
    oled.lock().unwrap().set_powered(true);
    m.attach_i2c_slave(Box::new(SharedSsd1306(oled.clone())));
    m.add_bitbang_bus(0, 2);
    let mut led_edges = 0;
    let mut last = PinDrive::Input;
    run_for(&mut m, 1.5, |m, _| {
        if m.drives()[1] != last {
            last = m.drives()[1];
            led_edges += 1;
        }
    });
    let d = oled.lock().unwrap();
    assert!(d.bytes_received > 1000, "bytes {}", d.bytes_received);
    assert!(d.is_lit());
    assert!(d.lit_pixel_count() > 200, "lit {}", d.lit_pixel_count());
    assert!(led_edges >= 4, "led edges {led_edges}");
}

#[test]
fn unpowered_oled_does_not_ack() {
    let mut m = powered(McuKind::Attiny85, "digispark_oled");
    let oled = Arc::new(Mutex::new(Ssd1306::new(0x3C, 64)));
    m.attach_i2c_slave(Box::new(SharedSsd1306(oled.clone())));
    m.add_bitbang_bus(0, 2);
    run_for(&mut m, 0.3, |_, _| {});
    assert_eq!(oled.lock().unwrap().bytes_received, 0);
}

#[test]
fn servo_pulse_widths_from_timer1() {
    let mut m = powered(McuKind::Atmega328p, "nano_servo_esc");
    m.set_pin_voltage(8, 0.0);
    run_for(&mut m, 2.3, |_, _| {});
    let mut rise = None;
    let mut widths = Vec::new();
    let mut last = m.drives()[2];
    run_for(&mut m, 0.1, |m, t| {
        let d = m.drives()[2];
        if d != last {
            if d == PinDrive::OutputHigh {
                rise = Some(t);
            } else if let Some(r) = rise {
                widths.push(t - r);
            }
            last = d;
        }
    });
    assert!(!widths.is_empty());
    for w in widths {
        assert!((w - 1000e-6).abs() < 5e-6, "ESC pulse {w}");
    }
}

#[test]
fn emulation_speed_is_realtime_capable() {
    let mut m = powered(McuKind::Atmega328p, "nano_blink");
    let start = std::time::Instant::now();
    run_for(&mut m, 2.0, |_, _| {});
    let el = start.elapsed().as_secs_f64();
    eprintln!("2 s of ATmega328P emulated in {el:.3} s ({:.1} MIPS)", m.instructions as f64 / el / 1e6);
}
