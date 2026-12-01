//! Accuracy tests against closed-form solutions and datasheet values.

use cs_engine::devices::*;
use cs_engine::*;

fn close(a: f64, b: f64, rel: f64) -> bool {
    (a - b).abs() <= rel * b.abs().max(1e-12)
}

#[test]
fn voltage_divider_dc() {
    let mut c = Circuit::new();
    let vin = c.node("in");
    let mid = c.node("mid");
    c.add_device(VoltageSource::dc("V1", vin, GROUND, 12.0));
    c.add_device(Resistor::new("R1", vin, mid, 10e3));
    c.add_device(Resistor::new("R2", mid, GROUND, 4.7e3));
    let mut sim = Simulator::new(c, SimulatorOptions::default());
    sim.dc_operating_point().unwrap();
    let expected = 12.0 * 4.7 / 14.7;
    assert!(close(sim.voltage(mid), expected, 1e-6), "{}", sim.voltage(mid));
}

#[test]
fn rc_charging_matches_exponential() {
    let mut c = Circuit::new();
    let vin = c.node("in");
    let out = c.node("out");
    c.add_device(VoltageSource::dc("V1", vin, GROUND, 5.0));
    c.add_device(Resistor::new("R1", vin, out, 1e3));
    c.add_device(Capacitor::new("C1", out, GROUND, 1e-6));
    let mut sim = Simulator::new(c, SimulatorOptions::default());
    let tau = 1e-3;
    sim.run_until(tau, 1e-6, |_| {}).unwrap();
    let expected = 5.0 * (1.0 - (-1.0f64).exp());
    assert!(close(sim.voltage(out), expected, 2e-3), "{} vs {}", sim.voltage(out), expected);
    sim.run_until(5.0 * tau, 1e-5, |_| {}).unwrap();
    assert!(close(sim.voltage(out), 5.0 * (1.0 - (-5.0f64).exp()), 2e-3));
}

#[test]
fn rl_current_rise() {
    let mut c = Circuit::new();
    let vin = c.node("in");
    let mid = c.node("mid");
    c.add_device(VoltageSource::dc("V1", vin, GROUND, 10.0));
    c.add_device(Resistor::new("R1", vin, mid, 100.0));
    let l = c.add_device(Inductor::new("L1", mid, GROUND, 10e-3));
    let mut sim = Simulator::new(c, SimulatorOptions::default());
    let tau = 10e-3 / 100.0;
    sim.run_until(tau, tau / 200.0, |_| {}).unwrap();
    let i = sim.device::<Inductor>(l).unwrap().current();
    let expected = 0.1 * (1.0 - (-1.0f64).exp());
    assert!(close(i, expected, 2e-3), "{i} vs {expected}");
}

#[test]
fn rlc_resonance_frequency() {
    // Series RLC ringing: check the period of the damped oscillation.
    let mut c = Circuit::new();
    let a = c.node("a");
    let b = c.node("b");
    let out = c.node("out");
    c.add_device(VoltageSource::new("V1", a, GROUND, sources::Waveform::Pulse { v1: 0.0, v2: 1.0, delay: 0.0, rise: 1e-9, fall: 1e-9, width: 1.0, period: 0.0 }));
    c.add_device(Resistor::new("R1", a, b, 1.0));
    c.add_device(Inductor::new("L1", b, out, 1e-3));
    c.add_device(Capacitor::new("C1", out, GROUND, 1e-6));
    let mut sim = Simulator::new(c, SimulatorOptions::default());
    let mut crossings = Vec::new();
    let mut last = 0.0;
    sim.run_until(2e-3, 1e-7, |s| {
        let v = s.voltage(out) - 1.0;
        if last < 0.0 && v >= 0.0 {
            crossings.push(s.time());
        }
        last = v;
    })
    .unwrap();
    assert!(crossings.len() >= 3);
    let period = crossings[2] - crossings[1];
    let f0 = 1.0 / (2.0 * std::f64::consts::PI * (1e-3f64 * 1e-6).sqrt());
    assert!(close(1.0 / period, f0, 0.01), "{} vs {}", 1.0 / period, f0);
}

#[test]
fn diode_follows_shockley() {
    let mut c = Circuit::new();
    let a = c.node("a");
    c.add_device(CurrentSource::new("I1", GROUND, a, sources::Waveform::Dc(1e-3)));
    let model = DiodeModel { is: 1e-14, n: 1.0, ..Default::default() };
    c.add_device(Diode::new("D1", a, GROUND, model));
    let mut sim = Simulator::new(c, SimulatorOptions::default());
    sim.dc_operating_point().unwrap();
    let vt = thermal_voltage(NOMINAL_TEMP_K);
    let expected = vt * (1e-3f64 / 1e-14 + 1.0).ln();
    assert!(close(sim.voltage(a), expected, 1e-4), "{} vs {}", sim.voltage(a), expected);
}

#[test]
fn red_led_with_220_ohm_at_5v() {
    let mut c = Circuit::new();
    let vcc = c.node("vcc");
    let a = c.node("a");
    c.add_device(VoltageSource::dc("V1", vcc, GROUND, 5.0));
    c.add_device(Resistor::new("R1", vcc, a, 220.0));
    let d = c.add_device(Diode::new("D1", a, GROUND, DiodeModel::led(2.0, 0.02, 1.9, 10.0)));
    let mut sim = Simulator::new(c, SimulatorOptions::default());
    sim.dc_operating_point().unwrap();
    let i = sim.report(d).terminal_currents[0];
    // Datasheet style hand calculation: (5 - ~1.9) / 220 ≈ 14 mA.
    assert!(i > 0.012 && i < 0.0145, "LED current {i}");
    assert!(sim.voltage(a) > 1.8 && sim.voltage(a) < 2.0);
}

#[test]
fn zener_regulates() {
    let mut c = Circuit::new();
    let vin = c.node("in");
    let k = c.node("k");
    c.add_device(VoltageSource::dc("V1", vin, GROUND, 12.0));
    c.add_device(Resistor::new("R1", vin, k, 470.0));
    c.add_device(Diode::new("Z1", GROUND, k, DiodeModel::zener(5.1)));
    let mut sim = Simulator::new(c, SimulatorOptions::default());
    sim.dc_operating_point().unwrap();
    let v = sim.voltage(k);
    assert!(v > 5.1 && v < 5.25, "zener voltage {v}");
}

#[test]
fn npn_switch_saturates() {
    let mut c = Circuit::new();
    let vcc = c.node("vcc");
    let base_in = c.node("bin");
    let b = c.node("b");
    let col = c.node("c");
    c.add_device(VoltageSource::dc("V1", vcc, GROUND, 5.0));
    c.add_device(VoltageSource::dc("V2", base_in, GROUND, 5.0));
    c.add_device(Resistor::new("RB", base_in, b, 1e3));
    c.add_device(Resistor::new("RC", vcc, col, 100.0));
    c.add_device(Bjt::new("Q1", col, b, GROUND, BjtModel::npn_2n2222()));
    let mut sim = Simulator::new(c, SimulatorOptions::default());
    sim.dc_operating_point().unwrap();
    assert!(sim.voltage(col) < 0.25, "Vce(sat) = {}", sim.voltage(col));
    assert!(sim.voltage(b) > 0.6 && sim.voltage(b) < 0.9, "Vbe = {}", sim.voltage(b));
}

#[test]
fn npn_active_region_gain() {
    // Common emitter with small base current: Ic ≈ β·Ib.
    let mut c = Circuit::new();
    let vcc = c.node("vcc");
    let b = c.node("b");
    let col = c.node("c");
    c.add_device(VoltageSource::dc("V1", vcc, GROUND, 10.0));
    c.add_device(CurrentSource::new("IB", GROUND, b, sources::Waveform::Dc(10e-6)));
    c.add_device(Resistor::new("RC", vcc, col, 1e3));
    let q = c.add_device(Bjt::new("Q1", col, b, GROUND, BjtModel::npn_bc547()));
    let mut sim = Simulator::new(c, SimulatorOptions::default());
    sim.dc_operating_point().unwrap();
    let r = sim.report(q);
    let beta = r.terminal_currents[0] / r.terminal_currents[1];
    assert!(beta > 250.0 && beta < 500.0, "beta {beta}");
}

#[test]
fn pnp_high_side_switch() {
    let mut c = Circuit::new();
    let vcc = c.node("vcc");
    let b = c.node("b");
    let col = c.node("c");
    c.add_device(VoltageSource::dc("V1", vcc, GROUND, 5.0));
    c.add_device(Resistor::new("RB", b, GROUND, 4.7e3));
    c.add_device(Resistor::new("RL", col, GROUND, 220.0));
    c.add_device(Bjt::new("Q1", col, b, vcc, BjtModel::pnp_2n3906()));
    let mut sim = Simulator::new(c, SimulatorOptions::default());
    sim.dc_operating_point().unwrap();
    assert!(sim.voltage(col) > 4.6, "Vout = {}", sim.voltage(col));
}

#[test]
fn nmos_low_side_switch() {
    let mut c = Circuit::new();
    let vcc = c.node("vcc");
    let g = c.node("g");
    let d = c.node("d");
    c.add_device(VoltageSource::dc("V1", vcc, GROUND, 12.0));
    c.add_device(VoltageSource::dc("VG", g, GROUND, 5.0));
    c.add_device(Resistor::new("RL", vcc, d, 12.0));
    c.add_device(Mosfet::new("M1", d, g, GROUND, MosfetModel::n_irlz44n()));
    let mut sim = Simulator::new(c, SimulatorOptions::default());
    sim.dc_operating_point().unwrap();
    // ~1 A through 22 mΩ.
    assert!(sim.voltage(d) < 0.05, "Vds = {}", sim.voltage(d));
}

#[test]
fn pmos_and_reverse_mode_converge() {
    let mut c = Circuit::new();
    let vcc = c.node("vcc");
    let d = c.node("d");
    c.add_device(VoltageSource::dc("V1", vcc, GROUND, 5.0));
    c.add_device(Resistor::new("RL", d, GROUND, 100.0));
    c.add_device(Mosfet::new("M1", d, GROUND, vcc, MosfetModel::p_ao3401()));
    let mut sim = Simulator::new(c, SimulatorOptions::default());
    sim.dc_operating_point().unwrap();
    assert!(sim.voltage(d) > 4.9);
}

#[test]
fn opamp_non_inverting_gain() {
    let mut c = Circuit::new();
    let vcc = c.node("vcc");
    let vee = c.node("vee");
    let inp = c.node("inp");
    let inn = c.node("inn");
    let out = c.node("out");
    c.add_device(VoltageSource::dc("VP", vcc, GROUND, 15.0));
    c.add_device(VoltageSource::dc("VN", vee, GROUND, -15.0));
    c.add_device(VoltageSource::dc("VIN", inp, GROUND, 0.5));
    c.add_device(Resistor::new("RF", out, inn, 9e3));
    c.add_device(Resistor::new("RG", inn, GROUND, 1e3));
    c.add_device(OpAmp::new("U1", inp, inn, out, vcc, vee, OpAmpModel::tl072()));
    let mut sim = Simulator::new(c, SimulatorOptions::default());
    sim.dc_operating_point().unwrap();
    assert!(close(sim.voltage(out), 5.0, 0.01), "out = {}", sim.voltage(out));
}

#[test]
fn opamp_saturates_at_rails_single_supply() {
    let mut c = Circuit::new();
    let vcc = c.node("vcc");
    let inp = c.node("inp");
    let out = c.node("out");
    c.add_device(VoltageSource::dc("VP", vcc, GROUND, 5.0));
    c.add_device(VoltageSource::dc("VIN", inp, GROUND, 1.0));
    c.add_device(Resistor::new("RL", out, GROUND, 10e3));
    c.add_device(OpAmp::new("U1", inp, GROUND, out, vcc, GROUND, OpAmpModel::lm358()));
    let mut sim = Simulator::new(c, SimulatorOptions::default());
    sim.dc_operating_point().unwrap();
    let v = sim.voltage(out);
    assert!(v > 3.3 && v < 3.6, "LM358 high swing {v}");
}

#[test]
fn regulator_7805_regulates_and_drops_out() {
    for (vin, expect_min, expect_max) in [(9.0, 4.95, 5.05), (6.0, 3.8, 4.1)] {
        let mut c = Circuit::new();
        let i = c.node("in");
        let o = c.node("out");
        c.add_device(VoltageSource::dc("V1", i, GROUND, vin));
        c.add_device(LinearRegulator::new("U1", i, GROUND, o, RegulatorModel::lm7805()));
        c.add_device(Resistor::new("RL", o, GROUND, 50.0));
        let mut sim = Simulator::new(c, SimulatorOptions::default());
        sim.dc_operating_point().unwrap();
        let v = sim.voltage(o);
        assert!(v > expect_min && v < expect_max, "Vin {vin}: Vout {v}");
    }
}

#[test]
fn lm317_adjustable() {
    let mut c = Circuit::new();
    let i = c.node("in");
    let o = c.node("out");
    let adj = c.node("adj");
    c.add_device(VoltageSource::dc("V1", i, GROUND, 12.0));
    c.add_device(LinearRegulator::new("U1", i, adj, o, RegulatorModel::lm317()));
    c.add_device(Resistor::new("R1", o, adj, 240.0));
    c.add_device(Resistor::new("R2", adj, GROUND, 720.0));
    let mut sim = Simulator::new(c, SimulatorOptions::default());
    sim.dc_operating_point().unwrap();
    let expected = 1.25 * (1.0 + 720.0 / 240.0) + 50e-6 * 720.0;
    assert!(close(sim.voltage(o), expected, 0.01), "{} vs {}", sim.voltage(o), expected);
}

#[test]
fn ne555_astable_frequency() {
    // f = 1.44 / ((R1 + 2 R2) C)
    let (r1, r2, cap) = (1e3, 10e3, 1e-6);
    let mut c = Circuit::new();
    let vcc = c.node("vcc");
    let dis = c.node("dis");
    let thr = c.node("thr");
    let out = c.node("out");
    let ctrl = c.node("ctrl");
    c.add_device(VoltageSource::dc("V1", vcc, GROUND, 9.0));
    c.add_device(Resistor::new("R1", vcc, dis, r1));
    c.add_device(Resistor::new("R2", dis, thr, r2));
    c.add_device(Capacitor::new("C1", thr, GROUND, cap));
    c.add_device(Capacitor::new("C2", ctrl, GROUND, 10e-9));
    c.add_device(Resistor::new("RL", out, GROUND, 1e3));
    c.add_device(Timer555::new("U1", [GROUND, thr, out, vcc, ctrl, thr, dis, vcc], false));
    let mut sim = Simulator::new(c, SimulatorOptions::default());
    let mut rises = Vec::new();
    let mut last = 0.0;
    sim.run_until(0.2, 2e-6, |s| {
        let v = s.voltage(out);
        if last < 3.0 && v >= 3.0 {
            rises.push(s.time());
        }
        last = v;
    })
    .unwrap();
    assert!(rises.len() > 5, "rises {}", rises.len());
    let n = rises.len();
    let f = (n - 3) as f64 / (rises[n - 1] - rises[2]);
    let expected = 1.44 / ((r1 + 2.0 * r2) * cap);
    assert!(close(f, expected, 0.03), "f = {f} expected {expected}");
}

#[test]
fn bench_supply_current_limit() {
    let mut c = Circuit::new();
    let p = c.node("p");
    let s = c.add_device(BenchSupply::new("PSU", p, GROUND, 12.0, 0.1));
    c.add_device(Resistor::new("RL", p, GROUND, 10.0));
    let mut sim = Simulator::new(c, SimulatorOptions::default());
    sim.dc_operating_point().unwrap();
    assert!(close(sim.voltage(p), 1.0, 0.01), "V = {}", sim.voltage(p));
    assert!(sim.device::<BenchSupply>(s).unwrap().in_current_limit());
}

#[test]
fn dc_motor_reaches_no_load_speed() {
    let mut c = Circuit::new();
    let p = c.node("p");
    c.add_device(VoltageSource::dc("V1", p, GROUND, 3.0));
    let m = c.add_device(DcMotor::new("M1", p, GROUND, DcMotorModel::motor_130()));
    let mut sim = Simulator::new(c, SimulatorOptions::default());
    sim.run_until(0.5, 20e-6, |_| {}).unwrap();
    let motor = sim.device::<DcMotor>(m).unwrap();
    // No-load: k·ω ≈ V - R·I0, roughly 9000 rpm for a 130 motor at 3 V.
    assert!(motor.rpm() > 7500.0 && motor.rpm() < 10000.0, "rpm {}", motor.rpm());
    assert!(motor.current() > 0.05 && motor.current() < 0.4, "I {}", motor.current());
}

#[test]
fn servo_follows_pulse_width() {
    let mut c = Circuit::new();
    let vcc = c.node("vcc");
    let sig = c.node("sig");
    c.add_device(VoltageSource::dc("V1", vcc, GROUND, 5.0));
    // 1.472 ms pulses at 50 Hz => ~90°; use 2.4 ms => 180°.
    c.add_device(VoltageSource::new("VS", sig, GROUND, sources::Waveform::Pulse { v1: 0.0, v2: 5.0, delay: 1e-3, rise: 1e-6, fall: 1e-6, width: 2.4e-3, period: 20e-3 }));
    let s = c.add_device(Servo::sg90("S1", sig, vcc, GROUND));
    let mut sim = Simulator::new(c, SimulatorOptions::default());
    sim.run_until(0.5, 50e-6, |_| {}).unwrap();
    let angle = sim.device::<Servo>(s).unwrap().angle_deg;
    assert!(angle > 175.0, "angle {angle}");
}

#[test]
fn esc_spins_up_drone_motor() {
    let mut c = Circuit::new();
    let bat = c.node("bat");
    let sig = c.node("sig");
    c.add_device(VoltageSource::dc("BAT", bat, GROUND, 11.1).with_internal_resistance(0.02));
    // Arm with 1.0 ms pulses, then full throttle at t = 0.1 s.
    c.add_device(VoltageSource::new("VS", sig, GROUND, sources::Waveform::Pwl(vec![(0.0, 0.0)])));
    let e = c.add_device(EscMotor::new("ESC", bat, GROUND, sig, Some(BldcModel::quad_2204_2300kv_5045())));
    let vs = cs_engine::DeviceId(1);
    let mut sim = Simulator::new(c, SimulatorOptions::default());
    let period = 2.5e-3; // 400 Hz
    let mut t = 0.0;
    while t < 1.5 {
        let width = if t < 0.2 { 1.0e-3 } else { 2.0e-3 };
        sim.device_mut::<VoltageSource>(vs).unwrap().waveform = sources::Waveform::Dc(5.0);
        sim.run_until(t + width, 50e-6, |_| {}).unwrap();
        sim.device_mut::<VoltageSource>(vs).unwrap().waveform = sources::Waveform::Dc(0.0);
        sim.run_until(t + period, 100e-6, |_| {}).unwrap();
        t += period;
    }
    let esc = sim.device::<EscMotor>(e).unwrap();
    assert!(esc.armed);
    let thrust_g = esc.thrust() / 9.81 * 1000.0;
    assert!(esc.rpm() > 18000.0 && esc.rpm() < 25000.0, "rpm {}", esc.rpm());
    assert!(thrust_g > 450.0 && thrust_g < 900.0, "thrust {thrust_g} g");
}

#[test]
fn mcu_pin_bank_drives_led() {
    let mut c = Circuit::new();
    let vcc = c.node("vcc");
    let pin = c.node("pin");
    let a = c.node("a");
    c.add_device(VoltageSource::dc("V1", vcc, GROUND, 5.0));
    let bank = c.add_device(DigitalIoBank::new("U1", vcc, GROUND, &[pin], IoElectrical::avr_5v()));
    c.add_device(Resistor::new("R1", pin, a, 220.0));
    let d = c.add_device(Diode::new("D1", a, GROUND, DiodeModel::led(2.0, 0.02, 1.9, 10.0)));
    let mut sim = Simulator::new(c, SimulatorOptions::default());
    sim.dc_operating_point().unwrap();
    assert!(sim.report(d).terminal_currents[0] < 1e-6);
    sim.device_mut::<DigitalIoBank>(bank).unwrap().set_drive(0, PinDrive::OutputHigh);
    sim.step(1e-6).unwrap();
    let i = sim.report(d).terminal_currents[0];
    // 25 Ω output resistance makes the pin sag slightly below 5 V.
    assert!(i > 0.011 && i < 0.0135, "LED current {i}");
    assert!(sim.voltage(pin) < 4.8 && sim.voltage(pin) > 4.5);
}

#[test]
fn spice_netlist_round_trip() {
    let text = "RC test\nV1 in 0 DC 5\nR1 in out 1k\nC1 out 0 1u\nD1 out 0 DX\n.model DX D(IS=1e-14 N=1)\n.tran 1u 1m\n.end\n";
    let net = spice::parse(text).unwrap();
    assert_eq!(net.analyses.len(), 1);
    let mut sim = Simulator::new(net.circuit, SimulatorOptions::default());
    sim.dc_operating_point().unwrap();
    let out = sim.circuit().find_node("out").unwrap();
    assert!(sim.voltage(out) > 0.6 && sim.voltage(out) < 0.8);
}

#[test]
fn floating_node_does_not_break_solver() {
    let mut c = Circuit::new();
    let a = c.node("a");
    let _float = c.node("float");
    c.add_device(VoltageSource::dc("V1", a, GROUND, 1.0));
    c.add_device(Resistor::new("R1", a, GROUND, 1.0));
    let mut sim = Simulator::new(c, SimulatorOptions::default());
    sim.dc_operating_point().unwrap();
}

