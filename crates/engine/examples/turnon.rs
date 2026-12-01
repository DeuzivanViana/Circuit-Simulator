use cs_engine::devices::*;
use cs_engine::*;
fn main() {
    let args: Vec<String> = std::env::args().collect();
    let mut c = Circuit::new();
    let a = c.node("a"); let k = c.node("k");
    let mut s = BenchSupply::new("S", a, GROUND, 5.0, 0.5); s.r_out = 0.25; s.enabled = false;
    let sid = c.add_device(s);
    let model = match args.get(1).map(|s| s.as_str()) { Some("4148") => DiodeModel::d1n4148(), Some("4007") => DiodeModel::d1n4007(), _ => DiodeModel::d1n5819() };
    c.add_device(Diode::new("D", a, k, model));
    c.add_device(Capacitor::new("C", k, GROUND, 4.7e-6));
    c.add_device(Resistor::new("R", k, GROUND, 1000.0));
    if args.iter().any(|a| a == "reg") { let vin = c.node("vin"); c.add_device(LinearRegulator::new("U", vin, GROUND, k, RegulatorModel::ams1117(5.0))); }
    let mut sim = Simulator::new(c, SimulatorOptions::default());
    sim.dc_operating_point().unwrap();
    sim.step(1e-6).unwrap();
    sim.device_mut::<BenchSupply>(sid).unwrap().enabled = true;
    for _ in 0..8 { let r = sim.step(1e-6); println!("{r:?} va={:.3} vk={:.3} it={}", sim.voltage(a), sim.voltage(k), sim.newton_iterations); }
}
