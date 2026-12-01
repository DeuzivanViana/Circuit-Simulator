//! Minimal SPICE netlist reader, so real-world netlists (from KiCad/LTspice exports) can
//! be simulated with the engine directly.
//!
//! Supported cards: `R C L V I D Q M` elements, `.model` (D, NPN, PNP, NMOS, PMOS),
//! `.tran`, `.op`, `.end`, `*` comments and `+` continuation lines. Source values can be
//! `DC x`, `PULSE(...)`, `SIN(...)`, `PWL(...)`.

use std::collections::HashMap;

use crate::circuit::Circuit;
use crate::devices::*;
use crate::units::parse_value;

/// Requested analysis found in the netlist.
#[derive(Debug, Clone, PartialEq)]
pub enum Analysis {
    Op,
    Tran { step: f64, stop: f64 },
}

/// Parsed netlist.
pub struct Netlist {
    pub title: String,
    pub circuit: Circuit,
    pub analyses: Vec<Analysis>,
}

#[derive(Debug, Clone)]
pub struct ParseError {
    pub line: usize,
    pub message: String,
}

impl std::fmt::Display for ParseError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "line {}: {}", self.line, self.message)
    }
}

impl std::error::Error for ParseError {}

#[derive(Debug, Clone)]
enum ModelCard {
    Diode(DiodeModel),
    Bjt(BjtModel),
    Mos(MosfetModel),
}

fn tokenize(line: &str) -> Vec<String> {
    let spaced = line.replace(['(', ')', ','], " ").replace('=', " = ");
    spaced.split_whitespace().map(|s| s.to_string()).collect()
}

fn params(tokens: &[String]) -> HashMap<String, f64> {
    let mut map = HashMap::new();
    let mut i = 0;
    while i + 2 < tokens.len() + 1 {
        if i + 2 < tokens.len() && tokens[i + 1] == "=" {
            if let Some(v) = parse_value(&tokens[i + 2]) {
                map.insert(tokens[i].to_ascii_lowercase(), v);
            }
            i += 3;
        } else {
            i += 1;
        }
    }
    map
}

fn parse_waveform(tokens: &[String]) -> Option<Waveform> {
    if tokens.is_empty() {
        return Some(Waveform::Dc(0.0));
    }
    let kind = tokens[0].to_ascii_lowercase();
    let nums: Vec<f64> = tokens[1..].iter().filter_map(|t| parse_value(t)).collect();
    let get = |i: usize, d: f64| nums.get(i).copied().unwrap_or(d);
    Some(match kind.as_str() {
        "dc" => Waveform::Dc(get(0, 0.0)),
        "pulse" => Waveform::Pulse { v1: get(0, 0.0), v2: get(1, 0.0), delay: get(2, 0.0), rise: get(3, 1e-9), fall: get(4, 1e-9), width: get(5, 1.0), period: get(6, 0.0) },
        "sin" => Waveform::Sine { offset: get(0, 0.0), amplitude: get(1, 0.0), freq: get(2, 1.0), delay: get(3, 0.0), damping: get(4, 0.0) },
        "pwl" => Waveform::Pwl(nums.chunks(2).filter(|c| c.len() == 2).map(|c| (c[0], c[1])).collect()),
        _ => {
            // Plain value, possibly followed by AC spec which we ignore.
            let v = parse_value(&tokens[0])?;
            Waveform::Dc(v)
        }
    })
}

/// Parse a SPICE netlist text.
pub fn parse(text: &str) -> Result<Netlist, ParseError> {
    // Join continuation lines.
    let mut lines: Vec<(usize, String)> = Vec::new();
    for (i, raw) in text.lines().enumerate() {
        let l = raw.trim();
        if let Some(rest) = l.strip_prefix('+') {
            if let Some(last) = lines.last_mut() {
                last.1.push(' ');
                last.1.push_str(rest);
                continue;
            }
        }
        lines.push((i + 1, l.to_string()));
    }
    let title = lines.first().map(|l| l.1.clone()).unwrap_or_default();
    let mut models: HashMap<String, ModelCard> = HashMap::new();
    // First pass: models.
    for (lineno, l) in lines.iter().skip(1) {
        let t = tokenize(l);
        if t.len() >= 3 && t[0].eq_ignore_ascii_case(".model") {
            let name = t[1].to_ascii_lowercase();
            let kind = t[2].to_ascii_lowercase();
            let p = params(&t[3..]);
            let g = |k: &str, d: f64| p.get(k).copied().unwrap_or(d);
            let card = match kind.as_str() {
                "d" => {
                    let d = DiodeModel::default();
                    ModelCard::Diode(DiodeModel {
                        is: g("is", d.is),
                        n: g("n", d.n),
                        rs: g("rs", d.rs),
                        bv: p.get("bv").copied(),
                        ibv: g("ibv", d.ibv),
                        cj0: g("cjo", g("cj0", d.cj0)),
                        vj: g("vj", d.vj),
                        m: g("m", d.m),
                        tt: g("tt", d.tt),
                    })
                }
                "npn" | "pnp" => ModelCard::Bjt(BjtModel {
                    polarity: if kind == "npn" { Polarity::N } else { Polarity::P },
                    is: g("is", 1e-16),
                    bf: g("bf", 100.0),
                    br: g("br", 1.0),
                    nf: g("nf", 1.0),
                    nr: g("nr", 1.0),
                    vaf: g("vaf", g("va", f64::INFINITY)),
                    ikf: g("ikf", f64::INFINITY),
                    cje: g("cje", 0.0),
                    cjc: g("cjc", 0.0),
                    tf: g("tf", 0.0),
                }),
                "nmos" | "pmos" => {
                    let kp = g("kp", 2e-5);
                    let w = g("w", 1.0);
                    let len = g("l", 1.0);
                    ModelCard::Mos(MosfetModel {
                        polarity: if kind == "nmos" { Polarity::N } else { Polarity::P },
                        vto: g("vto", 0.0).abs(),
                        beta: kp * w / len,
                        lambda: g("lambda", 0.0),
                        cgs: g("cgso", 0.0),
                        cgd: g("cgdo", 0.0),
                    })
                }
                other => return Err(ParseError { line: *lineno, message: format!("unsupported model type '{other}'") }),
            };
            models.insert(name, card);
        }
    }
    let mut circuit = Circuit::new();
    let mut analyses = Vec::new();
    for (lineno, l) in lines.iter().skip(1) {
        if l.is_empty() || l.starts_with('*') {
            continue;
        }
        let t = tokenize(l);
        if t.is_empty() {
            continue;
        }
        let err = |m: &str| ParseError { line: *lineno, message: m.to_string() };
        let first = t[0].to_ascii_lowercase();
        if first.starts_with('.') {
            match first.as_str() {
                ".tran" => {
                    let step = t.get(1).and_then(|v| parse_value(v)).ok_or_else(|| err(".tran needs step"))?;
                    let stop = t.get(2).and_then(|v| parse_value(v)).ok_or_else(|| err(".tran needs stop time"))?;
                    analyses.push(Analysis::Tran { step, stop });
                }
                ".op" => analyses.push(Analysis::Op),
                ".end" => break,
                _ => {}
            }
            continue;
        }
        let name = t[0].clone();
        let need = |n: usize| if t.len() < n { Err(err(&format!("'{name}' needs at least {} fields", n - 1))) } else { Ok(()) };
        let value = |i: usize| -> Result<f64, ParseError> { t.get(i).and_then(|v| parse_value(v)).ok_or_else(|| err("bad value")) };
        match first.chars().next().unwrap() {
            'r' => {
                need(4)?;
                let (a, b) = (circuit.node(&t[1]), circuit.node(&t[2]));
                circuit.add_device(Resistor::new(name, a, b, value(3)?));
            }
            'c' => {
                need(4)?;
                let (a, b) = (circuit.node(&t[1]), circuit.node(&t[2]));
                let mut c = Capacitor::new(name, a, b, value(3)?);
                let p = params(&t[4..]);
                if let Some(ic) = p.get("ic") {
                    c.initial_voltage = *ic;
                    crate::device::Device::reset(&mut c);
                }
                circuit.add_device(c);
            }
            'l' => {
                need(4)?;
                let (a, b) = (circuit.node(&t[1]), circuit.node(&t[2]));
                circuit.add_device(Inductor::new(name, a, b, value(3)?));
            }
            'v' => {
                need(3)?;
                let (a, b) = (circuit.node(&t[1]), circuit.node(&t[2]));
                let w = parse_waveform(&t[3..]).ok_or_else(|| err("bad source value"))?;
                circuit.add_device(VoltageSource::new(name, a, b, w));
            }
            'i' => {
                need(3)?;
                let (a, b) = (circuit.node(&t[1]), circuit.node(&t[2]));
                let w = parse_waveform(&t[3..]).ok_or_else(|| err("bad source value"))?;
                circuit.add_device(CurrentSource::new(name, a, b, w));
            }
            'd' => {
                need(4)?;
                let (a, k) = (circuit.node(&t[1]), circuit.node(&t[2]));
                let model = match models.get(&t[3].to_ascii_lowercase()) {
                    Some(ModelCard::Diode(m)) => m.clone(),
                    _ => return Err(err(&format!("unknown diode model '{}'", t[3]))),
                };
                circuit.add_device(Diode::new(name, a, k, model));
            }
            'q' => {
                need(5)?;
                let (c, b, e) = (circuit.node(&t[1]), circuit.node(&t[2]), circuit.node(&t[3]));
                let model = match models.get(&t[4].to_ascii_lowercase()) {
                    Some(ModelCard::Bjt(m)) => m.clone(),
                    _ => return Err(err(&format!("unknown BJT model '{}'", t[4]))),
                };
                circuit.add_device(Bjt::new(name, c, b, e, model));
            }
            'm' => {
                need(6)?;
                let (d, g, s) = (circuit.node(&t[1]), circuit.node(&t[2]), circuit.node(&t[3]));
                let mut model = match models.get(&t[5].to_ascii_lowercase()) {
                    Some(ModelCard::Mos(m)) => m.clone(),
                    _ => return Err(err(&format!("unknown MOSFET model '{}'", t[5]))),
                };
                let p = params(&t[6..]);
                if let (Some(w), Some(l)) = (p.get("w"), p.get("l")) {
                    model.beta *= w / l;
                }
                circuit.add_device(Mosfet::new(name, d, g, s, model));
            }
            _ => return Err(err(&format!("unsupported element '{name}'"))),
        }
    }
    Ok(Netlist { title, circuit, analyses })
}
