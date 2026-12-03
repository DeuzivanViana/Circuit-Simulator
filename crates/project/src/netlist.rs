//! Netlist extraction: pads joined by traces and wires become nets, then every part's
//! electrical model is built into one [`Circuit`].

use std::collections::{HashMap, HashSet};

use cs_engine::devices::Resistor;
use cs_engine::{Circuit, NodeId};
use cs_library::{Binding, BuildCtx, BuildSettings, Category, Library, Params};

use crate::model::{footprint_of, Id, PadRef, Project};

/// Copper resistivity at 20 °C (Ω·m).
pub const COPPER_RESISTIVITY: f64 = 1.72e-8;

/// A set of electrically connected pads.
#[derive(Debug, Clone)]
pub struct Net {
    pub name: String,
    pub pads: Vec<PadRef>,
    pub is_ground: bool,
}

/// Electrical model of one placed part.
#[derive(Debug, Clone)]
pub struct PartModel {
    pub part: Id,
    pub refdes: String,
    pub def: String,
    pub params: Params,
    pub bindings: Vec<Binding>,
    /// Engine devices this part created (indices into the circuit's device list).
    pub devices: std::ops::Range<usize>,
}

/// Result of [`build`].
pub struct Netlist {
    pub circuit: Circuit,
    pub nets: Vec<Net>,
    /// Pad -> index into `nets`.
    pub pad_net: HashMap<PadRef, usize>,
    /// Pad -> circuit node (None when nothing electrical touches the pad).
    pub pad_node: HashMap<PadRef, NodeId>,
    pub parts: Vec<PartModel>,
    /// Problems found while building (unknown parts, dangling wires...).
    pub warnings: Vec<String>,
    /// Copper design-rule violations (shorts on the boards).
    pub drc: Vec<crate::drc::Violation>,
}

struct UnionFind {
    parent: Vec<usize>,
}

impl UnionFind {
    fn new(n: usize) -> Self {
        Self { parent: (0..n).collect() }
    }
    fn find(&mut self, mut x: usize) -> usize {
        while self.parent[x] != x {
            self.parent[x] = self.parent[self.parent[x]];
            x = self.parent[x];
        }
        x
    }
    fn union(&mut self, a: usize, b: usize) {
        let (ra, rb) = (self.find(a), self.find(b));
        if ra != rb {
            self.parent[rb.max(ra)] = rb.min(ra);
        }
    }
}

fn is_ground_label(label: &str) -> bool {
    let l = label.trim().to_ascii_uppercase();
    l == "GND" || l == "-" || l == "V-" || l == "VSS" || l == "0V" || l.starts_with("GND") || l.starts_with("- ") || l == "BAT-"
}

fn stable_seed(s: &str) -> u64 {
    // FNV-1a: deterministic across runs and platforms.
    let mut h: u64 = 0xcbf2_9ce4_8422_2325;
    for b in s.bytes() {
        h ^= u64::from(b);
        h = h.wrapping_mul(0x0000_0100_0000_01b3);
    }
    h
}

/// Build the electrical model of the whole project.
pub fn build(project: &Project, lib: &Library) -> Netlist {
    let mut warnings = Vec::new();

    // 1. Enumerate every pad.
    let mut pads: Vec<(PadRef, String, bool)> = Vec::new(); // (pad, label, belongs to a power source)
    let mut index: HashMap<PadRef, usize> = HashMap::new();
    for part in &project.parts {
        let Some(def) = lib.get(&part.def) else {
            warnings.push(format!("{}: unknown component '{}' skipped", part.refdes, part.def));
            continue;
        };
        if let Some(fp) = footprint_of(lib, part) {
            for p in &fp.pads {
                let r = PadRef::new(part.id, p.name.clone());
                index.insert(r.clone(), pads.len());
                pads.push((r, p.label.clone(), def.category == Category::Power));
            }
        }
    }

    // 2. Connectivity.
    let mut uf = UnionFind::new(pads.len());
    let mut links: Vec<(usize, usize, f64)> = Vec::new(); // conductor resistances
    for t in &project.traces {
        match (index.get(&t.a), index.get(&t.b)) {
            (Some(&a), Some(&b)) => {
                uf.union(a, b);
                let len_mm = trace_length(project, lib, t);
                let oz = project.board(t.board).map_or(1.0, |b| f64::from(b.copper_oz));
                let area = f64::from(t.width.max(0.05)) * 1e-3 * 35e-6 * oz;
                links.push((a, b, COPPER_RESISTIVITY * len_mm * 1e-3 / area));
            }
            _ => warnings.push("trace references a missing pad".into()),
        }
    }
    for w in &project.wires {
        match (index.get(&w.a), index.get(&w.b)) {
            (Some(&a), Some(&b)) => {
                uf.union(a, b);
                let pa = project.pad_world(lib, &w.a).unwrap_or([0.0; 3]);
                let pb = project.pad_world(lib, &w.b).unwrap_or([0.0; 3]);
                let d = ((pa[0] - pb[0]).powi(2) + (pa[1] - pb[1]).powi(2) + (pa[2] - pb[2]).powi(2)).sqrt();
                let len_m = (f64::from(d) * 1.25 + 20.0) * 1e-3;
                links.push((a, b, w.ohms_per_metre() * len_m));
            }
            _ => warnings.push("wire references a missing pad".into()),
        }
    }

    // 2b. Breadboards: holes on one clip are joined, and part pins that sit in a hole
    // touch that clip. Spring contact ≈ 10 mΩ, clip metal a few mΩ.
    let mut bb_parts: HashSet<Id> = HashSet::new();
    for contacts in project.parts.iter().filter(|p| p.def == "breadboard") {
        bb_parts.insert(contacts.id);
        let Some(board) = contacts.placement.board.and_then(|b| project.board(b)) else { continue };
        let Some(fp) = footprint_of(lib, contacts) else { continue };
        let mut strip_first: HashMap<String, usize> = HashMap::new();
        let mut lattice: HashMap<(i32, i32), (usize, [f32; 2])> = HashMap::new();
        for pad in &fp.pads {
            let i = index[&PadRef::new(contacts.id, pad.name.clone())];
            let strip = cs_library::parts::breadboard::strip_of(&pad.name);
            match strip_first.get(&strip) {
                Some(&f) => {
                    uf.union(f, i);
                    links.push((f, i, 0.004));
                }
                None => {
                    strip_first.insert(strip, i);
                }
            }
            let pos = [pad.pos[0] + contacts.placement.pos[0], pad.pos[1] + contacts.placement.pos[1]];
            lattice.insert(((pos[0] / 1.27).round() as i32, (pos[1] / 1.27).round() as i32), (i, pos));
        }
        // Parts on this breadboard, and parts on a neighbouring breadboard at the same
        // height whose pins reach over (a wide module straddling two boards).
        let top = board.position[2] + board.thickness;
        for part in project.parts.iter().filter(|p| p.def != "breadboard") {
            let Some(owner) = part.placement.board.and_then(|b| project.board(b)) else { continue };
            if owner.id != board.id && (!owner.is_breadboard() || (owner.position[2] + owner.thickness - top).abs() > 0.5) {
                continue;
            }
            let Some(pfp) = footprint_of(lib, part) else { continue };
            let (s, c) = part.placement.rotation_deg.to_radians().sin_cos();
            for pad in pfp.pads.iter().filter(|p| p.drill.is_some()) {
                let mut x = part.placement.pos[0] + pad.pos[0] * c - pad.pos[1] * s;
                let mut y = part.placement.pos[1] + pad.pos[0] * s + pad.pos[1] * c;
                if owner.id != board.id {
                    let l = board.to_local(owner.to_world([x, y, 0.0]));
                    if !board.contains_local(l[0], l[1]) {
                        continue;
                    }
                    (x, y) = (l[0], l[1]);
                }
                // Nearest hole within reach of the spring contact (pins bend a little).
                let (kx, ky) = ((x / 1.27).round() as i32, (y / 1.27).round() as i32);
                let best = (-1..=1)
                    .flat_map(|dx| (-1..=1).map(move |dy| (kx + dx, ky + dy)))
                    .filter_map(|k| lattice.get(&k).copied())
                    .min_by(|a, b| (a.1[0] - x).hypot(a.1[1] - y).total_cmp(&(b.1[0] - x).hypot(b.1[1] - y)));
                let Some((hole, hp)) = best else { continue };
                if (hp[0] - x).hypot(hp[1] - y) < 0.8 {
                    let i = index[&PadRef::new(part.id, pad.name.clone())];
                    uf.union(hole, i);
                    links.push((hole, i, 0.010));
                }
            }
        }
    }

    // 2c. Design-rule check: copper that touches on a board shorts the nets.
    let roots: Vec<usize> = (0..pads.len()).map(|i| uf.find(i)).collect();
    let drc = crate::drc::check(project, lib, &|r: &PadRef| index.get(r).map(|&i| roots[i]));
    if project.settings.drc_shorts {
        for v in &drc {
            if let (Some(&a), Some(&b)) = (index.get(&v.a), index.get(&v.b)) {
                uf.union(a, b);
                links.push((a, b, 0.02));
            }
        }
    }
    {
        let refdes = |p: &PadRef| project.part(p.part).map_or("?".to_string(), |x| format!("{}.{}", x.refdes, p.pad));
        for v in drc.iter().take(12) {
            let what = match v.kind {
                crate::drc::ViolationKind::TraceTrace => "tracks touch",
                crate::drc::ViolationKind::TracePad => "track over pad",
                crate::drc::ViolationKind::PadPad => "pads overlap",
            };
            let effect = if project.settings.drc_shorts { "short" } else { "would short" };
            warnings.push(format!("DRC: {what} ({} / {}) at {:.1}, {:.1} mm: {effect}", refdes(&v.a), refdes(&v.b), v.at[0], v.at[1]));
        }
        if drc.len() > 12 {
            warnings.push(format!("DRC: {} more copper violations", drc.len() - 12));
        }
    }

    // 3. Group into nets and pick the ground reference.
    let mut root_to_net: HashMap<usize, usize> = HashMap::new();
    let mut nets: Vec<Net> = Vec::new();
    let mut pad_net = HashMap::new();
    for i in 0..pads.len() {
        let r = uf.find(i);
        let n = *root_to_net.entry(r).or_insert_with(|| {
            nets.push(Net { name: String::new(), pads: Vec::new(), is_ground: false });
            nets.len() - 1
        });
        nets[n].pads.push(pads[i].0.clone());
        pad_net.insert(pads[i].0.clone(), n);
    }
    let ground_score = |net: &Net| -> i32 {
        let mut score = 0;
        for p in &net.pads {
            let i = index[p];
            if is_ground_label(&pads[i].1) {
                score += if pads[i].2 { 100 } else { 1 };
            }
        }
        score
    };
    let ground = nets.iter().enumerate().filter(|(_, n)| n.pads.len() > 1 || ground_score(n) >= 100).max_by_key(|(_, n)| ground_score(n)).filter(|(_, n)| ground_score(n) > 0).map(|(i, _)| i);
    let refdes_of: HashMap<Id, &str> = project.parts.iter().map(|p| (p.id, p.refdes.as_str())).collect();
    for (i, net) in nets.iter_mut().enumerate() {
        net.is_ground = Some(i) == ground;
        net.name = if net.is_ground {
            "GND".to_string()
        } else {
            // Name after a meaningful pad label when there is one (VCC, SDA...), else N<i>.
            let first = &net.pads[0];
            format!("N{}_{}.{}", i, refdes_of.get(&first.part).copied().unwrap_or("?"), first.pad)
        };
    }

    // 4. Node naming: one node per net (ideal copper) or per pad (resistive copper).
    let resistive = project.settings.conductor_resistance;
    let node_name = |pad_i: usize, pad_net: &HashMap<PadRef, usize>, nets: &[Net]| -> String {
        let n = pad_net[&pads[pad_i].0];
        if resistive {
            let p = &pads[pad_i].0;
            if nets[n].is_ground && nets[n].pads.first() == Some(p) {
                "0".into()
            } else {
                format!("{}/{}.{}", nets[n].name, refdes_of.get(&p.part).copied().unwrap_or("?"), p.pad)
            }
        } else if nets[n].is_ground {
            "0".into()
        } else {
            nets[n].name.clone()
        }
    };

    let mut circuit = Circuit::new();
    if resistive {
        for (k, (a, b, r)) in links.iter().enumerate() {
            let na = node_name(*a, &pad_net, &nets);
            let nb = node_name(*b, &pad_net, &nets);
            let (na, nb) = (circuit.node(&na), circuit.node(&nb));
            circuit.add_device(Resistor::new(format!("copper{k}"), na, nb, r.max(1e-5)));
        }
    }

    // 5. Build each part.
    let settings = BuildSettings { apply_tolerances: project.settings.tolerances };
    let mut parts = Vec::new();
    for part in &project.parts {
        let Some(def) = lib.get(&part.def) else { continue };
        let params = def.normalize(&part.params);
        let mut pin_nets: HashMap<String, String> = HashMap::new();
        let mut floating: HashSet<String> = HashSet::new();
        if let Some(fp) = footprint_of(lib, part) {
            for p in &fp.pads {
                let r = PadRef::new(part.id, p.name.clone());
                let i = index[&r];
                pin_nets.insert(p.name.clone(), node_name(i, &pad_net, &nets));
                // Empty breadboard holes do not make a pin any less floating.
                if nets[pad_net[&r]].pads.iter().filter(|q| !bb_parts.contains(&q.part)).count() <= 1 {
                    floating.insert(p.name.clone());
                }
            }
        }
        let first_device = circuit.devices().len();
        let mut ctx = BuildCtx::new(&mut circuit, &part.refdes, &pin_nets, &settings, stable_seed(&part.refdes)).with_floating(&floating);
        (def.build)(&params, &mut ctx);
        let bindings = std::mem::take(&mut ctx.bindings);
        let devices = first_device..circuit.devices().len();
        parts.push(PartModel { part: part.id, refdes: part.refdes.clone(), def: part.def.clone(), params, bindings, devices });
    }

    // 5b. Circuits that share no conductor with the ground reference (two USB-powered
    // boards linked only by radio, a battery-powered island...) still need a reference
    // for the solver: tie each such island's ground net to node 0 through 1 MΩ, like the
    // stray leakage that references any real floating circuit. No current flows in it.
    {
        let n_nodes = circuit.node_count();
        let mut isl = UnionFind::new(n_nodes);
        for d in circuit.devices() {
            let t = d.terminals();
            for w in t.windows(2) {
                isl.union(w[0], w[1]);
            }
        }
        let root0 = isl.find(cs_engine::GROUND);
        let mut best: HashMap<usize, (i32, NodeId)> = HashMap::new();
        for (ni, net) in nets.iter().enumerate() {
            let Some(first) = net.pads.first() else { continue };
            let name = node_name(index[first], &pad_net, &nets);
            let Some(node) = circuit.find_node(&name) else { continue };
            let r = isl.find(node);
            if r == root0 {
                continue;
            }
            let score = ground_score(net) * 10 + i32::from(net.pads.len() > 2);
            let e = best.entry(r).or_insert((i32::MIN, node));
            if score > e.0 {
                *e = (score, node);
            }
            let _ = ni;
        }
        let mut refs: Vec<_> = best.into_values().collect();
        refs.sort_by_key(|(_, n)| *n);
        for (k, (_, node)) in refs.into_iter().enumerate() {
            circuit.add_device(Resistor::new(format!("island_ref{k}"), node, cs_engine::GROUND, 1e6));
        }
    }

    // 6. Resolve pad nodes (only nets some model touched exist in the circuit).
    let mut pad_node = HashMap::new();
    for (i, (p, _, _)) in pads.iter().enumerate() {
        let name = node_name(i, &pad_net, &nets);
        if name == "0" {
            pad_node.insert(p.clone(), cs_engine::GROUND);
        } else if let Some(n) = circuit.find_node(&name) {
            pad_node.insert(p.clone(), n);
        }
    }

    Netlist { circuit, nets, pad_net, pad_node, parts, warnings, drc }
}

/// Routed length of a trace (mm): pad to route points to pad.
pub fn trace_length(project: &Project, lib: &Library, t: &crate::model::Trace) -> f64 {
    let Some(board) = project.board(t.board) else { return 0.0 };
    let mut pts: Vec<[f32; 2]> = Vec::new();
    if let Some(a) = project.pad_world(lib, &t.a) {
        let l = board.to_local(a);
        pts.push([l[0], l[1]]);
    }
    pts.extend(t.points.iter().copied());
    if let Some(b) = project.pad_world(lib, &t.b) {
        let l = board.to_local(b);
        pts.push([l[0], l[1]]);
    }
    pts.windows(2).map(|w| f64::from(((w[1][0] - w[0][0]).powi(2) + (w[1][1] - w[0][1]).powi(2)).sqrt())).sum()
}
