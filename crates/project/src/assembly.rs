//! Mechanical assemblies: parts glued to other parts and spur-gear trains.
//!
//! A part with `attached_to` rides on its parent: on the horn of a servo, the shaft of
//! a motor, a gear, or rigidly on any other part. Gears mesh when they have the same
//! module, parallel axes, overlapping faces and centres m·(z1 + z2)/2 apart (within
//! 0.15·m). A gear that is not glued to anything spins on its own axle, driven through
//! the mesh at −z1/z2 of its neighbour, with the teeth phased so they interleave.
//! The same graph gives each motor the inertia it really has to accelerate: every body
//! it turns, reflected through the gear ratios (J·ratio²).

use std::collections::{HashMap, HashSet};

use cs_library::{Axis, Footprint, Library, Shape, Tag};

use crate::model::{footprint_of, Id, Part, Project, Xform};

fn fp_of(lib: &Library, part: &Part) -> Option<Footprint> {
    footprint_of(lib, part)
}

/// Parts whose moving element is driven by the simulation (rotor or servo horn).
pub fn is_actuator(def: &str) -> bool {
    matches!(def, "dc_motor" | "servo" | "drone_motor" | "quad_motor")
}

fn axis_vec(a: Axis) -> [f32; 3] {
    match a {
        Axis::X => [1.0, 0.0, 0.0],
        Axis::Y => [0.0, 1.0, 0.0],
        Axis::Z => [0.0, 0.0, 1.0],
    }
}

fn sub(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
fn dot(a: [f32; 3], b: [f32; 3]) -> f32 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn scale(a: [f32; 3], k: f32) -> [f32; 3] {
    [a[0] * k, a[1] * k, a[2] * k]
}
fn norm(a: [f32; 3]) -> [f32; 3] {
    let l = dot(a, a).sqrt().max(1e-9);
    scale(a, 1.0 / l)
}
fn cross(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}

/// Rotation by `angle` (rad) about the line through `c` along unit `axis`.
pub fn rot_about(c: [f32; 3], axis: [f32; 3], angle: f32) -> Xform {
    let (s, co) = angle.sin_cos();
    let [x, y, z] = axis;
    let t = 1.0 - co;
    // Columns of the Rodrigues rotation matrix.
    let r = [[t * x * x + co, t * x * y + s * z, t * x * z - s * y], [t * x * y - s * z, t * y * y + co, t * y * z + s * x], [t * x * z + s * y, t * y * z - s * x, t * z * z + co]];
    let rot = Xform { r, t: [0.0; 3] };
    let rc = rot.rotate(c);
    Xform { r, t: sub(c, rc) }
}

/// Design-pose frame of a part (board placement included, no flying motion).
fn design_frame(project: &Project, part: &Part) -> Xform {
    let pl = &part.placement;
    match pl.board.and_then(|b| project.board(b)) {
        Some(b) => Xform::rot_z(b.position, b.rotation_deg).mul(&Xform::rot_z([pl.pos[0], pl.pos[1], b.thickness + pl.pos[2]], pl.rotation_deg)),
        None => Xform::rot_z(pl.pos, pl.rotation_deg),
    }
}

/// World (design pose) pivot of an actuator's moving element: (point, unit axis).
pub fn pivot_of(project: &Project, lib: &Library, part: &Part) -> Option<([f32; 3], [f32; 3])> {
    let fp = fp_of(lib, part)?;
    let f = design_frame(project, part);
    if let Some(p) = fp.body.iter().find(|p| p.tag == Tag::Rotor && p.shape == Shape::Cylinder) {
        return Some((f.apply(p.center), norm(f.rotate(axis_vec(p.axis)))));
    }
    let hi = fp.body.iter().position(|p| p.tag == Tag::Horn)?;
    let shaft = fp.body[..hi].iter().rev().find(|q| q.shape == Shape::Cylinder && q.axis == Axis::Z).map(|q| q.center).unwrap_or(fp.body[hi].center);
    Some((f.apply(shaft), norm(f.rotate([0.0, 0.0, 1.0]))))
}

#[derive(Debug, Clone)]
struct GearInfo {
    id: Id,
    module: f32,
    teeth: u32,
    face: f32,
    /// Design-pose centre (mid-face) and axis.
    center: [f32; 3],
    axis: [f32; 3],
    /// Design-pose reference direction (local X).
    refdir: [f32; 3],
    free: bool,
}

fn gears(project: &Project) -> Vec<GearInfo> {
    project
        .parts
        .iter()
        .filter(|p| p.def == "gear")
        .map(|p| {
            let (m, z, t) = cs_library::parts::mechanical::gear_params(&p.params);
            let f = design_frame(project, p);
            GearInfo { id: p.id, module: m, teeth: z, face: t, center: f.apply([0.0, 0.0, t * 0.5]), axis: norm(f.rotate([0.0, 0.0, 1.0])), refdir: f.rotate([1.0, 0.0, 0.0]), free: p.attached_to.is_none() }
        })
        .collect()
}

/// Pairs of meshing gears (indices into `gears`).
fn meshes(g: &[GearInfo]) -> Vec<(usize, usize)> {
    let mut out = Vec::new();
    for i in 0..g.len() {
        for j in i + 1..g.len() {
            let (a, b) = (&g[i], &g[j]);
            if (a.module - b.module).abs() > 1e-3 || dot(a.axis, b.axis).abs() < 0.999 {
                continue;
            }
            let d = sub(b.center, a.center);
            let axial = dot(d, a.axis);
            let radial = sub(d, scale(a.axis, axial));
            let dist = dot(radial, radial).sqrt();
            let want = a.module * (a.teeth + b.teeth) as f32 * 0.5;
            if (dist - want).abs() <= 0.15 * a.module && axial.abs() < (a.face + b.face) * 0.5 {
                out.push((i, j));
            }
        }
    }
    out
}

/// Basis of the plane normal to `axis` (canonical sign so parallel gears agree).
fn plane_basis(axis: [f32; 3]) -> ([f32; 3], [f32; 3], [f32; 3]) {
    let a = if axis[2] < -1e-6 || (axis[2].abs() <= 1e-6 && (axis[1] < 0.0 || (axis[1] == 0.0 && axis[0] < 0.0))) { scale(axis, -1.0) } else { axis };
    let helper = if a[2].abs() < 0.9 { [0.0, 0.0, 1.0] } else { [1.0, 0.0, 0.0] };
    let u = norm(sub(helper, scale(a, dot(helper, a))));
    let v = cross(a, u);
    (a, u, v)
}

fn angle_in(dir: [f32; 3], u: [f32; 3], v: [f32; 3]) -> f32 {
    dot(dir, v).atan2(dot(dir, u))
}

/// Current motion of every moving part: transform from its design pose to now.
#[derive(Debug, Clone, Default)]
pub struct Motion {
    pub xform: HashMap<Id, Xform>,
    /// Meshing gear pairs (part ids), for display.
    pub meshes: Vec<(Id, Id)>,
}

/// Solve the assembly for the given actuator angles (rad, as in the snapshot).
pub fn solve(project: &Project, lib: &Library, angles: &HashMap<Id, f32>) -> Motion {
    let mut out = Motion::default();
    let attached: Vec<&Part> = project.parts.iter().filter(|p| p.attached_to.is_some()).collect();
    let g = gears(project);
    if attached.is_empty() && g.len() < 2 {
        return out;
    }
    let pairs = meshes(&g);
    out.meshes = pairs.iter().map(|&(i, j)| (g[i].id, g[j].id)).collect();
    // Drive transforms of actuators (rotation of their moving element).
    let mut drive: HashMap<Id, Xform> = HashMap::new();
    for p in project.parts.iter().filter(|p| is_actuator(&p.def)) {
        if let (Some((c, a)), Some(&ang)) = (pivot_of(project, lib, p), angles.get(&p.id)) {
            drive.insert(p.id, rot_about(c, a, ang));
        }
    }
    let mut spin: HashMap<Id, f32> = HashMap::new();
    let by_id: HashMap<Id, &Part> = project.parts.iter().map(|p| (p.id, p)).collect();
    for _round in 0..(g.len() + 2) {
        // Motions with the gear spins known so far.
        let mut memo: HashMap<Id, Xform> = HashMap::new();
        fn motion(id: Id, by_id: &HashMap<Id, &Part>, drive: &HashMap<Id, Xform>, spin: &HashMap<Id, f32>, g: &[GearInfo], memo: &mut HashMap<Id, Xform>, depth: usize) -> Xform {
            if let Some(x) = memo.get(&id) {
                return *x;
            }
            let Some(p) = by_id.get(&id) else { return Xform::IDENTITY };
            let mut m = Xform::IDENTITY;
            if let Some(parent) = p.attached_to.filter(|_| depth < 32) {
                let pm = motion(parent, by_id, drive, spin, g, memo, depth + 1);
                let d = drive.get(&parent).copied().unwrap_or(Xform::IDENTITY);
                m = pm.mul(&d);
            } else if let (Some(s), Some(gi)) = (spin.get(&id), g.iter().find(|x| x.id == id)) {
                let (a, _, _) = plane_basis(gi.axis);
                m = rot_about(gi.center, a, *s);
            }
            memo.insert(id, m);
            m
        }
        let mut changed = false;
        // Absolute tooth angle of each gear whose motion is known.
        let mut known: HashMap<usize, f32> = HashMap::new();
        // A gear's angle is known once every free gear it rides on has its spin.
        let resolved = |id: Id| -> bool {
            let mut cur = Some(id);
            for _ in 0..32 {
                let Some(c) = cur else { return true };
                let p = by_id.get(&c);
                let free_gear = p.is_some_and(|p| p.def == "gear" && p.attached_to.is_none());
                if free_gear && !spin.contains_key(&c) {
                    return false;
                }
                cur = p.and_then(|p| p.attached_to);
            }
            false
        };
        for (i, gi) in g.iter().enumerate() {
            if !resolved(gi.id) {
                continue;
            }
            // Unwrapped: design angle plus every rotation about this (parallel) axis
            // along the chain of parts it rides on.
            let (canon, u, v) = plane_basis(gi.axis);
            let mut total = 0.0f32;
            let mut cur = Some(gi.id);
            for _ in 0..32 {
                let Some(c) = cur else { break };
                let Some(p) = by_id.get(&c) else { break };
                if p.def == "gear" && p.attached_to.is_none() {
                    total += spin.get(&c).copied().unwrap_or(0.0);
                    break;
                }
                if let Some(parent) = p.attached_to {
                    if let (Some(&ang), Some(pp)) = (angles.get(&parent), by_id.get(&parent)) {
                        if let Some((_, ax)) = pivot_of(project, lib, pp) {
                            total += ang * dot(ax, canon).signum();
                        }
                    }
                }
                cur = p.attached_to;
            }
            known.insert(i, angle_in(gi.refdir, u, v) + total);
        }
        for &(i, j) in &pairs {
            for (a, b) in [(i, j), (j, i)] {
                let (Some(&aa), false) = (known.get(&a), known.contains_key(&b)) else { continue };
                let gb = &g[b];
                if !gb.free {
                    continue;
                }
                let ga = &g[a];
                let (_, u, v) = plane_basis(ga.axis);
                let phi = angle_in(sub(gb.center, ga.center), u, v);
                let za = ga.teeth as f32;
                let zb = gb.teeth as f32;
                let ab = -(za / zb) * (aa - phi) + phi + std::f32::consts::PI + std::f32::consts::PI / zb;
                let alpha_b = angle_in(gb.refdir, u, v);
                spin.insert(gb.id, ab - alpha_b);
                known.insert(b, ab);
                changed = true;
            }
        }
        if !changed {
            for p in &project.parts {
                let m = motion(p.id, &by_id, &drive, &spin, &g, &mut memo, 0);
                if m != Xform::IDENTITY {
                    out.xform.insert(p.id, m);
                }
            }
            break;
        }
    }
    out
}

/// Moment of inertia (kg·m²) of a part about the line (c, axis), from its mass and
/// bounding box (discs and gears spinning on their own axis use m·r²/2).
fn inertia_about(project: &Project, lib: &Library, part: &Part, c: [f32; 3], axis: [f32; 3]) -> f64 {
    let m = cs_library::mass_kg(&part.def, &part.params);
    let Some(fp) = fp_of(lib, part) else { return 0.0 };
    let f = design_frame(project, part);
    let mut lo = [f32::MAX; 3];
    let mut hi = [f32::MIN; 3];
    for p in &fp.body {
        let h = match (p.shape, p.axis) {
            (Shape::Cylinder | Shape::Gear, Axis::X) => [p.size[2] * 0.5, p.size[0] * 0.5, p.size[0] * 0.5],
            (Shape::Cylinder | Shape::Gear, Axis::Y) => [p.size[0] * 0.5, p.size[2] * 0.5, p.size[0] * 0.5],
            _ => [p.size[0] * 0.5, p.size[1] * 0.5, p.size[2] * 0.5],
        };
        for k in 0..3 {
            lo[k] = lo[k].min(p.center[k] - h[k]);
            hi[k] = hi[k].max(p.center[k] + h[k]);
        }
    }
    if lo[0] > hi[0] {
        return 0.0;
    }
    let centre = f.apply([(lo[0] + hi[0]) * 0.5, (lo[1] + hi[1]) * 0.5, (lo[2] + hi[2]) * 0.5]);
    let d = sub(centre, c);
    let rad = sub(d, scale(axis, dot(d, axis)));
    let r2 = f64::from(dot(rad, rad)) * 1e-6;
    // Box extents in world, projected perpendicular to the axis.
    let ext = [f.rotate([hi[0] - lo[0], 0.0, 0.0]), f.rotate([0.0, hi[1] - lo[1], 0.0]), f.rotate([0.0, 0.0, hi[2] - lo[2]])];
    let mut k2 = 0.0f64;
    for e in ext {
        let perp = sub(e, scale(axis, dot(e, axis)));
        k2 += f64::from(dot(perp, perp)) * 1e-6;
    }
    let own = if part.def == "gear" || part.def == "shape_cylinder" || part.def == "wheel" { k2 / 2.0 / 4.0 } else { k2 / 12.0 };
    m * (own + r2)
}

/// Extra inertia (kg·m²) each actuator turns: glued bodies and gear trains, reflected
/// to its shaft.
pub fn reflected_inertia(project: &Project, lib: &Library) -> HashMap<Id, f64> {
    let mut out = HashMap::new();
    let g = gears(project);
    let pairs = meshes(&g);
    let gi_of: HashMap<Id, usize> = g.iter().enumerate().map(|(i, x)| (x.id, i)).collect();
    let children: HashMap<Id, Vec<Id>> = project.parts.iter().filter_map(|p| p.attached_to.map(|a| (a, p.id))).fold(HashMap::new(), |mut m, (a, c)| {
        m.entry(a).or_insert_with(Vec::new).push(c);
        m
    });
    let by_id: HashMap<Id, &Part> = project.parts.iter().map(|p| (p.id, p)).collect();
    for act in project.parts.iter().filter(|p| is_actuator(&p.def)) {
        let Some((c0, a0)) = pivot_of(project, lib, act) else { continue };
        let mut total = 0.0;
        // (body, ratio, axis point, axis) to visit.
        let mut stack: Vec<(Id, f64, [f32; 3], [f32; 3])> = children.get(&act.id).into_iter().flatten().map(|&c| (c, 1.0, c0, a0)).collect();
        let mut seen: HashSet<Id> = HashSet::new();
        while let Some((id, ratio, c, a)) = stack.pop() {
            if !seen.insert(id) {
                continue;
            }
            let Some(p) = by_id.get(&id) else { continue };
            total += inertia_about(project, lib, p, c, a) * ratio * ratio;
            for &ch in children.get(&id).into_iter().flatten() {
                stack.push((ch, ratio, c, a));
            }
            // Through the mesh to free gears.
            if let Some(&i) = gi_of.get(&id) {
                for &(x, y) in &pairs {
                    let other = if x == i { y } else if y == i { x } else { continue };
                    let o = &g[other];
                    if !o.free || seen.contains(&o.id) {
                        continue;
                    }
                    let r = -ratio * f64::from(g[i].teeth) / f64::from(o.teeth);
                    stack.push((o.id, r, o.center, o.axis));
                }
            }
        }
        out.insert(act.id, total);
    }
    out
}
