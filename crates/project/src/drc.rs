//! Design-rule check of the copper on each board. Tracks live on the top or bottom
//! copper layer; SMD pads are on the top only, through-hole pads and vias on both.
//! Two features of different nets on the same layer that touch or overlap are a short
//! on a real board, and the netlist turns every violation into a low-resistance link,
//! so the simulation shows what a board made from the layout would actually do.

use cs_library::{Library, PadShape};

use crate::model::{footprint_of, Board, Id, PadRef, Project, Trace};

/// Copper-to-copper spacing below which two features are treated as touching (mm).
/// Fabs need about 0.13 mm; closer than this the etch would bridge them.
pub const MIN_GAP: f32 = 0.05;
/// Plated via: copper ring diameter and drill (mm).
pub const VIA_DIAMETER: f32 = 0.6;
pub const VIA_DRILL: f32 = 0.3;

#[derive(Debug, Clone, PartialEq)]
pub enum ViolationKind {
    /// Two tracks (or vias) touch or cross on the same layer.
    TraceTrace,
    /// A track or via runs over (or touches) the pad of another net.
    TracePad,
    /// Pads of two parts overlap (parts placed on top of each other).
    PadPad,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Violation {
    pub board: Id,
    pub kind: ViolationKind,
    /// A pad on each side of the short (an end of each trace, or the foreign pad).
    pub a: PadRef,
    pub b: PadRef,
    /// Where it happens (board-local, mm).
    pub at: [f32; 2],
}

/// A copper pad of a part soldered on a board, in board coordinates.
#[derive(Debug, Clone)]
pub struct CopperPad {
    pub pad: PadRef,
    pub pos: [f32; 2],
    /// Half extents in the pad's own frame (radius twice for round pads).
    pub half: [f32; 2],
    /// Rotation of the pad frame (rad).
    pub angle: f32,
    pub round: bool,
    /// Through-hole: copper on both layers.
    pub tht: bool,
}

impl CopperPad {
    /// Signed distance from `p` to the pad edge (negative inside).
    pub fn dist(&self, p: [f32; 2]) -> f32 {
        let (dx, dy) = (p[0] - self.pos[0], p[1] - self.pos[1]);
        if self.round {
            return (dx * dx + dy * dy).sqrt() - self.half[0];
        }
        let (s, c) = self.angle.sin_cos();
        let (lx, ly) = ((dx * c + dy * s).abs() - self.half[0], (-dx * s + dy * c).abs() - self.half[1]);
        if lx <= 0.0 && ly <= 0.0 {
            lx.max(ly)
        } else {
            (lx.max(0.0).powi(2) + ly.max(0.0).powi(2)).sqrt()
        }
    }

    pub fn on_layer(&self, layer: u8) -> bool {
        self.tht || layer == 0
    }

    /// Radius of the circle enclosing the pad.
    pub fn reach(&self) -> f32 {
        (self.half[0] * self.half[0] + self.half[1] * self.half[1]).sqrt()
    }
}

/// Copper pads of the parts on `board` (terminals of free-standing modules excluded).
pub fn board_pads(project: &Project, lib: &Library, board: &Board) -> Vec<CopperPad> {
    let mut pads = Vec::new();
    for part in project.parts.iter().filter(|p| p.placement.board == Some(board.id)) {
        let Some(fp) = footprint_of(lib, part) else { continue };
        let angle = part.placement.rotation_deg.to_radians();
        let (s, c) = angle.sin_cos();
        for pad in &fp.pads {
            if pad.z > 0.5 && pad.drill.is_none() {
                continue;
            }
            let pos = [part.placement.pos[0] + pad.pos[0] * c - pad.pos[1] * s, part.placement.pos[1] + pad.pos[0] * s + pad.pos[1] * c];
            let round = pad.shape == PadShape::Round;
            let half = if round { [pad.size[0].max(pad.size[1]) * 0.5; 2] } else { [pad.size[0] * 0.5, pad.size[1] * 0.5] };
            pads.push(CopperPad { pad: PadRef::new(part.id, pad.name.clone()), pos, half, angle, round, tht: pad.drill.is_some() });
        }
    }
    pads
}

/// Polyline of a trace in board coordinates: pad a, route points, pad b.
pub fn trace_points(project: &Project, lib: &Library, board: &Board, t: &Trace) -> Option<Vec<[f32; 2]>> {
    let (a, b) = (project.pad_world(lib, &t.a)?, project.pad_world(lib, &t.b)?);
    let (la, lb) = (board.to_local(a), board.to_local(b));
    let mut pts = vec![[la[0], la[1]]];
    pts.extend(t.points.iter().copied());
    pts.push([lb[0], lb[1]]);
    Some(pts)
}

pub fn dist_point_seg(p: [f32; 2], a: [f32; 2], b: [f32; 2]) -> (f32, [f32; 2]) {
    let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
    let l2 = dx * dx + dy * dy;
    let t = if l2 > 0.0 { (((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / l2).clamp(0.0, 1.0) } else { 0.0 };
    let q = [a[0] + dx * t, a[1] + dy * t];
    (((p[0] - q[0]).powi(2) + (p[1] - q[1]).powi(2)).sqrt(), q)
}

fn cross(o: [f32; 2], a: [f32; 2], b: [f32; 2]) -> f32 {
    (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
}

/// Smallest distance between two segments, and a point near the closest approach.
pub fn dist_seg_seg(a0: [f32; 2], a1: [f32; 2], b0: [f32; 2], b1: [f32; 2]) -> (f32, [f32; 2]) {
    let (d1, d2, d3, d4) = (cross(b0, b1, a0), cross(b0, b1, a1), cross(a0, a1, b0), cross(a0, a1, b1));
    if ((d1 > 0.0 && d2 < 0.0) || (d1 < 0.0 && d2 > 0.0)) && ((d3 > 0.0 && d4 < 0.0) || (d3 < 0.0 && d4 > 0.0)) {
        let t = d1 / (d1 - d2);
        return (0.0, [a0[0] + (a1[0] - a0[0]) * t, a0[1] + (a1[1] - a0[1]) * t]);
    }
    [dist_point_seg(a0, b0, b1), dist_point_seg(a1, b0, b1), dist_point_seg(b0, a0, a1), dist_point_seg(b1, a0, a1)]
        .into_iter()
        .min_by(|x, y| x.0.total_cmp(&y.0))
        .unwrap()
}

/// Distance from a segment to the edge of a pad (≤ 0 when it enters the pad).
fn seg_pad(a: [f32; 2], b: [f32; 2], p: &CopperPad) -> (f32, [f32; 2]) {
    let (d, q) = dist_point_seg(p.pos, a, b);
    if p.round {
        return (d - p.half[0], q);
    }
    if d > p.reach() + 1.0 {
        return (d - p.reach(), q);
    }
    let n = ((((b[0] - a[0]).powi(2) + (b[1] - a[1]).powi(2)).sqrt() / 0.02) as usize).clamp(1, 20000);
    let mut best = (f32::MAX, q);
    for i in 0..=n {
        let t = i as f32 / n as f32;
        let s = [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t];
        let dd = p.dist(s);
        if dd < best.0 {
            best = (dd, s);
        }
    }
    best
}

/// One copper feature of a track: a segment on a layer, or a via (both layers).
struct Feature {
    a: [f32; 2],
    b: [f32; 2],
    half: f32,
    /// None: via (both layers).
    layer: Option<u8>,
}

/// Check every board. `net_of` gives the net index of a pad before any DRC short.
pub fn check(project: &Project, lib: &Library, net_of: &dyn Fn(&PadRef) -> Option<usize>) -> Vec<Violation> {
    let mut out = Vec::new();
    for board in project.boards.iter().filter(|b| !b.is_breadboard()) {
        let mut tracks: Vec<(PadRef, PadRef, Vec<Feature>)> = Vec::new();
        for t in project.traces.iter().filter(|t| t.board == board.id) {
            let Some(pts) = trace_points(project, lib, board, t) else { continue };
            let mut f = Vec::new();
            for (i, w) in pts.windows(2).enumerate() {
                f.push(Feature { a: w[0], b: w[1], half: t.width * 0.5, layer: Some(t.layer(i)) });
            }
            for i in t.vias() {
                let p = t.points[i];
                f.push(Feature { a: p, b: p, half: VIA_DIAMETER * 0.5, layer: None });
            }
            tracks.push((t.a.clone(), t.b.clone(), f));
        }
        if tracks.is_empty() {
            continue;
        }
        let pads = board_pads(project, lib, board);
        let same_layer = |x: Option<u8>, y: Option<u8>| x.is_none() || y.is_none() || x == y;
        // Track against track.
        for i in 0..tracks.len() {
            for j in i + 1..tracks.len() {
                let (ti, tj) = (&tracks[i], &tracks[j]);
                let (ni, nj) = (net_of(&ti.0), net_of(&tj.0));
                if ni.is_some() && ni == nj {
                    continue;
                }
                let mut hit = None;
                'seg: for a in &ti.2 {
                    for b in &tj.2 {
                        if !same_layer(a.layer, b.layer) {
                            continue;
                        }
                        let (d, q) = dist_seg_seg(a.a, a.b, b.a, b.b);
                        if d < a.half + b.half + MIN_GAP {
                            hit = Some(q);
                            break 'seg;
                        }
                    }
                }
                if let Some(at) = hit {
                    out.push(Violation { board: board.id, kind: ViolationKind::TraceTrace, a: ti.0.clone(), b: tj.0.clone(), at });
                }
            }
        }
        // Pad against pad (different parts, different nets, a shared layer).
        for i in 0..pads.len() {
            for j in i + 1..pads.len() {
                let (p, q) = (&pads[i], &pads[j]);
                if p.pad.part == q.pad.part {
                    continue;
                }
                let d = (p.pos[0] - q.pos[0]).hypot(p.pos[1] - q.pos[1]);
                if d > p.reach() + q.reach() + MIN_GAP {
                    continue;
                }
                let (np, nq) = (net_of(&p.pad), net_of(&q.pad));
                if np.is_some() && np == nq {
                    continue;
                }
                // Sample the outline of each pad against the other.
                let touch = |a: &CopperPad, b: &CopperPad| -> Option<[f32; 2]> {
                    let (s, c) = a.angle.sin_cos();
                    for k in 0..=16 {
                        let t = k as f32 / 16.0 * std::f32::consts::TAU;
                        let (ux, uy) = if a.round { (t.cos() * a.half[0], t.sin() * a.half[0]) } else { ((t.cos() * 1.5).clamp(-1.0, 1.0) * a.half[0], (t.sin() * 1.5).clamp(-1.0, 1.0) * a.half[1]) };
                        let w = [a.pos[0] + ux * c - uy * s, a.pos[1] + ux * s + uy * c];
                        if b.dist(w) < MIN_GAP {
                            return Some(w);
                        }
                    }
                    (b.dist(a.pos) < MIN_GAP).then_some(a.pos)
                };
                if let Some(at) = touch(p, q).or_else(|| touch(q, p)) {
                    out.push(Violation { board: board.id, kind: ViolationKind::PadPad, a: p.pad.clone(), b: q.pad.clone(), at });
                }
            }
        }
        // Track against foreign pads.
        for t in &tracks {
            let nt = net_of(&t.0);
            for p in &pads {
                if p.pad == t.0 || p.pad == t.1 || (nt.is_some() && net_of(&p.pad) == nt) {
                    continue;
                }
                for f in &t.2 {
                    if f.layer.is_some_and(|l| !p.on_layer(l)) {
                        continue;
                    }
                    let (d, q) = seg_pad(f.a, f.b, p);
                    if d < f.half + MIN_GAP {
                        out.push(Violation { board: board.id, kind: ViolationKind::TracePad, a: t.0.clone(), b: p.pad.clone(), at: q });
                        break;
                    }
                }
            }
        }
    }
    out
}
