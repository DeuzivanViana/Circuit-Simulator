//! Two-layer maze router for boards. It keeps the connectivity the traces of a board
//! describe (which pads belong together), rips the traces up and lays them again on a
//! 0.1 mm grid with real clearances: 45° tracks on the top and bottom copper, plated
//! vias where a track changes layer, SMD pads reachable from the top only. Each net
//! becomes a minimum spanning tree of pad-to-pad tracks. A connection that cannot be
//! routed becomes a bodge wire, like on a real prototype, and is reported.

use std::cmp::Ordering;
use std::collections::{BinaryHeap, HashMap};

use cs_library::Library;

use crate::drc::{board_pads, dist_point_seg, CopperPad, VIA_DIAMETER};
use crate::model::{Id, PadRef, Project, Trace, Wire};

#[derive(Debug, Clone, Copy)]
pub struct RouteOptions {
    /// Track width (mm).
    pub width: f32,
    /// Copper-to-copper clearance (mm).
    pub clearance: f32,
    /// Routing grid (mm).
    pub grid: f32,
    /// Allow the bottom layer and vias.
    pub two_layers: bool,
}

impl Default for RouteOptions {
    fn default() -> Self {
        Self { width: 0.25, clearance: 0.15, grid: 0.1, two_layers: true }
    }
}

#[derive(Debug, Clone, Default)]
pub struct RouteReport {
    pub routed: usize,
    pub vias: usize,
    /// Connections that became bodge wires: (pad, pad).
    pub failed: Vec<(PadRef, PadRef)>,
    pub length_mm: f32,
}

const FREE: i32 = -1;
const BLOCK: i32 = -2;

struct Grid {
    nx: usize,
    ny: usize,
    g: f32,
    x0: f32,
    y0: f32,
    occ: [Vec<i32>; 2],
}

impl Grid {
    fn idx(&self, i: usize, j: usize) -> usize {
        j * self.nx + i
    }
    fn center(&self, i: usize, j: usize) -> [f32; 2] {
        [self.x0 + (i as f32 + 0.5) * self.g, self.y0 + (j as f32 + 0.5) * self.g]
    }
    fn cell_of(&self, p: [f32; 2]) -> (usize, usize) {
        let i = ((p[0] - self.x0) / self.g).floor().clamp(0.0, (self.nx - 1) as f32) as usize;
        let j = ((p[1] - self.y0) / self.g).floor().clamp(0.0, (self.ny - 1) as f32) as usize;
        (i, j)
    }
    /// Claim every cell whose centre is within `r` of the shape (distance function
    /// `d`, bounding box `lo..hi`) for net `net` on `layer`.
    fn mark(&mut self, layer: usize, lo: [f32; 2], hi: [f32; 2], r: f32, net: i32, d: &dyn Fn([f32; 2]) -> f32) {
        let (i0, j0) = self.cell_of([lo[0] - r, lo[1] - r]);
        let (i1, j1) = self.cell_of([hi[0] + r, hi[1] + r]);
        for j in j0..=j1 {
            for i in i0..=i1 {
                if d(self.center(i, j)) <= r {
                    let k = self.idx(i, j);
                    let o = &mut self.occ[layer][k];
                    if *o == FREE {
                        *o = net;
                    } else if *o != net {
                        *o = BLOCK;
                    }
                }
            }
        }
    }
    fn mark_segment(&mut self, layer: usize, a: [f32; 2], b: [f32; 2], r: f32, net: i32) {
        let lo = [a[0].min(b[0]), a[1].min(b[1])];
        let hi = [a[0].max(b[0]), a[1].max(b[1])];
        self.mark(layer, lo, hi, r, net, &|p| dist_point_seg(p, a, b).0);
    }
    fn ok(&self, layer: usize, k: usize, net: i32) -> bool {
        let o = self.occ[layer][k];
        o == FREE || o == net
    }
}

#[derive(PartialEq)]
struct Node {
    f: f32,
    k: usize,
    layer: u8,
}
impl Eq for Node {}
impl PartialOrd for Node {
    fn partial_cmp(&self, o: &Self) -> Option<Ordering> {
        Some(self.cmp(o))
    }
}
impl Ord for Node {
    fn cmp(&self, o: &Self) -> Ordering {
        o.f.total_cmp(&self.f)
    }
}

const DIRS: [(i32, i32); 8] = [(1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)];

/// Route the connections of board `board`. Existing traces on it define the nets and
/// are replaced. Returns what happened.
pub fn autoroute(project: &mut Project, lib: &Library, board: Id, opt: RouteOptions) -> RouteReport {
    let mut report = RouteReport::default();
    let Some(b) = project.board(board).cloned() else { return report };
    if b.is_breadboard() {
        return report;
    }
    let pads = board_pads(project, lib, &b);
    let pad_ix: HashMap<PadRef, usize> = pads.iter().enumerate().map(|(i, p)| (p.pad.clone(), i)).collect();

    // Nets from the current traces (and earlier bodge wires on this board).
    let mut parent: Vec<usize> = (0..pads.len()).collect();
    fn find(p: &mut [usize], mut x: usize) -> usize {
        while p[x] != x {
            p[x] = p[p[x]];
            x = p[x];
        }
        x
    }
    let mut keep = Vec::new();
    for t in std::mem::take(&mut project.traces) {
        if t.board != board {
            keep.push(t);
            continue;
        }
        if let (Some(&a), Some(&c)) = (pad_ix.get(&t.a), pad_ix.get(&t.b)) {
            let (ra, rc) = (find(&mut parent, a), find(&mut parent, c));
            parent[ra] = rc;
        }
    }
    project.traces = keep;
    let bodge = |w: &Wire| w.awg >= 28 && pad_ix.contains_key(&w.a) && pad_ix.contains_key(&w.b);
    for w in project.wires.iter().filter(|w| bodge(w)) {
        let (a, c) = (pad_ix[&w.a], pad_ix[&w.b]);
        let (ra, rc) = (find(&mut parent, a), find(&mut parent, c));
        parent[ra] = rc;
    }
    project.wires.retain(|w| !bodge(w));
    let mut groups: std::collections::BTreeMap<usize, Vec<usize>> = std::collections::BTreeMap::new();
    for i in 0..pads.len() {
        let r = find(&mut parent, i);
        groups.entry(r).or_default().push(i);
    }
    // Net id per pad: the group root for connected pads, a unique id for lone pads.
    let net_of: Vec<i32> = (0..pads.len()).map(|i| find(&mut parent, i) as i32).collect();

    // Minimum spanning tree edges of every net (Prim on pad distance).
    let mut edges: Vec<(usize, usize, f32)> = Vec::new();
    for members in groups.values().filter(|m| m.len() > 1) {
        let mut inside = vec![members[0]];
        let mut rest: Vec<usize> = members[1..].to_vec();
        while !rest.is_empty() {
            let mut best = (0, 0, f32::MAX);
            for (ri, &r) in rest.iter().enumerate() {
                for &q in &inside {
                    let d = (pads[r].pos[0] - pads[q].pos[0]).hypot(pads[r].pos[1] - pads[q].pos[1]);
                    if d < best.2 {
                        best = (ri, q, d);
                    }
                }
            }
            let r = rest.swap_remove(best.0);
            edges.push((best.1, r, best.2));
            inside.push(r);
        }
    }
    edges.sort_by(|a, b| a.2.total_cmp(&b.2));

    // Rip-up and retry: failed connections go first on the next pass.
    let mut best: Option<(Vec<Trace>, Vec<(usize, usize)>, usize)> = None;
    let mut order = edges.clone();
    for _pass in 0..4 {
        let (traces, failed, vias) = route_pass(&b, &pads, &net_of, &order, opt);
        let better = best.as_ref().map_or(true, |(_, f, _)| failed.len() < f.len());
        if better {
            best = Some((traces, failed.clone(), vias));
        }
        if failed.is_empty() {
            break;
        }
        let failed_set: Vec<(usize, usize)> = failed.clone();
        let mut next: Vec<(usize, usize, f32)> = order.iter().filter(|e| failed_set.contains(&(e.0, e.1))).copied().collect();
        next.extend(order.iter().filter(|e| !failed_set.contains(&(e.0, e.1))).copied());
        order = next;
    }
    let (traces, failed, vias) = best.unwrap_or_default();
    report.routed = traces.len();
    report.vias = vias;
    for t in &traces {
        let pts: Vec<[f32; 2]> = std::iter::once(pads[pad_ix[&t.a]].pos).chain(t.points.iter().copied()).chain(std::iter::once(pads[pad_ix[&t.b]].pos)).collect();
        report.length_mm += pts.windows(2).map(|w| (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1])).sum::<f32>();
    }
    project.traces.extend(traces);
    for (a, c) in failed {
        let (pa, pc) = (pads[a].pad.clone(), pads[c].pad.clone());
        // 30 AWG Kynar wire soldered on the pads.
        project.wires.push(Wire { a: pa.clone(), b: pc.clone(), color: [70, 120, 220], awg: 30 });
        report.failed.push((pa, pc));
    }
    report
}

fn route_pass(b: &crate::model::Board, pads: &[CopperPad], net_of: &[i32], edges: &[(usize, usize, f32)], opt: RouteOptions) -> (Vec<Trace>, Vec<(usize, usize)>, usize) {
    let g = opt.grid;
    let nx = (b.size[0] / g).ceil() as usize;
    let ny = (b.size[1] / g).ceil() as usize;
    let mut grid = Grid { nx, ny, g, x0: -b.size[0] * 0.5, y0: -b.size[1] * 0.5, occ: [vec![FREE; nx * ny], vec![FREE; nx * ny]] };
    let hw = opt.width * 0.5;
    // Keep-out along the board edge and around mounting holes.
    let edge = hw + 0.3;
    for j in 0..ny {
        for i in 0..nx {
            let c = grid.center(i, j);
            if c[0] < grid.x0 + edge || c[0] > -grid.x0 - edge || c[1] < grid.y0 + edge || c[1] > -grid.y0 - edge {
                let k = grid.idx(i, j);
                grid.occ[0][k] = BLOCK;
                grid.occ[1][k] = BLOCK;
            }
        }
    }
    for h in &b.holes {
        for l in 0..2 {
            let c = [h[0], h[1]];
            grid.mark(l, c, c, h[2] * 0.5 + opt.clearance + hw, BLOCK, &|p| (p[0] - c[0]).hypot(p[1] - c[1]));
        }
    }
    // Pads: their copper plus clearance belongs to their net.
    for (pi, p) in pads.iter().enumerate() {
        let r = opt.clearance + hw;
        let reach = p.reach();
        for l in 0..2u8 {
            if p.on_layer(l) {
                let lo = [p.pos[0] - reach, p.pos[1] - reach];
                let hi = [p.pos[0] + reach, p.pos[1] + reach];
                grid.mark(l as usize, lo, hi, r, net_of[pi], &|q| p.dist(q));
            }
        }
    }
    // Pad interiors always belong to their own net (fine-pitch pads overlap zones).
    let pad_cells: Vec<Vec<(usize, u8)>> = pads
        .iter()
        .map(|p| {
            let mut v = Vec::new();
            let reach = p.reach();
            let (i0, j0) = grid.cell_of([p.pos[0] - reach, p.pos[1] - reach]);
            let (i1, j1) = grid.cell_of([p.pos[0] + reach, p.pos[1] + reach]);
            for j in j0..=j1 {
                for i in i0..=i1 {
                    if p.dist(grid.center(i, j)) <= 0.0 {
                        for l in 0..2u8 {
                            if p.on_layer(l) {
                                v.push((grid.idx(i, j), l));
                            }
                        }
                    }
                }
            }
            if v.is_empty() {
                let (i, j) = grid.cell_of(p.pos);
                v.push((grid.idx(i, j), 0));
                if p.tht {
                    v.push((grid.idx(i, j), 1));
                }
            }
            v
        })
        .collect();
    for (pi, cells) in pad_cells.iter().enumerate() {
        for &(k, l) in cells {
            grid.occ[l as usize][k] = net_of[pi];
        }
    }

    let via_extra = (VIA_DIAMETER * 0.5 - hw).max(0.0);
    let via_cells = (via_extra / g).ceil() as i32;
    let via_cost = 18.0 * g;
    let layers = if opt.two_layers { 2 } else { 1 };
    let n = nx * ny;
    let mut traces = Vec::new();
    let mut failed = Vec::new();
    let mut vias_total = 0;
    let mut gcost = vec![f32::MAX; n * 2];
    let mut from = vec![u32::MAX; n * 2];
    let mut touched: Vec<usize> = Vec::new();

    for &(a, c, _) in edges {
        let net = net_of[a];
        // Reset the search arrays touched by the previous search.
        for &t in &touched {
            gcost[t] = f32::MAX;
            from[t] = u32::MAX;
        }
        touched.clear();
        let target: std::collections::HashSet<(usize, u8)> = pad_cells[c].iter().copied().collect();
        let goal = pads[c].pos;
        let h = |k: usize| {
            let (i, j) = (k % nx, k / nx);
            let p = grid.center(i, j);
            let (dx, dy) = ((p[0] - goal[0]).abs(), (p[1] - goal[1]).abs());
            dx.max(dy) + (std::f32::consts::SQRT_2 - 1.0) * dx.min(dy)
        };
        let mut heap = BinaryHeap::new();
        for &(k, l) in &pad_cells[a] {
            if (l as usize) < layers {
                let s = l as usize * n + k;
                gcost[s] = 0.0;
                touched.push(s);
                heap.push(Node { f: h(k), k, layer: l });
            }
        }
        let via_ok = |grid: &Grid, k: usize| -> bool {
            let (i, j) = ((k % nx) as i32, (k / nx) as i32);
            for dj in -via_cells..=via_cells {
                for di in -via_cells..=via_cells {
                    let (ii, jj) = (i + di, j + dj);
                    if ii < 0 || jj < 0 || ii >= nx as i32 || jj >= ny as i32 {
                        return false;
                    }
                    if ((di * di + dj * dj) as f32).sqrt() * g > via_extra + g * 0.5 {
                        continue;
                    }
                    let kk = jj as usize * nx + ii as usize;
                    if !grid.ok(0, kk, net) || !grid.ok(1, kk, net) {
                        return false;
                    }
                }
            }
            true
        };
        let mut found: Option<usize> = None;
        let mut expanded = 0usize;
        while let Some(Node { k, layer, .. }) = heap.pop() {
            let s = layer as usize * n + k;
            if target.contains(&(k, layer)) {
                found = Some(s);
                break;
            }
            expanded += 1;
            if expanded > 600_000 {
                break;
            }
            let gc = gcost[s];
            let (i, j) = ((k % nx) as i32, (k / nx) as i32);
            // Direction we arrived from (for a small bend penalty).
            let prev = from[s];
            let pdir = if prev != u32::MAX && (prev as usize) % n != k {
                let pk = prev as usize % n;
                Some(((i - (pk % nx) as i32).signum(), (j - (pk / nx) as i32).signum()))
            } else {
                None
            };
            for &(di, dj) in &DIRS {
                let (ii, jj) = (i + di, j + dj);
                if ii < 0 || jj < 0 || ii >= nx as i32 || jj >= ny as i32 {
                    continue;
                }
                let kk = jj as usize * nx + ii as usize;
                let l = layer as usize;
                if !grid.ok(l, kk, net) {
                    continue;
                }
                let diag = di != 0 && dj != 0;
                if diag && (!grid.ok(l, j as usize * nx + ii as usize, net) || !grid.ok(l, jj as usize * nx + i as usize, net)) {
                    continue;
                }
                let mut step = if diag { g * std::f32::consts::SQRT_2 } else { g };
                if pdir.is_some_and(|d| d != (di, dj)) {
                    step += g * 0.6;
                }
                // Prefer the top layer slightly (fewer vias, SMD pads are there).
                if layer == 1 {
                    step *= 1.05;
                }
                let ns = l * n + kk;
                let ng = gc + step;
                if ng < gcost[ns] {
                    if gcost[ns] == f32::MAX {
                        touched.push(ns);
                    }
                    gcost[ns] = ng;
                    from[ns] = s as u32;
                    heap.push(Node { f: ng + h(kk), k: kk, layer });
                }
            }
            if layers == 2 && via_ok(&grid, k) {
                let ol = 1 - layer;
                let ns = ol as usize * n + k;
                let ng = gc + via_cost;
                if ng < gcost[ns] {
                    if gcost[ns] == f32::MAX {
                        touched.push(ns);
                    }
                    gcost[ns] = ng;
                    from[ns] = s as u32;
                    heap.push(Node { f: ng + h(k), k, layer: ol });
                }
            }
        }
        let Some(end) = found else {
            failed.push((a, c));
            continue;
        };
        // Back-track: (cell, layer) from the goal to the start.
        let mut path = vec![end];
        let mut cur = end;
        while from[cur] != u32::MAX {
            cur = from[cur] as usize;
            path.push(cur);
        }
        path.reverse();
        // Corner points with their layers; a via is a repeated cell on another layer.
        let cells: Vec<(usize, u8)> = path.iter().map(|&s| (s % n, (s / n) as u8)).collect();
        let pos = |k: usize| grid.center(k % nx, k / nx);
        let mut pts: Vec<[f32; 2]> = Vec::new();
        let mut layers_v: Vec<u8> = Vec::new();
        let mut vias = Vec::new();
        let mut cur_layer = cells[0].1;
        // First cell (inside pad a), so the stub from the pad centre stays in the pad.
        pts.push(pos(cells[0].0));
        layers_v.push(cur_layer);
        for w in 0..cells.len() {
            let (k, l) = cells[w];
            if l != cur_layer {
                // Via at this cell: corner point here, segment layer switches.
                if pts.last() != Some(&pos(k)) {
                    pts.push(pos(k));
                    layers_v.push(cur_layer);
                }
                vias.push(pos(k));
                cur_layer = l;
                continue;
            }
            if w + 1 < cells.len() && cells[w + 1].1 == l && w > 0 {
                let (k0, k1) = (cells[w - 1].0, cells[w + 1].0);
                let d0 = (((k % nx) as i32 - (k0 % nx) as i32), ((k / nx) as i32 - (k0 / nx) as i32));
                let d1 = (((k1 % nx) as i32 - (k % nx) as i32), ((k1 / nx) as i32 - (k / nx) as i32));
                if d0 != d1 && d0 != (0, 0) && d1 != (0, 0) {
                    pts.push(pos(k));
                    layers_v.push(cur_layer);
                }
            }
        }
        let last = pos(cells[cells.len() - 1].0);
        if pts.last() != Some(&last) {
            pts.push(last);
            layers_v.push(cur_layer);
        }
        // Segment layers: one per segment of [pad a, pts.., pad b]; layers_v[i] is the
        // layer of the segment ending at pts[i], the last entry the final stub.
        layers_v.push(cur_layer);
        let trace = Trace { board: b.id, a: pads[a].pad.clone(), b: pads[c].pad.clone(), width: opt.width, points: pts.clone(), layers: layers_v.clone() };
        // Claim the copper for this net.
        let full: Vec<[f32; 2]> = std::iter::once(pads[a].pos).chain(pts.iter().copied()).chain(std::iter::once(pads[c].pos)).collect();
        for (si, w) in full.windows(2).enumerate() {
            let l = layers_v.get(si).copied().unwrap_or(0) as usize;
            grid.mark_segment(l, w[0], w[1], opt.width + opt.clearance, net);
        }
        for v in &vias {
            for l in 0..2 {
                let c0 = *v;
                grid.mark(l, c0, c0, VIA_DIAMETER * 0.5 + opt.clearance + hw, net, &|p| (p[0] - c0[0]).hypot(p[1] - c0[1]));
            }
        }
        vias_total += vias.len();
        traces.push(trace);
    }
    (traces, failed, vias_total)
}
