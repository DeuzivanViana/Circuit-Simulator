//! Solderless breadboards. The plastic body is a board (group) in the project; this
//! component is the set of spring contacts inside it. Every hole is a pad, and holes
//! that share a metal clip are joined by [`strip_of`] during netlist extraction. Pins of
//! parts placed on the breadboard that land on a hole are connected to it geometrically.

use crate::*;

/// Hole pitch (mm).
pub const PITCH: f32 = 2.54;
/// Height of the plastic body (mm).
pub const THICKNESS: f32 = 8.5;

/// Breadboard sizes, by tie-point count.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Layout {
    pub tie_points: u16,
    /// Terminal-strip columns (each column holds two 5-hole clips: a-e and f-j).
    pub columns: usize,
    /// Holes per power rail (0 = no rails).
    pub rail_holes: usize,
    /// Body outline (mm).
    pub size: [f32; 2],
    /// Which power-rail pairs are attached (real rails peel off: two boards with the
    /// inner rails removed hold a wide module such as the ESP32 DevKit).
    pub top_rail: bool,
    pub bottom_rail: bool,
    /// Offset of the hole lattice from the body centre along y (non-zero when one rail
    /// pair is removed and the body is shorter on that side).
    pub y_shift: f32,
}

/// Sizes. "-T" keeps only the top rail pair, "-B" only the bottom one.
pub const SIZES: [&str; 5] = ["830", "830-T", "830-B", "400", "170"];

/// Distance from row a / j to the body edge when no rail is attached on that side.
const EDGE_NO_RAIL: f32 = 3.53;

pub fn layout(size: &str) -> Layout {
    let (base, suffix) = size.split_once('-').unwrap_or((size, ""));
    let mut l = match base {
        "400" => Layout { tie_points: 400, columns: 30, rail_holes: 25, size: [82.6, 54.6], top_rail: true, bottom_rail: true, y_shift: 0.0 },
        "170" => Layout { tie_points: 170, columns: 17, rail_holes: 0, size: [46.0, 35.0], top_rail: false, bottom_rail: false, y_shift: 0.0 },
        _ => Layout { tie_points: 830, columns: 63, rail_holes: 50, size: [165.1, 54.6], top_rail: true, bottom_rail: true, y_shift: 0.0 },
    };
    if l.rail_holes > 0 && (suffix == "T" || suffix == "B") {
        let full = l.size[1] * 0.5;
        let short = 13.97 + EDGE_NO_RAIL;
        l.size[1] = full + short;
        // Keep the body centred on the board origin: move the holes towards the side
        // that lost its rail.
        let shift = (full - short) * 0.5;
        if suffix == "T" {
            l.bottom_rail = false;
            l.y_shift = -shift;
        } else {
            l.top_rail = false;
            l.y_shift = shift;
        }
        l.tie_points -= 2 * l.rail_holes as u16;
    }
    l
}

const ROWS: [char; 10] = ['a', 'b', 'c', 'd', 'e', 'f', 'g', 'h', 'i', 'j'];

/// Rail names, from top to bottom, with their y position and polarity colour.
pub fn rails(l: &Layout) -> Vec<(&'static str, f32, bool)> {
    if l.rail_holes == 0 {
        return Vec::new();
    }
    // Rows sit on the 1.27 mm-offset grid, rails too (3 pitches beyond row a / j).
    let mut v = Vec::new();
    if l.top_rail {
        v.extend([("T+", 24.13 + l.y_shift, true), ("T-", 21.59 + l.y_shift, false)]);
    }
    if l.bottom_rail {
        v.extend([("B-", -21.59 + l.y_shift, false), ("B+", -24.13 + l.y_shift, true)]);
    }
    v
}

/// Board-local y of row `r` (0 = a .. 9 = j).
pub fn row_y_in(l: &Layout, r: usize) -> f32 {
    row_y(r) + l.y_shift
}

fn row_y(r: usize) -> f32 {
    // a..e above the centre channel, f..j below; e and f are 7.62 mm apart (DIP width).
    if r < 5 {
        3.81 + (4 - r) as f32 * PITCH
    } else {
        -3.81 - (r - 5) as f32 * PITCH
    }
}

fn col_x(l: &Layout, c: usize) -> f32 {
    (c as f32 - (l.columns as f32 - 1.0) * 0.5) * PITCH
}

/// x positions of the rail holes: groups of 5 separated by one empty pitch.
fn rail_xs(l: &Layout) -> Vec<f32> {
    let groups = l.rail_holes / 5;
    let span = groups * 6 - 1;
    // Align the rail holes with the terminal-strip columns.
    let first = ((l.columns - span) / 2) as f32;
    (0..span).filter(|j| j % 6 != 5).map(|j| col_x(l, 0) + (first + j as f32) * PITCH).collect()
}

/// Every hole: (pad name, board-local position).
pub fn holes(size: &str) -> Vec<(String, [f32; 2])> {
    let l = layout(size);
    let mut v = Vec::with_capacity(l.tie_points as usize);
    for c in 0..l.columns {
        for (r, ch) in ROWS.iter().enumerate() {
            v.push((format!("{ch}{}", c + 1), [col_x(&l, c), row_y_in(&l, r)]));
        }
    }
    for (name, y, _) in rails(&l) {
        for (i, x) in rail_xs(&l).into_iter().enumerate() {
            v.push((format!("{name}{}", i + 1), [x, y]));
        }
    }
    v
}

/// The metal clip a hole belongs to: "12L" (a-e of column 12), "12R" (f-j), or a rail
/// name ("T+", "B-"...). Rails run the full length of the board.
pub fn strip_of(pad: &str) -> String {
    for r in ["T+", "T-", "B+", "B-"] {
        if pad.starts_with(r) {
            return r.to_string();
        }
    }
    let mut ch = pad.chars();
    let row = ch.next().unwrap_or('a');
    let col: String = ch.collect();
    if row <= 'e' {
        format!("{col}L")
    } else {
        format!("{col}R")
    }
}

/// Human-readable name of the clip, shown as the pad label.
fn strip_label(pad: &str) -> String {
    let s = strip_of(pad);
    match s.as_str() {
        "T+" | "B+" => format!("{} rail +", if s.starts_with('T') { "Top" } else { "Bottom" }),
        "T-" | "B-" => format!("{} rail -", if s.starts_with('T') { "Top" } else { "Bottom" }),
        _ => {
            let (col, side) = s.split_at(s.len() - 1);
            format!("col {col} {}", if side == "L" { "a-e" } else { "f-j" })
        }
    }
}

/// Name of the rail hole of `rail` ("T+", "B-"...) closest to terminal column `col`
/// (1-based).
pub fn rail_hole(size: &str, rail: &str, col: usize) -> String {
    let x = col_x(&layout(size), col.saturating_sub(1));
    holes(size)
        .into_iter()
        .filter(|(n, _)| n.starts_with(rail))
        .min_by(|a, b| (a.1[0] - x).abs().total_cmp(&(b.1[0] - x).abs()))
        .map(|(n, _)| n)
        .unwrap_or_else(|| format!("{rail}1"))
}

/// Grid origin of the holes (offset of the hole lattice from the board centre).
pub fn grid_origin(size: &str) -> [f32; 2] {
    let l = layout(size);
    [col_x(&l, 0).rem_euclid(PITCH), row_y_in(&l, 0).rem_euclid(PITCH)]
}

pub fn defs() -> Vec<ComponentDef> {
    vec![ComponentDef {
        id: "breadboard",
        name: "Breadboard contacts",
        category: Category::Connector,
        description: "Spring contacts of a solderless breadboard: 5-hole clips on each side of the centre channel and full-length power rails. Added automatically with a breadboard (Add → Breadboard).",
        prefix: "BB",
        params: || vec![ParamSpec::choice("size", "Tie points", &SIZES, "830")],
        footprint: |p| {
            let l = layout(p.s("size"));
            let pads = holes(p.s("size"))
                .into_iter()
                .map(|(name, pos)| {
                    let label = strip_label(&name);
                    // Holes are 0.8 mm square openings with the clip 1.5 mm below.
                    Pad { name, label, pos, size: [1.0, 1.0], shape: PadShape::Rect, drill: Some(0.8), z: 0.0 }
                })
                .collect();
            Footprint { pads, body: Vec::new(), courtyard: l.size, is_module: false }
        },
        build: |_, _| {},
        summary: |p| format!("{} tie points", p.s("size")),
        interaction: Interaction::None,
        free_standing: false,
    }]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn counts_match_the_name() {
        for s in SIZES {
            assert_eq!(holes(s).len(), layout(s).tie_points as usize, "size {s}");
        }
    }

    #[test]
    fn holes_sit_on_one_lattice() {
        for s in SIZES {
            let o = grid_origin(s);
            for (n, p) in holes(s) {
                for k in 0..2 {
                    let f = (p[k] - o[k]) / PITCH;
                    assert!((f - f.round()).abs() < 1e-3, "{s} {n} off grid");
                }
            }
        }
    }

    #[test]
    fn strips() {
        assert_eq!(strip_of("a12"), "12L");
        assert_eq!(strip_of("e12"), "12L");
        assert_eq!(strip_of("f12"), "12R");
        assert_eq!(strip_of("T+7"), "T+");
        assert_eq!(strip_of("B-50"), "B-");
    }
}
