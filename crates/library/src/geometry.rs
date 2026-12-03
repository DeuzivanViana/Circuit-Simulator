//! Footprints (copper pads) and 3D bodies in real millimetres, plus builders for the
//! standard IPC / JEDEC packages.
//!
//! Local coordinates: X to the right, Y away from the viewer on the board plane, Z up
//! from the top copper surface. The component origin is the footprint centre.

use serde::{Deserialize, Serialize};

pub const MIL: f32 = 0.0254;
pub const PITCH_100MIL: f32 = 2.54;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum PadShape {
    Round,
    Rect,
    Oval,
}

/// A copper pad (SMD) or plated through hole.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Pad {
    /// Pin number as printed in the datasheet ("1", "2", ... or "A", "K").
    pub name: String,
    /// Function name shown in the UI ("VCC", "PB5", "Anode").
    pub label: String,
    pub pos: [f32; 2],
    pub size: [f32; 2],
    pub shape: PadShape,
    /// Drill diameter for through-hole pads.
    pub drill: Option<f32>,
    /// Height of the wire attachment point above the board (instrument terminals).
    #[serde(default)]
    pub z: f32,
}

impl Pad {
    pub fn tht(name: impl Into<String>, label: impl Into<String>, x: f32, y: f32, dia: f32, drill: f32) -> Self {
        Self { name: name.into(), label: label.into(), pos: [x, y], size: [dia, dia], shape: PadShape::Round, drill: Some(drill), z: 0.0 }
    }
    pub fn smd(name: impl Into<String>, label: impl Into<String>, x: f32, y: f32, w: f32, h: f32) -> Self {
        Self { name: name.into(), label: label.into(), pos: [x, y], size: [w, h], shape: PadShape::Rect, drill: None, z: 0.0 }
    }
    /// Terminal that floats at height `z` (binding posts, cable ends).
    pub fn terminal(name: impl Into<String>, label: impl Into<String>, x: f32, y: f32, z: f32, dia: f32) -> Self {
        Self { name: name.into(), label: label.into(), pos: [x, y], size: [dia, dia], shape: PadShape::Round, drill: None, z }
    }
    pub fn square(mut self) -> Self {
        self.shape = PadShape::Rect;
        self
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Shape {
    Box,
    Cylinder,
    /// Half sphere sitting on its flat face (LED lens tops, buttons).
    Dome,
    /// Detailed mesh from `assets/models/<model>.glb` (made in Blender by
    /// tools/blender/make_models.py), authored in footprint coordinates. `center` and
    /// `size` are its bounding box, moved by the same offset as the model.
    Model,
    /// Involute spur gear along Z: `size` = [tip diameter, tip diameter, face width],
    /// `model` = tooth count.
    Gear,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Axis {
    X,
    Y,
    Z,
}

/// Surface appearance, mapped to PBR parameters by the renderer.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum Material {
    Plastic([u8; 3]),
    /// Black IC moulding compound.
    Epoxy,
    Ceramic([u8; 3]),
    Metal { color: [u8; 3], roughness: f32 },
    Tin,
    Copper,
    Gold,
    /// Translucent coloured lens that glows with the LED current.
    Lens([u8; 3]),
    /// Cylinder with colour bands (resistor colour code). Bands are (position 0..1, colour).
    Bands { base: [u8; 3], bands: Vec<(f32, [u8; 3])> },
    /// Emissive display surface (OLED).
    Screen,
    Pcb([u8; 3]),
    Rubber([u8; 3]),
}

impl Material {
    pub const BLACK_PLASTIC: Material = Material::Plastic([28, 28, 30]);
    pub const WHITE_PLASTIC: Material = Material::Plastic([225, 222, 210]);
    pub const STEEL: Material = Material::Metal { color: [170, 172, 176], roughness: 0.35 };
    pub const ALUMINIUM: Material = Material::Metal { color: [200, 202, 205], roughness: 0.45 };
}

/// Animation / interaction role of a primitive.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Tag {
    None,
    /// Moves down while a push button is pressed.
    Actuator,
    /// Rotates with a potentiometer position (around Z).
    Knob,
    /// Slides with a switch position (along X).
    Slider,
    /// Rotates with a motor shaft (around Z).
    Rotor,
    /// Servo horn (rotates with the servo angle).
    Horn,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Primitive {
    pub shape: Shape,
    pub center: [f32; 3],
    /// Box: full extents. Cylinder: [diameter, diameter, length] with length along `axis`.
    /// Dome: [diameter, diameter, height].
    pub size: [f32; 3],
    pub axis: Axis,
    pub material: Material,
    pub tag: Tag,
    /// Text printed on the top face (chip marking).
    pub label: Option<String>,
    /// Model name for [`Shape::Model`].
    #[serde(default)]
    pub model: Option<String>,
}

impl Primitive {
    pub fn cuboid(center: [f32; 3], size: [f32; 3], material: Material) -> Self {
        Self { shape: Shape::Box, center, size, axis: Axis::Z, material, tag: Tag::None, label: None, model: None }
    }
    pub fn cylinder(center: [f32; 3], axis: Axis, diameter: f32, length: f32, material: Material) -> Self {
        Self { shape: Shape::Cylinder, center, size: [diameter, diameter, length], axis, material, tag: Tag::None, label: None, model: None }
    }
    pub fn dome(base_center: [f32; 3], diameter: f32, height: f32, material: Material) -> Self {
        Self { shape: Shape::Dome, center: base_center, size: [diameter, diameter, height], axis: Axis::Z, material, tag: Tag::None, label: None, model: None }
    }
    /// A generated model placed with its origin at `offset` (footprint coordinates).
    /// An unknown model name gives a 1 mm box at the offset.
    pub fn model(name: &str, offset: [f32; 3], fallback: Material) -> Self {
        let (c, size) = crate::models::bbox(name).unwrap_or(([0.0; 3], [1.0; 3]));
        Self { shape: Shape::Model, center: [c[0] + offset[0], c[1] + offset[1], c[2] + offset[2]], size, axis: Axis::Z, material: fallback, tag: Tag::None, label: None, model: Some(name.to_string()) }
    }
    /// Offset of a model primitive (where its origin goes).
    pub fn model_offset(&self) -> [f32; 3] {
        let (c, _) = self.model.as_deref().and_then(crate::models::bbox).unwrap_or(([0.0; 3], [1.0; 3]));
        [self.center[0] - c[0], self.center[1] - c[1], self.center[2] - c[2]]
    }
    pub fn tagged(mut self, tag: Tag) -> Self {
        self.tag = tag;
        self
    }
    pub fn labeled(mut self, label: impl Into<String>) -> Self {
        self.label = Some(label.into());
        self
    }
}

/// Physical description of a placed part.
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
pub struct Footprint {
    pub pads: Vec<Pad>,
    pub body: Vec<Primitive>,
    /// Courtyard extents (mm) used for picking and overlap checks.
    pub courtyard: [f32; 2],
    /// For modules: this component is itself a small PCB (e.g. OLED breakout).
    pub is_module: bool,
}

impl Footprint {
    pub fn height(&self) -> f32 {
        self.body.iter().map(|p| p.center[2] + p.size[2] * 0.5).fold(0.0, f32::max)
    }
    pub fn pad(&self, name: &str) -> Option<&Pad> {
        self.pads.iter().find(|p| p.name == name)
    }
}

// ---------------------------------------------------------------------------------------
// Lead helpers
// ---------------------------------------------------------------------------------------

/// Straight vertical THT lead from the board up to `top` (and 2 mm below the board).
pub fn vertical_lead(x: f32, y: f32, top: f32, d: f32, mat: Material) -> Primitive {
    let bottom = -2.2;
    Primitive::cylinder([x, y, (top + bottom) * 0.5], Axis::Z, d, top - bottom, mat)
}

/// Square header post.
pub fn square_post(x: f32, y: f32, z0: f32, z1: f32) -> Primitive {
    Primitive::cuboid([x, y, (z0 + z1) * 0.5], [0.64, 0.64, z1 - z0], Material::Gold)
}

// ---------------------------------------------------------------------------------------
// Package builders
// ---------------------------------------------------------------------------------------

/// SMD chip resistor / capacitor dimensions (EIA size code).
pub fn chip_dims(code: &str) -> (f32, f32, f32, [f32; 2], f32) {
    // (length, width, height, pad size [x, y], pad centre offset)
    match code {
        "0402" => (1.0, 0.5, 0.35, [0.6, 0.6], 0.5),
        "0603" => (1.6, 0.8, 0.45, [0.9, 0.95], 0.8),
        "0805" => (2.0, 1.25, 0.5, [1.0, 1.45], 0.95),
        "1206" => (3.2, 1.6, 0.55, [1.15, 1.8], 1.5),
        "1210" => (3.2, 2.5, 0.55, [1.15, 2.7], 1.5),
        "2512" => (6.4, 3.2, 0.6, [1.4, 3.4], 3.0),
        // Moulded diode packages (DO-214AC and SOD-123 land patterns).
        "SMA" => (4.3, 2.6, 2.1, [1.7, 2.3], 2.0),
        "SOD-123" => (2.7, 1.6, 1.1, [0.9, 1.2], 1.65),
        _ => (2.0, 1.25, 0.5, [1.0, 1.45], 0.95),
    }
}

/// Two-terminal SMD chip. `top` is the body colour (black for resistors, beige for MLCC).
pub fn chip_smd(code: &str, top: Material, labels: [&str; 2], marking: Option<String>) -> Footprint {
    let (l, w, h, pad, off) = chip_dims(code);
    let cap = (l * 0.18).max(0.2);
    let mut body = vec![
        Primitive::cuboid([0.0, 0.0, h * 0.5], [l - 2.0 * cap, w, h], top),
        Primitive::cuboid([-(l - cap) * 0.5, 0.0, h * 0.5], [cap, w, h], Material::Tin),
        Primitive::cuboid([(l - cap) * 0.5, 0.0, h * 0.5], [cap, w, h], Material::Tin),
    ];
    if let Some(m) = marking {
        body[0].label = Some(m);
    }
    Footprint {
        pads: vec![Pad::smd("1", labels[0], -off, 0.0, pad[0], pad[1]), Pad::smd("2", labels[1], off, 0.0, pad[0], pad[1])],
        body,
        courtyard: [l + pad[0] + 0.4, pad[1].max(w) + 0.4],
        is_module: false,
    }
}

/// Axial through-hole part lying flat (resistor, DO-41 diode...).
pub fn axial(body_len: f32, body_dia: f32, pitch: f32, lead_dia: f32, body: Material, labels: [&str; 2]) -> Footprint {
    let zc = body_dia * 0.5 + 0.3;
    let half = pitch * 0.5;
    let mut prims = vec![Primitive::cylinder([0.0, 0.0, zc], Axis::X, body_dia, body_len, body)];
    for s in [-1.0f32, 1.0] {
        let inner = body_len * 0.5;
        prims.push(Primitive::cylinder([s * (inner + half) * 0.5, 0.0, zc], Axis::X, lead_dia, half - inner + lead_dia * 0.5, Material::Tin));
        prims.push(vertical_lead(s * half, 0.0, zc, lead_dia, Material::Tin));
    }
    let pad = (lead_dia + 0.8).max(1.6);
    Footprint {
        pads: vec![Pad::tht("1", labels[0], -half, 0.0, pad, lead_dia + 0.3), Pad::tht("2", labels[1], half, 0.0, pad, lead_dia + 0.3)],
        body: prims,
        courtyard: [pitch + pad, body_dia.max(pad) + 0.5],
        is_module: false,
    }
}

/// Radial electrolytic capacitor standing upright.
pub fn radial_can(dia: f32, height: f32, pitch: f32, sleeve: [u8; 3], labels: [&str; 2]) -> Footprint {
    let lift = 0.5;
    let body = vec![
        Primitive::cylinder([0.0, 0.0, lift + height * 0.5], Axis::Z, dia, height, Material::Plastic(sleeve)),
        // Negative polarity stripe.
        Primitive::cuboid([dia * 0.42, 0.0, lift + height * 0.5], [dia * 0.18, dia * 0.35, height * 0.98], Material::Plastic([200, 200, 205])),
        Primitive::cylinder([0.0, 0.0, lift + height + 0.05], Axis::Z, dia * 0.92, 0.1, Material::ALUMINIUM),
        vertical_lead(-pitch * 0.5, 0.0, lift, 0.5, Material::Tin),
        vertical_lead(pitch * 0.5, 0.0, lift, 0.5, Material::Tin),
    ];
    Footprint {
        pads: vec![Pad::tht("1", labels[0], -pitch * 0.5, 0.0, 1.6, 0.8).square(), Pad::tht("2", labels[1], pitch * 0.5, 0.0, 1.6, 0.8)],
        body,
        courtyard: [dia + 0.5, dia + 0.5],
        is_module: false,
    }
}

/// Ceramic disc capacitor (THT).
pub fn ceramic_disc(dia: f32, pitch: f32, marking: String, labels: [&str; 2]) -> Footprint {
    let z = 2.5 + dia * 0.5;
    let body = vec![
        Primitive::cylinder([0.0, 0.0, z], Axis::Y, dia, 2.5, Material::Ceramic([214, 150, 60])).labeled(marking),
        vertical_lead(-pitch * 0.5, 0.0, z - dia * 0.3, 0.5, Material::Tin),
        vertical_lead(pitch * 0.5, 0.0, z - dia * 0.3, 0.5, Material::Tin),
    ];
    Footprint {
        pads: vec![Pad::tht("1", labels[0], -pitch * 0.5, 0.0, 1.6, 0.8), Pad::tht("2", labels[1], pitch * 0.5, 0.0, 1.6, 0.8)],
        body,
        courtyard: [dia + 1.0, 3.5],
        is_module: false,
    }
}

/// DIP package (300 mil). `labels[i]` is the function of pin i+1.
pub fn dip(labels: &[&str], marking: &str) -> Footprint {
    let n = labels.len();
    let half = n / 2;
    let row = 7.62;
    let len = half as f32 * PITCH_100MIL + 0.3;
    let lift = 0.5;
    let h = 3.3;
    let mut body = vec![
        Primitive::cuboid([0.0, 0.0, lift + h * 0.5], [len, 6.35, h], Material::Epoxy).labeled(marking),
        // Pin 1 dimple.
        Primitive::cylinder([-len * 0.5 + 1.2, -2.0, lift + h], Axis::Z, 0.9, 0.06, Material::Plastic([12, 12, 12])),
        // Notch.
        Primitive::cylinder([-len * 0.5, 0.0, lift + h], Axis::Z, 1.6, 0.08, Material::Plastic([10, 10, 10])),
    ];
    let mut pads = Vec::new();
    for i in 0..n {
        let (x, y) = if i < half {
            (-(half as f32 - 1.0) * PITCH_100MIL * 0.5 + i as f32 * PITCH_100MIL, -row * 0.5)
        } else {
            let j = i - half;
            ((half as f32 - 1.0) * PITCH_100MIL * 0.5 - j as f32 * PITCH_100MIL, row * 0.5)
        };
        let mut pad = Pad::tht((i + 1).to_string(), labels[i], x, y, 1.6, 0.8);
        if i == 0 {
            pad = pad.square();
        }
        pads.push(pad);
        // Leg: shoulder + vertical part.
        let ys = y.signum();
        body.push(Primitive::cuboid([x, y - ys * 0.35, lift + 1.0], [0.5, 0.8, 0.3], Material::Tin));
        body.push(Primitive::cuboid([x, y, (lift + 1.0 - 2.2) * 0.5], [0.46, 0.25, lift + 1.0 + 2.2], Material::Tin));
    }
    Footprint { pads, body, courtyard: [len + 1.0, row + 2.0], is_module: false }
}

/// SOIC package (1.27 mm pitch, 3.9 mm body).
pub fn soic(labels: &[&str], marking: &str) -> Footprint {
    let n = labels.len();
    let half = n / 2;
    let len = half as f32 * 1.27 + 0.6;
    let mut body = vec![
        Primitive::cuboid([0.0, 0.0, 0.1 + 0.7], [len, 3.9, 1.4], Material::Epoxy).labeled(marking),
        Primitive::cylinder([-len * 0.5 + 0.8, -1.1, 1.5], Axis::Z, 0.6, 0.04, Material::Plastic([12, 12, 12])),
    ];
    let mut pads = Vec::new();
    for i in 0..n {
        let (x, side) = if i < half {
            (-(half as f32 - 1.0) * 1.27 * 0.5 + i as f32 * 1.27, -1.0f32)
        } else {
            let j = i - half;
            ((half as f32 - 1.0) * 1.27 * 0.5 - j as f32 * 1.27, 1.0)
        };
        pads.push(Pad::smd((i + 1).to_string(), labels[i], x, side * 2.7, 0.6, 1.55));
        body.push(Primitive::cuboid([x, side * 2.45, 0.45], [0.42, 1.1, 0.2], Material::Tin));
        body.push(Primitive::cuboid([x, side * 2.95, 0.1], [0.42, 0.6, 0.2], Material::Tin));
    }
    Footprint { pads, body, courtyard: [len + 0.6, 7.0], is_module: false }
}

/// Square quad flat package (TQFP). `labels` counter-clockwise from pin 1 (left side, top).
pub fn tqfp(labels: &[&str], body_size: f32, pitch: f32, marking: &str) -> Footprint {
    let n = labels.len();
    let per = n / 4;
    let span = (per as f32 - 1.0) * pitch;
    let pad_off = body_size * 0.5 + 1.0;
    let mut body = vec![
        Primitive::cuboid([0.0, 0.0, 0.1 + 0.5], [body_size, body_size, 1.0], Material::Epoxy).labeled(marking),
        Primitive::cylinder([-body_size * 0.5 + 1.0, body_size * 0.5 - 1.0, 1.1], Axis::Z, 0.7, 0.04, Material::Plastic([12, 12, 12])),
    ];
    let mut pads = Vec::new();
    for i in 0..n {
        let side = i / per;
        let k = i % per;
        let t = -span * 0.5 + k as f32 * pitch;
        // Side 0: left (x-), going toward -y; 1: bottom (y-), toward +x; 2: right, toward +y; 3: top, toward -x.
        let (x, y, horizontal) = match side {
            0 => (-pad_off, -t, true),
            1 => (t, -pad_off, false),
            2 => (pad_off, t, true),
            _ => (-t, pad_off, false),
        };
        let (pw, ph) = if horizontal { (1.5, pitch * 0.55) } else { (pitch * 0.55, 1.5) };
        pads.push(Pad::smd((i + 1).to_string(), labels[i], x, y, pw, ph));
        let (lx, ly) = if horizontal { (x * 0.92, y) } else { (x, y * 0.92) };
        let lsize = if horizontal { [1.0, 0.37, 0.15] } else { [0.37, 1.0, 0.15] };
        body.push(Primitive::cuboid([lx, ly, 0.2], lsize, Material::Tin));
    }
    Footprint { pads, body, courtyard: [body_size + 3.6, body_size + 3.6], is_module: false }
}

/// TO-92 (inline leads, 1.27 mm pitch). Labels for pins 1..3.
pub fn to92(labels: [&str; 3], marking: &str) -> Footprint {
    to92_pitch(labels, marking, 1.27)
}

/// TO-92 with its leads formed out to `pitch` (2.54 mm: the "formed leads" ammo-pack
/// option that drops straight into a breadboard or 0.1" perfboard).
pub fn to92_pitch(labels: [&str; 3], marking: &str, pitch: f32) -> Footprint {
    let lift = 3.0;
    let mut body = vec![
        Primitive::cylinder([0.0, 0.35, lift + 2.25], Axis::Z, 4.8, 4.5, Material::Epoxy),
        Primitive::cuboid([0.0, -0.9, lift + 2.25], [4.6, 1.8, 4.5], Material::Epoxy).labeled(marking),
    ];
    let mut pads = Vec::new();
    for (i, l) in labels.iter().enumerate() {
        let x = (i as f32 - 1.0) * pitch;
        pads.push(Pad::tht((i + 1).to_string(), *l, x, 0.0, 1.05, 0.6));
        if pitch > 1.5 {
            // Leads leave the body at 1.27 mm and are kinked out to the wider pitch.
            let x0 = (i as f32 - 1.0) * 1.27;
            body.push(vertical_lead(x, 0.0, 1.2, 0.45, Material::Tin));
            body.push(Primitive::cuboid([(x + x0) * 0.5, 0.0, 1.6], [(x - x0).abs() + 0.45, 0.45, 0.8], Material::Tin));
            body.push(Primitive::cuboid([x0, 0.0, 2.5], [0.45, 0.45, 1.0], Material::Tin));
        } else {
            body.push(vertical_lead(x, 0.0, lift, 0.45, Material::Tin));
        }
    }
    Footprint { pads, body, courtyard: [pitch * 2.0 + 2.6, 5.2], is_module: false }
}

/// TO-220 standing vertically. Labels for pins 1..3.
pub fn to220(labels: [&str; 3], marking: &str) -> Footprint {
    let lift = 3.0;
    let mut body = vec![
        Primitive::cuboid([0.0, 0.0, lift + 4.6], [10.0, 4.5, 9.2], Material::Epoxy).labeled(marking),
        Primitive::cuboid([0.0, 1.6, lift + 9.2 + 3.1], [10.0, 1.3, 6.2], Material::Tin),
        Primitive::cylinder([0.0, 1.6, lift + 9.2 + 3.0], Axis::Y, 3.6, 1.4, Material::Plastic([20, 20, 20])),
    ];
    let mut pads = Vec::new();
    for (i, l) in labels.iter().enumerate() {
        let x = (i as f32 - 1.0) * 2.54;
        pads.push(Pad::tht((i + 1).to_string(), *l, x, 0.0, 1.9, 1.1).square());
        body.push(Primitive::cuboid([x, 0.0, (lift - 2.2) * 0.5], [0.8, 0.5, lift + 2.2], Material::Tin));
    }
    pads[0].shape = PadShape::Rect;
    for p in pads.iter_mut().skip(1) {
        p.shape = PadShape::Oval;
    }
    Footprint { pads, body, courtyard: [10.6, 5.0], is_module: false }
}

/// SOT-23 (3 pins: 1 bottom-left, 2 bottom-right, 3 top).
pub fn sot23(labels: [&str; 3], marking: &str) -> Footprint {
    let body = vec![
        Primitive::cuboid([0.0, 0.0, 0.1 + 0.5], [2.9, 1.3, 1.0], Material::Epoxy).labeled(marking),
        Primitive::cuboid([-0.95, -0.95, 0.15], [0.4, 0.6, 0.15], Material::Tin),
        Primitive::cuboid([0.95, -0.95, 0.15], [0.4, 0.6, 0.15], Material::Tin),
        Primitive::cuboid([0.0, 0.95, 0.15], [0.4, 0.6, 0.15], Material::Tin),
    ];
    let pads = vec![
        Pad::smd("1", labels[0], -0.95, -1.1, 0.6, 0.9),
        Pad::smd("2", labels[1], 0.95, -1.1, 0.6, 0.9),
        Pad::smd("3", labels[2], 0.0, 1.1, 0.6, 0.9),
    ];
    Footprint { pads, body, courtyard: [3.4, 3.2], is_module: false }
}

/// SOT-223 (pins 1-3 in a row, tab = pin 4 opposite).
pub fn sot223(labels: [&str; 4], marking: &str) -> Footprint {
    let mut body = vec![
        Primitive::cuboid([0.0, 0.0, 0.1 + 0.8], [6.5, 3.5, 1.6], Material::Epoxy).labeled(marking),
        Primitive::cuboid([0.0, 2.6, 0.2], [3.0, 1.6, 0.25], Material::Tin),
    ];
    let mut pads = Vec::new();
    for i in 0..3 {
        let x = (i as f32 - 1.0) * 2.3;
        pads.push(Pad::smd((i + 1).to_string(), labels[i], x, -3.15, 0.95, 2.0));
        body.push(Primitive::cuboid([x, -2.4, 0.2], [0.7, 1.4, 0.25], Material::Tin));
    }
    pads.push(Pad::smd("4", labels[3], 0.0, 3.15, 3.3, 2.0));
    Footprint { pads, body, courtyard: [7.2, 8.2], is_module: false }
}

/// Pin header (male) or socket (female), `rows` × `cols`, 2.54 mm pitch.
pub fn header(cols: usize, rows: usize, female: bool, labels: &[String]) -> Footprint {
    let w = cols as f32 * PITCH_100MIL;
    let d = rows as f32 * PITCH_100MIL;
    let mut body = Vec::new();
    let mut pads = Vec::new();
    if female {
        body.push(Primitive::cuboid([0.0, 0.0, 4.25], [w, d, 8.5], Material::BLACK_PLASTIC));
    } else {
        body.push(Primitive::cuboid([0.0, 0.0, 1.25], [w, d, 2.5], Material::BLACK_PLASTIC));
    }
    let mut idx = 0;
    for c in 0..cols {
        for r in 0..rows {
            let x = -w * 0.5 + PITCH_100MIL * (c as f32 + 0.5);
            let y = -d * 0.5 + PITCH_100MIL * (r as f32 + 0.5);
            let name = (idx + 1).to_string();
            let label = labels.get(idx).cloned().unwrap_or_else(|| name.clone());
            let mut pad = Pad::tht(name, label, x, y, 1.7, 1.0);
            if idx == 0 {
                pad = pad.square();
            }
            pads.push(pad);
            if female {
                body.push(Primitive::cuboid([x, y, 8.52], [1.0, 1.0, 0.05], Material::Plastic([5, 5, 5])));
                body.push(Primitive::cuboid([x, y, -1.5], [0.64, 0.64, 3.0], Material::Gold));
            } else {
                body.push(square_post(x, y, -3.0, 8.5));
            }
            idx += 1;
        }
    }
    Footprint { pads, body, courtyard: [w + 0.2, d + 0.2], is_module: false }
}

/// Resistor colour code colours (0..9, gold, silver).
pub fn color_code(digit: i32) -> [u8; 3] {
    match digit {
        0 => [20, 20, 20],
        1 => [120, 70, 30],
        2 => [200, 30, 30],
        3 => [235, 120, 20],
        4 => [235, 210, 30],
        5 => [40, 160, 60],
        6 => [40, 80, 200],
        7 => [140, 60, 180],
        8 => [128, 128, 128],
        9 => [245, 245, 245],
        -1 => [212, 175, 55],
        -2 => [192, 192, 196],
        _ => [255, 0, 255],
    }
}

/// Colour bands for a resistance value and tolerance (4 bands for ≥2 %, 5 bands below).
pub fn resistor_bands(value: f64, tolerance_pct: f64) -> Vec<[u8; 3]> {
    let digits = if tolerance_pct < 2.0 { 3 } else { 2 };
    if value <= 0.0 {
        return vec![color_code(0)];
    }
    let mut exp = value.log10().floor() as i32 - (digits - 1);
    let mut mant = (value / 10f64.powi(exp)).round() as i64;
    if mant >= 10i64.pow(digits as u32) {
        mant /= 10;
        exp += 1;
    }
    let mut bands = Vec::new();
    let s = format!("{:0width$}", mant, width = digits as usize);
    for ch in s.chars() {
        bands.push(color_code(ch.to_digit(10).unwrap() as i32));
    }
    bands.push(match exp {
        -2 => color_code(-2),
        -1 => color_code(-1),
        e if (0..=9).contains(&e) => color_code(e),
        _ => color_code(0),
    });
    let tol = if tolerance_pct <= 0.1 {
        color_code(7)
    } else if tolerance_pct <= 0.5 {
        color_code(5)
    } else if tolerance_pct <= 1.0 {
        color_code(1)
    } else if tolerance_pct <= 2.0 {
        color_code(2)
    } else if tolerance_pct <= 5.0 {
        color_code(-1)
    } else {
        color_code(-2)
    };
    bands.push(tol);
    bands
}

/// SMD resistor marking (3 digit for 5 %, 4 digit for 1 %).
pub fn smd_marking(value: f64, tolerance_pct: f64) -> String {
    let digits = if tolerance_pct < 2.0 { 3 } else { 2 };
    if value < 10f64.powi(digits - 1) {
        let s = format!("{value}");
        return s.replace('.', "R");
    }
    let exp = value.log10().floor() as i32 - (digits - 1);
    let mant = (value / 10f64.powi(exp)).round() as i64;
    format!("{mant}{exp}")
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bands_4k7() {
        let b = resistor_bands(4700.0, 5.0);
        assert_eq!(b, vec![color_code(4), color_code(7), color_code(2), color_code(-1)]);
        let b = resistor_bands(10_000.0, 1.0);
        assert_eq!(b, vec![color_code(1), color_code(0), color_code(0), color_code(2), color_code(1)]);
    }

    #[test]
    fn markings() {
        assert_eq!(smd_marking(4700.0, 5.0), "472");
        assert_eq!(smd_marking(10_000.0, 1.0), "1002");
    }

    #[test]
    fn dip8_pin_positions() {
        let f = dip(&["1", "2", "3", "4", "5", "6", "7", "8"], "X");
        assert_eq!(f.pads.len(), 8);
        // Pin 1 and pin 8 face each other across the 7.62 mm row spacing.
        assert!((f.pads[0].pos[0] - f.pads[7].pos[0]).abs() < 1e-4);
        assert!((f.pads[7].pos[1] - f.pads[0].pos[1] - 7.62).abs() < 1e-4);
    }
}

/// A micro-B USB cable plugged into a receptacle whose mouth is at `mouth` (centre of
/// the opening) and faces the negative `axis` direction (X or Y): metal insert,
/// overmould, strain relief and a length of cable.
pub fn usb_micro_plug(mouth: [f32; 3], axis: Axis) -> Vec<Primitive> {
    let at = |d: f32| match axis {
        Axis::X => [mouth[0] - d, mouth[1], mouth[2]],
        _ => [mouth[0], mouth[1] - d, mouth[2]],
    };
    // (length along the cable, width across, height).
    let bx = |d: f32, len: f32, w: f32, h: f32, m: Material| {
        let size = match axis {
            Axis::X => [len, w, h],
            _ => [w, len, h],
        };
        Primitive::cuboid(at(d + len * 0.5), size, m)
    };
    let dark = Material::Plastic([34, 34, 36]);
    vec![
        bx(0.0, 1.4, 6.6, 1.7, Material::STEEL),
        bx(1.4, 15.0, 10.6, 6.4, dark.clone()),
        Primitive::cylinder(at(16.4 + 4.0), axis, 5.2, 8.0, dark.clone()),
        Primitive::cylinder(at(24.4 + 17.5), axis, 3.6, 35.0, dark),
    ]
}
