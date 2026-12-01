//! Visual theme: black-derived monochrome greys with a single teal accent.

use crate::gfx::{rgba, Color};

pub const BG0: Color = rgba(9, 10, 12, 255);
pub const BG1: Color = rgba(15, 17, 20, 246);
pub const BG2: Color = rgba(22, 25, 29, 255);
pub const BG3: Color = rgba(31, 35, 41, 255);
pub const BG4: Color = rgba(42, 47, 55, 255);
pub const LINE: Color = rgba(44, 49, 57, 255);
pub const TEXT: Color = rgba(228, 231, 235, 255);
pub const TEXT_FAINT: Color = rgba(92, 99, 109, 255);
/// The accent: a calm teal that sits well on near-black.
pub const ACCENT: Color = rgba(46, 214, 194, 255);
pub const ACCENT_DIM: Color = rgba(26, 120, 110, 255);
pub const ACCENT_BG: Color = rgba(18, 52, 50, 255);

/// Fog / horizon colour of the 3D environment.
pub const SKY: [f32; 3] = [0.050, 0.055, 0.065];

/// Flight mode (open field): haze colour (linear) and the matching sky (sRGB).
pub const HAZE: [f32; 3] = [0.30, 0.40, 0.53];
pub const SKY_OUTDOOR: Color = rgba(150, 171, 193, 255);
