//! Thin helpers over the raylib C API (`raylib::ffi`): math types, colours and
//! coordinate conversion between the project (Z-up, millimetres) and raylib (Y-up).

use std::ffi::CString;

pub use raylib::ffi;
pub use raylib::ffi::{Color, Vector2 as V2, Vector3 as V3};

pub fn v2(x: f32, y: f32) -> V2 {
    V2 { x, y }
}
pub fn v3(x: f32, y: f32, z: f32) -> V3 {
    V3 { x, y, z }
}
pub const fn rgba(r: u8, g: u8, b: u8, a: u8) -> Color {
    Color { r, g, b, a }
}

/// Project (X, Y, Z-up) to raylib (x, y-up, z).
pub fn to_rl(p: [f32; 3]) -> V3 {
    v3(p[0], p[2], -p[1])
}
/// raylib to project coordinates.
pub fn from_rl(v: V3) -> [f32; 3] {
    [v.x, -v.z, v.y]
}

pub fn add3(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}
pub fn sub3(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
pub fn scale3(a: [f32; 3], s: f32) -> [f32; 3] {
    [a[0] * s, a[1] * s, a[2] * s]
}
pub fn dot3(a: [f32; 3], b: [f32; 3]) -> f32 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
pub fn cross3(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}
pub fn len3(a: [f32; 3]) -> f32 {
    dot3(a, a).sqrt()
}
pub fn norm3(a: [f32; 3]) -> [f32; 3] {
    let l = len3(a).max(1e-9);
    scale3(a, 1.0 / l)
}

/// 4×4 matrix, column major (OpenGL / raylib convention).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Mat4(pub [f32; 16]);

impl Mat4 {
    pub const IDENTITY: Mat4 = Mat4([1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0]);

    pub fn translate(t: [f32; 3]) -> Self {
        let mut m = Self::IDENTITY;
        m.0[12] = t[0];
        m.0[13] = t[1];
        m.0[14] = t[2];
        m
    }
    pub fn scale(s: [f32; 3]) -> Self {
        let mut m = Self::IDENTITY;
        m.0[0] = s[0];
        m.0[5] = s[1];
        m.0[10] = s[2];
        m
    }
    pub fn rot_z(a: f32) -> Self {
        let (s, c) = a.sin_cos();
        let mut m = Self::IDENTITY;
        m.0[0] = c;
        m.0[1] = s;
        m.0[4] = -s;
        m.0[5] = c;
        m
    }
    pub fn rot_x(a: f32) -> Self {
        let (s, c) = a.sin_cos();
        let mut m = Self::IDENTITY;
        m.0[5] = c;
        m.0[6] = s;
        m.0[9] = -s;
        m.0[10] = c;
        m
    }
    pub fn rot_y(a: f32) -> Self {
        let (s, c) = a.sin_cos();
        let mut m = Self::IDENTITY;
        m.0[0] = c;
        m.0[2] = -s;
        m.0[8] = s;
        m.0[10] = c;
        m
    }
    /// Rotation about an arbitrary unit axis.
    pub fn rot_axis(axis: [f32; 3], a: f32) -> Self {
        let [x, y, z] = norm3(axis);
        let (s, c) = a.sin_cos();
        let t = 1.0 - c;
        Mat4([
            t * x * x + c,
            t * x * y + s * z,
            t * x * z - s * y,
            0.0,
            t * x * y - s * z,
            t * y * y + c,
            t * y * z + s * x,
            0.0,
            t * x * z + s * y,
            t * y * z - s * x,
            t * z * z + c,
            0.0,
            0.0,
            0.0,
            0.0,
            1.0,
        ])
    }
    /// Basis from three column vectors and an origin.
    pub fn basis(x: [f32; 3], y: [f32; 3], z: [f32; 3], o: [f32; 3]) -> Self {
        Mat4([x[0], x[1], x[2], 0.0, y[0], y[1], y[2], 0.0, z[0], z[1], z[2], 0.0, o[0], o[1], o[2], 1.0])
    }
    /// `self * other` (apply `other` first).
    pub fn mul(&self, o: &Mat4) -> Mat4 {
        let a = &self.0;
        let b = &o.0;
        let mut r = [0.0f32; 16];
        for c in 0..4 {
            for row in 0..4 {
                r[c * 4 + row] = a[row] * b[c * 4] + a[4 + row] * b[c * 4 + 1] + a[8 + row] * b[c * 4 + 2] + a[12 + row] * b[c * 4 + 3];
            }
        }
        Mat4(r)
    }
    pub fn point(&self, p: [f32; 3]) -> [f32; 3] {
        let m = &self.0;
        [m[0] * p[0] + m[4] * p[1] + m[8] * p[2] + m[12], m[1] * p[0] + m[5] * p[1] + m[9] * p[2] + m[13], m[2] * p[0] + m[6] * p[1] + m[10] * p[2] + m[14]]
    }
    /// Project Z-up space to raylib Y-up space.
    pub fn z_to_y_up() -> Mat4 {
        Mat4([1.0, 0.0, 0.0, 0.0, 0.0, 0.0, -1.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0])
    }
    pub fn to_ffi(&self) -> ffi::Matrix {
        let m = &self.0;
        ffi::Matrix { m0: m[0], m1: m[1], m2: m[2], m3: m[3], m4: m[4], m5: m[5], m6: m[6], m7: m[7], m8: m[8], m9: m[9], m10: m[10], m11: m[11], m12: m[12], m13: m[13], m14: m[14], m15: m[15] }
    }
}

pub fn cstr(s: &str) -> CString {
    CString::new(s.replace('\0', "")).unwrap_or_default()
}
