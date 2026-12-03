//! Procedural unit meshes (project Z-up frame) uploaded to the GPU through raylib.

use crate::gfx::ffi;

#[derive(Default)]
struct Builder {
    pos: Vec<f32>,
    nrm: Vec<f32>,
    uv: Vec<f32>,
    idx: Vec<u16>,
}

impl Builder {
    fn vert(&mut self, p: [f32; 3], n: [f32; 3], uv: [f32; 2]) -> u16 {
        self.pos.extend_from_slice(&p);
        self.nrm.extend_from_slice(&n);
        self.uv.extend_from_slice(&uv);
        (self.pos.len() / 3 - 1) as u16
    }
    fn tri(&mut self, a: u16, b: u16, c: u16) {
        self.idx.extend_from_slice(&[a, b, c]);
    }
    fn quad(&mut self, a: u16, b: u16, c: u16, d: u16) {
        self.tri(a, b, c);
        self.tri(a, c, d);
    }

    fn upload(self) -> ffi::Mesh {
        unsafe {
            let mut m: ffi::Mesh = std::mem::zeroed();
            m.vertexCount = (self.pos.len() / 3) as i32;
            m.triangleCount = (self.idx.len() / 3) as i32;
            let copy_f = |v: &[f32]| {
                let p = ffi::MemAlloc((v.len() * 4) as u32) as *mut f32;
                std::ptr::copy_nonoverlapping(v.as_ptr(), p, v.len());
                p
            };
            m.vertices = copy_f(&self.pos);
            m.normals = copy_f(&self.nrm);
            m.texcoords = copy_f(&self.uv);
            let pi = ffi::MemAlloc((self.idx.len() * 2) as u32) as *mut u16;
            std::ptr::copy_nonoverlapping(self.idx.as_ptr(), pi, self.idx.len());
            m.indices = pi;
            ffi::UploadMesh(&mut m, false);
            m
        }
    }
}

/// Unit cube centred at the origin.
pub fn cube() -> ffi::Mesh {
    let mut b = Builder::default();
    let faces: [([f32; 3], [f32; 3], [f32; 3]); 6] = [
        ([1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]),
        ([-1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, 1.0]),
        ([0.0, 1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, 1.0]),
        ([0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]),
        ([0.0, 0.0, 1.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]),
        ([0.0, 0.0, -1.0], [1.0, 0.0, 0.0], [0.0, -1.0, 0.0]),
    ];
    for (n, u, v) in faces {
        let c = [n[0] * 0.5, n[1] * 0.5, n[2] * 0.5];
        let corner = |su: f32, sv: f32| [c[0] + u[0] * su * 0.5 + v[0] * sv * 0.5, c[1] + u[1] * su * 0.5 + v[1] * sv * 0.5, c[2] + u[2] * su * 0.5 + v[2] * sv * 0.5];
        let a = b.vert(corner(-1.0, -1.0), n, [0.0, 1.0]);
        let bb = b.vert(corner(1.0, -1.0), n, [1.0, 1.0]);
        let cc = b.vert(corner(1.0, 1.0), n, [1.0, 0.0]);
        let d = b.vert(corner(-1.0, 1.0), n, [0.0, 0.0]);
        b.quad(a, bb, cc, d);
    }
    b.upload()
}

/// Cylinder of diameter 1 and length 1 along Z, centred at the origin.
pub fn cylinder(seg: usize) -> ffi::Mesh {
    let mut b = Builder::default();
    for i in 0..=seg {
        let t = i as f32 / seg as f32;
        let a = t * std::f32::consts::TAU;
        let (s, c) = a.sin_cos();
        b.vert([c * 0.5, s * 0.5, -0.5], [c, s, 0.0], [t, 1.0]);
        b.vert([c * 0.5, s * 0.5, 0.5], [c, s, 0.0], [t, 0.0]);
    }
    for i in 0..seg as u16 {
        let k = i * 2;
        b.quad(k, k + 2, k + 3, k + 1);
    }
    for (z, nz) in [(0.5f32, 1.0f32), (-0.5, -1.0)] {
        let center = b.vert([0.0, 0.0, z], [0.0, 0.0, nz], [0.5, 0.5]);
        let first = b.pos.len() as u16 / 3;
        for i in 0..=seg {
            let a = i as f32 / seg as f32 * std::f32::consts::TAU;
            let (s, c) = a.sin_cos();
            b.vert([c * 0.5, s * 0.5, z], [0.0, 0.0, nz], [0.5 + c * 0.5, 0.5 - s * 0.5]);
        }
        for i in 0..seg as u16 {
            if nz > 0.0 {
                b.tri(center, first + i, first + i + 1);
            } else {
                b.tri(center, first + i + 1, first + i);
            }
        }
    }
    b.upload()
}

/// Hemisphere of diameter 1 sitting on z = 0, height 0.5.
pub fn dome(seg: usize, rings: usize) -> ffi::Mesh {
    let mut b = Builder::default();
    for r in 0..=rings {
        let phi = r as f32 / rings as f32 * std::f32::consts::FRAC_PI_2;
        let (sp, cp) = phi.sin_cos();
        for i in 0..=seg {
            let a = i as f32 / seg as f32 * std::f32::consts::TAU;
            let (s, c) = a.sin_cos();
            let n = [c * cp, s * cp, sp];
            b.vert([n[0] * 0.5, n[1] * 0.5, n[2] * 0.5], n, [i as f32 / seg as f32, r as f32 / rings as f32]);
        }
    }
    let w = (seg + 1) as u16;
    for r in 0..rings as u16 {
        for i in 0..seg as u16 {
            let a = r * w + i;
            b.quad(a, a + 1, a + w + 1, a + w);
        }
    }
    let center = b.vert([0.0, 0.0, 0.0], [0.0, 0.0, -1.0], [0.5, 0.5]);
    let first = b.pos.len() as u16 / 3;
    for i in 0..=seg {
        let a = i as f32 / seg as f32 * std::f32::consts::TAU;
        let (s, c) = a.sin_cos();
        b.vert([c * 0.5, s * 0.5, 0.0], [0.0, 0.0, -1.0], [0.5, 0.5]);
    }
    for i in 0..seg as u16 {
        b.tri(center, first + i + 1, first + i);
    }
    b.upload()
}

/// Unit quad in the XY plane facing +Z. `flip_v` for render-texture contents.
pub fn quad(flip_v: bool) -> ffi::Mesh {
    let mut b = Builder::default();
    let n = [0.0, 0.0, 1.0];
    let (v0, v1) = if flip_v { (0.0, 1.0) } else { (1.0, 0.0) };
    let a = b.vert([-0.5, -0.5, 0.0], n, [0.0, v0]);
    let bb = b.vert([0.5, -0.5, 0.0], n, [1.0, v0]);
    let c = b.vert([0.5, 0.5, 0.0], n, [1.0, v1]);
    let d = b.vert([-0.5, 0.5, 0.0], n, [0.0, v1]);
    b.quad(a, bb, c, d);
    b.upload()
}

/// Rounded-rectangle slab (board outline): `w × h` with corner radius `r`, thickness 1
/// (z from -0.5 to 0.5). UVs are in millimetres / 10.
pub fn rounded_slab(w: f32, h: f32, r: f32) -> ffi::Mesh {
    let r = r.clamp(0.0, w.min(h) * 0.5 - 0.01).max(0.0);
    let mut outline: Vec<[f32; 2]> = Vec::new();
    let corners = [(w * 0.5 - r, h * 0.5 - r, 0.0f32), (-w * 0.5 + r, h * 0.5 - r, 90.0), (-w * 0.5 + r, -h * 0.5 + r, 180.0), (w * 0.5 - r, -h * 0.5 + r, 270.0)];
    for (cx, cy, a0) in corners {
        let steps = if r > 0.0 { 6 } else { 0 };
        for k in 0..=steps {
            let a = (a0 + 90.0 * k as f32 / steps.max(1) as f32).to_radians();
            outline.push([cx + r * a.cos(), cy + r * a.sin()]);
        }
    }
    let mut b = Builder::default();
    for (z, nz) in [(0.5f32, 1.0f32), (-0.5, -1.0)] {
        let c = b.vert([0.0, 0.0, z], [0.0, 0.0, nz], [0.0, 0.0]);
        let first = b.pos.len() as u16 / 3;
        for p in &outline {
            b.vert([p[0], p[1], z], [0.0, 0.0, nz], [p[0] / 10.0, p[1] / 10.0]);
        }
        let n = outline.len() as u16;
        for i in 0..n {
            let j = (i + 1) % n;
            if nz > 0.0 {
                b.tri(c, first + i, first + j);
            } else {
                b.tri(c, first + j, first + i);
            }
        }
    }
    let n = outline.len();
    for i in 0..n {
        let p = outline[i];
        let q = outline[(i + 1) % n];
        let d = [q[0] - p[0], q[1] - p[1]];
        let l = (d[0] * d[0] + d[1] * d[1]).sqrt().max(1e-6);
        let nn = [d[1] / l, -d[0] / l, 0.0];
        let a = b.vert([p[0], p[1], -0.5], nn, [0.0, 1.0]);
        let bb = b.vert([q[0], q[1], -0.5], nn, [1.0, 1.0]);
        let c = b.vert([q[0], q[1], 0.5], nn, [1.0, 0.0]);
        let dd = b.vert([p[0], p[1], 0.5], nn, [0.0, 0.0]);
        b.quad(a, bb, c, dd);
    }
    b.upload()
}

/// Smooth tube along a polyline (world coordinates, Z-up) with rounded end caps.
/// Frames are parallel-transported along the path so the surface never twists or
/// shows seams between segments.
pub fn tube(points: &[[f32; 3]], radius: f32, sides: usize) -> ffi::Mesh {
    use crate::gfx::{add3, cross3, dot3, norm3, scale3, sub3};
    let mut b = Builder::default();
    let n = points.len();
    if n < 2 {
        return b.upload();
    }
    let tangent = |i: usize| -> [f32; 3] {
        let (a, c) = (points[i.saturating_sub(1)], points[(i + 1).min(n - 1)]);
        norm3(sub3(c, a))
    };
    // Initial normal: any vector perpendicular to the first tangent.
    let t0 = tangent(0);
    let helper = if t0[2].abs() < 0.9 { [0.0, 0.0, 1.0] } else { [1.0, 0.0, 0.0] };
    let mut normal = norm3(cross3(t0, helper));
    let mut prev_t = t0;
    let mut length = 0.0f32;
    let ring = sides + 1;
    for i in 0..n {
        let t = tangent(i);
        // Parallel transport: remove the component along the new tangent.
        let axis = cross3(prev_t, t);
        if crate::gfx::len3(axis) > 1e-6 {
            normal = norm3(sub3(normal, scale3(t, dot3(normal, t))));
        }
        prev_t = t;
        let binormal = cross3(t, normal);
        if i > 0 {
            length += crate::gfx::len3(sub3(points[i], points[i - 1]));
        }
        for s in 0..=sides {
            let a = s as f32 / sides as f32 * std::f32::consts::TAU;
            let dir = add3(scale3(normal, a.cos()), scale3(binormal, a.sin()));
            b.vert(add3(points[i], scale3(dir, radius)), dir, [s as f32 / sides as f32, length / 10.0]);
        }
    }
    for i in 0..n - 1 {
        for s in 0..sides {
            let a0 = (i * ring + s) as u16;
            let a1 = a0 + 1;
            let b0 = ((i + 1) * ring + s) as u16;
            let b1 = b0 + 1;
            b.quad(a0, b0, b1, a1);
        }
    }
    // Hemispherical caps.
    for (end, sign) in [(0usize, -1.0f32), (n - 1, 1.0)] {
        let t = scale3(tangent(end), sign);
        let c = points[end];
        let first = (end * ring) as u16;
        let rings = 3;
        let mut prev: Vec<u16> = (0..=sides as u16).map(|s| first + s).collect();
        for r in 1..=rings {
            let phi = r as f32 / rings as f32 * std::f32::consts::FRAC_PI_2;
            let mut cur = Vec::with_capacity(sides + 1);
            for s in 0..=sides {
                let base = &b.pos[((first as usize) + s) * 3..((first as usize) + s) * 3 + 3];
                let radial = norm3(sub3([base[0], base[1], base[2]], c));
                let dir = norm3(add3(scale3(radial, phi.cos()), scale3(t, phi.sin())));
                cur.push(b.vert(add3(c, scale3(dir, radius)), dir, [0.0, 0.0]));
            }
            for s in 0..sides {
                if sign > 0.0 {
                    b.quad(prev[s], cur[s], cur[s + 1], prev[s + 1]);
                } else {
                    b.quad(prev[s], prev[s + 1], cur[s + 1], cur[s]);
                }
            }
            prev = cur;
        }
    }
    b.upload()
}

/// Breadboard hole openings at z = 0: `(bevels, openings)`. The bevel ring is flat but
/// carries normals tilted towards the hole, so it shades like a chamfered entry; the
/// openings are the dark squares inside.
pub fn breadboard_holes(holes: &[[f32; 2]], outer: f32, inner: f32) -> (ffi::Mesh, ffi::Mesh) {
    let mut bev = Builder::default();
    let mut open = Builder::default();
    let (o, i) = (outer * 0.5, inner * 0.5);
    let s = std::f32::consts::FRAC_1_SQRT_2;
    for h in holes {
        let [x, y] = *h;
        // Four trapezoids: (outer a, outer b, inner b, inner a, normal).
        let sides: [([f32; 2], [f32; 2], [f32; 2], [f32; 2], [f32; 3]); 4] = [
            ([-o, -o], [o, -o], [i, -i], [-i, -i], [0.0, s, s]),
            ([o, -o], [o, o], [i, i], [i, -i], [-s, 0.0, s]),
            ([o, o], [-o, o], [-i, i], [i, i], [0.0, -s, s]),
            ([-o, o], [-o, -o], [-i, -i], [-i, i], [s, 0.0, s]),
        ];
        for (a, b, c, d, n) in sides {
            let v: Vec<u16> = [a, b, c, d].iter().map(|p| bev.vert([x + p[0], y + p[1], 0.0], n, [0.0, 0.0])).collect();
            bev.quad(v[0], v[1], v[2], v[3]);
        }
        let v: Vec<u16> = [[-i, -i], [i, -i], [i, i], [-i, i]].iter().map(|p| open.vert([x + p[0], y + p[1], 0.0], [0.0, 0.0, 1.0], [0.0, 0.0])).collect();
        open.quad(v[0], v[1], v[2], v[3]);
    }
    (bev.upload(), open.upload())
}

/// Involute spur gear of module 1 with `z` teeth (20° pressure angle), face width 1,
/// centred on the origin along Z. Scale X/Y by the module and Z by the face width.
pub fn gear(z: u32) -> ffi::Mesh {
    use std::f32::consts::PI;
    let z = z.max(6);
    let zf = z as f32;
    let r = zf / 2.0;
    let (ra, rf) = (r + 1.0, (r - 1.25).max(0.5));
    let alpha = 20f32.to_radians();
    let rb = r * alpha.cos();
    let inv = |a: f32| a.tan() - a;
    let pitch = 2.0 * PI / zf;
    // Half tooth angle at radius rho (involute flank), radial below the base circle.
    let half = |rho: f32| -> f32 {
        let rho = rho.max(rb);
        let a = (rb / rho).clamp(-1.0, 1.0).acos();
        pitch / 4.0 + inv(alpha) - inv(a)
    };
    let mut outline: Vec<[f32; 2]> = Vec::new();
    let flank = 6;
    let r0 = rf.max(rb.min(ra));
    for k in 0..z {
        let c = k as f32 * pitch;
        let pt = |ang: f32, rho: f32| [rho * ang.cos(), rho * ang.sin()];
        // Root land from the previous gap centre.
        outline.push(pt(c - pitch / 2.0, rf));
        outline.push(pt(c - half(r0), rf));
        for i in 0..=flank {
            let rho = r0 + (ra - r0) * i as f32 / flank as f32;
            outline.push(pt(c - half(rho), rho));
        }
        outline.push(pt(c, ra));
        for i in (0..=flank).rev() {
            let rho = r0 + (ra - r0) * i as f32 / flank as f32;
            outline.push(pt(c + half(rho), rho));
        }
        outline.push(pt(c + half(r0), rf));
    }
    let mut b = Builder::default();
    for (zz, nz) in [(0.5f32, 1.0f32), (-0.5, -1.0)] {
        let c = b.vert([0.0, 0.0, zz], [0.0, 0.0, nz], [0.5, 0.5]);
        let first = b.pos.len() as u16 / 3;
        for p in &outline {
            b.vert([p[0], p[1], zz], [0.0, 0.0, nz], [p[0] / ra * 0.5 + 0.5, p[1] / ra * 0.5 + 0.5]);
        }
        let n = outline.len() as u16;
        for i in 0..n {
            let j = (i + 1) % n;
            if nz > 0.0 {
                b.tri(c, first + i, first + j);
            } else {
                b.tri(c, first + j, first + i);
            }
        }
    }
    let n = outline.len();
    for i in 0..n {
        let p = outline[i];
        let q = outline[(i + 1) % n];
        let d = [q[0] - p[0], q[1] - p[1]];
        let l = (d[0] * d[0] + d[1] * d[1]).sqrt().max(1e-6);
        let nn = [d[1] / l, -d[0] / l, 0.0];
        let a = b.vert([p[0], p[1], -0.5], nn, [0.0, 1.0]);
        let bb = b.vert([q[0], q[1], -0.5], nn, [1.0, 1.0]);
        let c = b.vert([q[0], q[1], 0.5], nn, [1.0, 0.0]);
        let dd = b.vert([p[0], p[1], 0.5], nn, [0.0, 0.0]);
        b.quad(a, bb, c, dd);
    }
    b.upload()
}
