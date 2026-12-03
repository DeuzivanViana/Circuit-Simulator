//! Free-flying camera (Roblox / editor style): hold the right mouse button to look,
//! WASD to move, E / Q (or Space / Ctrl) for up / down, Shift to go faster, mouse wheel
//! to dolly. Units are millimetres in the project's Z-up frame.

use crate::gfx::*;

pub struct FlyCam {
    pub pos: [f32; 3],
    pub yaw: f32,
    pub pitch: f32,
    /// Base speed (mm/s).
    pub speed: f32,
    pub fov: f32,
    /// Screen rectangle of the 3D view (x, y, w, h): the central dock area.
    pub viewport: [f32; 4],
    looking: bool,
    /// Smooth fly-to target (position, yaw, pitch).
    target: Option<([f32; 3], f32, f32)>,
}

impl FlyCam {
    pub fn new() -> Self {
        let mut c = Self { pos: [0.0; 3], yaw: 0.0, pitch: 0.0, speed: 160.0, fov: 45.0, viewport: [0.0, 0.0, 1280.0, 720.0], looking: false, target: None };
        c.frame([0.0, 0.0, 0.0], 160.0);
        c.pos = c.target.unwrap().0;
        c.target = None;
        c
    }

    pub fn forward(&self) -> [f32; 3] {
        let (sy, cy) = self.yaw.sin_cos();
        let (sp, cp) = self.pitch.sin_cos();
        [cy * cp, sy * cp, sp]
    }

    /// Fly to look at `center` from a pleasant 3/4 angle at `distance`.
    pub fn frame(&mut self, center: [f32; 3], distance: f32) {
        let yaw = (-90.0f32 - 35.0).to_radians() + std::f32::consts::PI;
        let pitch = (-38.0f32).to_radians();
        let (sy, cy) = yaw.sin_cos();
        let (sp, cp) = pitch.sin_cos();
        let fwd = [cy * cp, sy * cp, sp];
        let pos = sub3(center, scale3(fwd, distance));
        self.target = Some((pos, yaw, pitch));
    }

    pub fn is_looking(&self) -> bool {
        self.looking
    }

    /// `mouse_free`: the mouse is over the 3D view (not over UI). `keys_free`: no text
    /// field has focus.
    pub fn update(&mut self, dt: f32, mouse_free: bool, keys_free: bool, wheel: f32) {
        unsafe {
            let rmb = ffi::IsMouseButtonDown(1);
            if rmb && (self.looking || (mouse_free && ffi::IsMouseButtonPressed(1))) {
                if !self.looking {
                    self.looking = true;
                    ffi::DisableCursor();
                }
                let d = ffi::GetMouseDelta();
                self.yaw -= d.x * 0.0035;
                self.pitch = (self.pitch - d.y * 0.0035).clamp(-1.55, 1.55);
                self.target = None;
            } else if self.looking {
                self.looking = false;
                ffi::EnableCursor();
            }
            let key = |k: ffi::KeyboardKey| ffi::IsKeyDown(k as i32);
            let mut mv = [0.0f32; 3];
            let ctrl = key(ffi::KeyboardKey::KEY_LEFT_CONTROL) || key(ffi::KeyboardKey::KEY_RIGHT_CONTROL);
            if keys_free && !ctrl {
                let f = self.forward();
                let flat = norm3([f[0], f[1], 0.0]);
                let right = [flat[1], -flat[0], 0.0];
                if key(ffi::KeyboardKey::KEY_W) {
                    mv = add3(mv, if self.looking { f } else { flat });
                }
                if key(ffi::KeyboardKey::KEY_S) {
                    mv = sub3(mv, if self.looking { f } else { flat });
                }
                if key(ffi::KeyboardKey::KEY_D) {
                    mv = add3(mv, right);
                }
                if key(ffi::KeyboardKey::KEY_A) {
                    mv = sub3(mv, right);
                }
                if key(ffi::KeyboardKey::KEY_E) || key(ffi::KeyboardKey::KEY_SPACE) {
                    mv[2] += 1.0;
                }
                if key(ffi::KeyboardKey::KEY_Q) {
                    mv[2] -= 1.0;
                }
            }
            let fast = if key(ffi::KeyboardKey::KEY_LEFT_SHIFT) { 4.0 } else { 1.0 };
            // Move slower close to the desk so fine placement stays easy.
            let height_scale = (self.pos[2].abs() / 120.0).clamp(0.25, 6.0);
            if len3(mv) > 0.0 {
                self.pos = add3(self.pos, scale3(norm3(mv), self.speed * fast * height_scale * dt));
                self.target = None;
            }
            if mouse_free && wheel != 0.0 {
                if self.looking {
                    self.speed = (self.speed * if wheel > 0.0 { 1.2 } else { 1.0 / 1.2 }).clamp(10.0, 3000.0);
                } else {
                    // Dolly towards the cursor direction.
                    let step = (self.pos[2].abs().max(20.0)) * 0.12 * wheel;
                    let (_, dir) = self.mouse_ray();
                    self.pos = add3(self.pos, scale3(dir, step));
                    self.target = None;
                }
            }
        }
        if let Some((p, y, pi)) = self.target {
            let k = (1.0 - (-dt * 8.0).exp()).clamp(0.0, 1.0);
            self.pos = add3(self.pos, scale3(sub3(p, self.pos), k));
            let mut dy = y - self.yaw;
            while dy > std::f32::consts::PI {
                dy -= std::f32::consts::TAU;
            }
            while dy < -std::f32::consts::PI {
                dy += std::f32::consts::TAU;
            }
            self.yaw += dy * k;
            self.pitch += (pi - self.pitch) * k;
            if len3(sub3(p, self.pos)) < 0.05 {
                self.target = None;
            }
        }
    }

    /// Follow a moving target from behind `heading` (a horizontal direction), smoothly.
    pub fn chase(&mut self, target: [f32; 3], heading: [f32; 2], distance: f32, dt: f32) {
        self.target = None;
        let h = norm3([heading[0], heading[1], 0.0]);
        let h = if len3(h) > 0.5 { h } else { [0.0, 1.0, 0.0] };
        let want = add3(sub3(target, scale3(h, distance)), [0.0, 0.0, distance * 0.38]);
        let want = [want[0], want[1], want[2].max(target[2].max(0.0) + 40.0)];
        // Horizontal follow is soft (the view swings round after a turn), height is
        // stiff so a fast climb or drop never leaves the camera underneath.
        let k = (1.0 - (-dt * 6.0).exp()).clamp(0.0, 1.0);
        let kz = (1.0 - (-dt * 14.0).exp()).clamp(0.0, 1.0);
        let e = sub3(want, self.pos);
        self.pos = add3(self.pos, [e[0] * k, e[1] * k, e[2] * kz]);
        let d = sub3(target, self.pos);
        let yaw = d[1].atan2(d[0]);
        let pitch = (d[2] / len3(d).max(1e-3)).clamp(-1.0, 1.0).asin();
        let mut dy = yaw - self.yaw;
        while dy > std::f32::consts::PI {
            dy -= std::f32::consts::TAU;
        }
        while dy < -std::f32::consts::PI {
            dy += std::f32::consts::TAU;
        }
        let kr = (1.0 - (-dt * 10.0).exp()).clamp(0.0, 1.0);
        self.yaw += dy * kr;
        self.pitch += (pitch - self.pitch) * kr;
    }

    pub fn camera(&self) -> ffi::Camera3D {
        let t = add3(self.pos, self.forward());
        ffi::Camera3D { position: to_rl(self.pos), target: to_rl(t), up: v3(0.0, 1.0, 0.0), fovy: self.fov, projection: ffi::CameraProjection::CAMERA_PERSPECTIVE as i32 }
    }

    pub fn aspect(&self) -> f32 {
        self.viewport[2].max(1.0) / self.viewport[3].max(1.0)
    }

    /// Screen position (window pixels) of a world point, None behind the camera.
    pub fn world_to_screen(&self, p: [f32; 3]) -> Option<[f32; 2]> {
        let f = self.forward();
        let d = sub3(p, self.pos);
        if d[0] * f[0] + d[1] * f[1] + d[2] * f[2] <= 0.1 {
            return None;
        }
        let [x, y, w, h] = self.viewport;
        let s = unsafe { ffi::GetWorldToScreenEx(to_rl(p), self.camera(), w.max(1.0) as i32, h.max(1.0) as i32) };
        Some([s.x + x, s.y + y])
    }

    /// World-space picking ray under the mouse: (origin, direction).
    pub fn mouse_ray(&self) -> ([f32; 3], [f32; 3]) {
        unsafe {
            let m = ffi::GetMousePosition();
            let [x, y, w, h] = self.viewport;
            let r = ffi::GetScreenToWorldRayEx(v2(m.x - x, m.y - y), self.camera(), w.max(1.0) as i32, h.max(1.0) as i32);
            (from_rl(r.position), norm3(from_rl(r.direction)))
        }
    }

    /// Restrict rendering to the viewport and set a matching projection. Call right
    /// after BeginMode3D.
    pub fn apply_viewport(&self, near: f64, far: f64) {
        let [x, y, w, h] = self.viewport;
        unsafe {
            let sh = ffi::GetScreenHeight() as f32;
            ffi::rlDrawRenderBatchActive();
            ffi::rlViewport(x as i32, (sh - y - h) as i32, w.max(1.0) as i32, h.max(1.0) as i32);
            ffi::rlMatrixMode(ffi::RL_PROJECTION as i32);
            ffi::rlLoadIdentity();
            let top = near * (f64::from(self.fov).to_radians() * 0.5).tan();
            let right = top * f64::from(self.aspect());
            ffi::rlFrustum(-right, right, -top, top, near, far);
            ffi::rlMatrixMode(ffi::RL_MODELVIEW as i32);
        }
    }
}
