//! Flight mode: the keyboard (or a gamepad / USB RC transmitter) becomes the RC
//! transmitter of the bench's PPM receiver and the camera chases the airframe.
//!
//! Keyboard (mode 2 layout): W / S throttle up / down (it stays where you leave it),
//! A / D yaw, arrow keys pitch and roll, Enter arm / disarm, M angle / acro, X cut
//! throttle, mouse wheel chase distance, G or Esc leave.
//! Gamepad: left stick throttle (absolute) and yaw, right stick roll and pitch,
//! A arm / disarm, Y angle / acro.

use cs_project::radio::Sticks;
use cs_project::Command;

use crate::app::App;
use crate::gfx::*;

impl App {
    /// Enter flight mode (only when the bench has an RC receiver).
    pub fn start_flying(&mut self) {
        if !self.snap.rc {
            self.error("Flight mode needs an RC receiver (rc_receiver) on the bench");
            return;
        }
        self.flying = true;
        self.sticks = Sticks::default();
        self.sent_sticks = None;
        self.tool = crate::app::Tool::Select;
        self.pending_pad = None;
        if !self.running {
            self.set_running(true);
        }
        self.info("Flight mode: Enter arms, W/S throttle, arrows pitch/roll, A/D yaw, G leaves");
    }

    /// Leave flight mode; the transmitter goes to a safe state (disarmed, throttle low).
    pub fn stop_flying(&mut self) {
        if self.flying {
            self.flying = false;
            self.sticks = Sticks::default();
            self.worker.send(Command::Sticks(self.sticks));
            self.sent_sticks = Some(self.sticks);
        }
    }

    pub fn fly_update(&mut self, dt: f32, keys_free: bool, wheel: f32) {
        use ffi::KeyboardKey as K;
        let down = |k: K| unsafe { ffi::IsKeyDown(k as i32) };
        let pressed = |k: K| unsafe { ffi::IsKeyPressed(k as i32) };
        let dt = f64::from(dt);
        if keys_free && (pressed(K::KEY_G) || pressed(K::KEY_ESCAPE)) {
            self.stop_flying();
            return;
        }
        let s = &mut self.sticks;
        // Keyboard: self-centring roll / pitch / yaw with a short ramp, sticky throttle.
        let mut kb_used = false;
        if keys_free {
            let axis = |neg: K, pos: K| f64::from(i8::from(down(pos)) - i8::from(down(neg)));
            let (r, p, y) = (axis(K::KEY_LEFT, K::KEY_RIGHT), axis(K::KEY_DOWN, K::KEY_UP), axis(K::KEY_A, K::KEY_D));
            kb_used = r != 0.0 || p != 0.0 || y != 0.0 || down(K::KEY_W) || down(K::KEY_S);
            let ramp = |v: &mut f64, target: f64| {
                let k = (dt * 6.0).min(1.0);
                *v += (target * 0.6 - *v) * k;
            };
            if !self.pad_active || kb_used {
                ramp(&mut s.roll, r);
                ramp(&mut s.pitch, p);
                ramp(&mut s.yaw, y);
            }
            let fine = if down(K::KEY_LEFT_SHIFT) { 0.25 } else { 1.0 };
            if down(K::KEY_W) {
                s.throttle = (s.throttle + 0.3 * fine * dt).min(1.0);
            }
            if down(K::KEY_S) {
                s.throttle = (s.throttle - 0.3 * fine * dt).max(0.0);
            }
            if pressed(K::KEY_X) {
                s.throttle = 0.0;
            }
            if pressed(K::KEY_ENTER) || pressed(K::KEY_KP_ENTER) {
                // Flight controllers only arm with the throttle at minimum.
                if !s.arm {
                    s.throttle = 0.0;
                }
                s.arm = !s.arm;
            }
            if pressed(K::KEY_M) {
                s.acro = !s.acro;
            }
        }
        if kb_used {
            self.pad_active = false;
        }
        // Gamepad (or a USB RC transmitter, which shows up as one).
        unsafe {
            if ffi::IsGamepadAvailable(0) {
                let ax = |a: ffi::GamepadAxis| {
                    let v = f64::from(ffi::GetGamepadAxisMovement(0, a as i32));
                    if v.abs() < 0.06 {
                        0.0
                    } else {
                        v
                    }
                };
                use ffi::GamepadAxis as A;
                let (lx, ly, rx, ry) = (ax(A::GAMEPAD_AXIS_LEFT_X), ax(A::GAMEPAD_AXIS_LEFT_Y), ax(A::GAMEPAD_AXIS_RIGHT_X), ax(A::GAMEPAD_AXIS_RIGHT_Y));
                if [lx, ly, rx, ry].iter().any(|v| v.abs() > 0.3) {
                    self.pad_active = true;
                }
                if self.pad_active {
                    s.yaw = lx;
                    s.throttle = ((1.0 - ly) * 0.5).clamp(0.0, 1.0);
                    s.roll = rx;
                    s.pitch = -ry;
                }
                if ffi::IsGamepadButtonPressed(0, ffi::GamepadButton::GAMEPAD_BUTTON_RIGHT_FACE_DOWN as i32) {
                    s.arm = !s.arm;
                }
                if ffi::IsGamepadButtonPressed(0, ffi::GamepadButton::GAMEPAD_BUTTON_RIGHT_FACE_UP as i32) {
                    s.acro = !s.acro;
                }
            }
        }
        if self.sent_sticks != Some(self.sticks) {
            self.worker.send(Command::Sticks(self.sticks));
            self.sent_sticks = Some(self.sticks);
        }
        if wheel != 0.0 {
            self.chase_dist = (self.chase_dist * if wheel > 0.0 { 1.0 / 1.15 } else { 1.15 }).clamp(120.0, 3000.0);
        }
        // Chase camera behind the airframe's nose (+Y of the board), level with the horizon.
        if let Some(x) = self.snap.poses.values().next() {
            let nose = x.rotate([0.0, 1.0, 0.0]);
            self.cam.chase(x.t, [nose[0], nose[1]], self.chase_dist, dt as f32);
        }
    }

    /// Propellers turning (the flight controller really armed, not just the switch).
    pub fn motors_spinning(&self) -> bool {
        self.project.parts.iter().filter(|p| p.def == "quad_motor" || p.def == "drone_motor").any(|p| {
            self.snap.parts.get(&p.id).and_then(|s| s.readouts.iter().find(|r| r.0 == "Speed")).and_then(|r| r.1.trim_end_matches(" rpm").trim().parse::<f64>().ok()).is_some_and(|rpm| rpm.abs() > 300.0)
        })
    }

    /// Readouts for the flight HUD.
    pub fn flight_readouts(&self) -> Vec<(String, String)> {
        self.snap.airframes.first().map(|a| a.1.clone()).unwrap_or_default()
    }
}
