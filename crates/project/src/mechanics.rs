//! Rigid-body mechanics of motors, servos and propellers, solved with Box3D.
//!
//! Each rotating part gets a dynamic rotor body hinged to a static mount by a revolute
//! joint. The electrical model provides the electromagnetic torque; Box3D integrates the
//! rotor (inertia, friction, propeller drag, servo gear-train motor with stall torque and
//! end stops) and the resulting angular velocity is written back into the electrical
//! model as back-EMF. This keeps the electrical and mechanical sides consistent and
//! makes it straightforward to attach more mechanics later (arms, wheels, airframes).

use boxddd::prelude::*;
use cs_engine::devices::{DcMotor, EscMotor, Servo};
use cs_engine::{Device, DeviceId, Simulator};

use crate::model::Id;

/// Mechanics update period (s).
pub const MECH_DT: f64 = 0.5e-3;
const SUBSTEPS: i32 = 4;

#[derive(Debug, Clone, Copy)]
enum Drive {
    Dc,
    Servo,
    Esc,
}

/// One rotating assembly.
#[derive(Debug, Clone)]
pub struct Rotor {
    pub part: Id,
    pub device: DeviceId,
    drive: Drive,
    body: BodyId,
    joint: JointId,
    /// Accumulated shaft angle (rad), unbounded.
    pub angle: f64,
    /// Angular velocity (rad/s).
    pub omega: f64,
    /// Torque currently produced by the motor (N·m).
    pub torque: f64,
}

/// A propeller pushing an airframe.
#[derive(Debug, Clone)]
struct Thruster {
    rotor: usize,
    /// Mount point in the airframe body frame (m).
    local: [f32; 3],
    /// +1 for a counter-clockwise propeller (seen from above), -1 for clockwise.
    spin: f64,
}

/// A free-flying rigid body: a board and everything on it.
#[derive(Debug, Clone)]
pub struct Airframe {
    pub board: Id,
    body: BodyId,
    thrusters: Vec<Thruster>,
    prev_v: [f64; 3],
    /// Specific force (m/s²) and angular rate (rad/s) in the body frame: what an IMU
    /// bolted to the frame measures.
    pub accel_body: [f64; 3],
    pub gyro_body: [f64; 3],
    /// Pose of the board origin (bottom centre): position (m) and quaternion (x, y, z, w).
    pub position: [f32; 3],
    pub rotation: [f32; 4],
    pub velocity: [f32; 3],
    pub mass: f64,
    /// Total propeller thrust (N).
    pub thrust: f64,
}

/// A point mass of an airframe, in board-local millimetres.
#[derive(Debug, Clone, Copy)]
pub struct MassPoint {
    pub mass: f64,
    pub pos_mm: [f32; 3],
    /// Box extents (mm) for its own inertia (zero for small parts).
    pub size_mm: [f32; 3],
}

/// The Box3D world holding all rotors.
pub struct Mechanics {
    world: World,
    pub rotors: Vec<Rotor>,
    pub airframes: Vec<Airframe>,
    ground: Option<BodyId>,
    accumulator: f64,
}

fn foundation() -> boxddd::Result<&'static Foundation> {
    Foundation::get().or_else(|_| Foundation::initialize_default()).or_else(|_| Foundation::get())
}

impl Mechanics {
    pub fn new() -> boxddd::Result<Self> {
        let f = foundation()?;
        let mut world = f.create_world(f.world_def_builder().gravity(Vec3::new(0.0, 0.0, -9.81)).build()?)?;
        world.enable_sleeping(false)?;
        Ok(Self { world, rotors: Vec::new(), airframes: Vec::new(), ground: None, accumulator: 0.0 })
    }

    pub fn is_empty(&self) -> bool {
        self.rotors.is_empty() && self.airframes.is_empty()
    }

    /// Add a free rigid body for an airframe board. `masses` are the parts on it in
    /// board coordinates; `legs_mm` is how far the landing gear reaches below the board.
    pub fn add_airframe(&mut self, board: Id, origin_mm: [f32; 3], rot_deg: f32, masses: &[MassPoint], legs_mm: f32) -> boxddd::Result<usize> {
        let f = foundation()?;
        if self.ground.is_none() {
            // The bench top: a static slab whose top face is z = 0.
            let g = self.world.create_body(f.body_def_builder().position([0.0, 0.0, 0.0]).build()?)?;
            let hull = BoxHull::offset(20.0, 20.0, 0.05, [0.0, 0.0, -0.05])?;
            self.world.create_hull_shape(g, &f.shape_def_builder().friction(0.9).build()?, &hull)?;
            self.ground = Some(g);
        }
        let half = rot_deg.to_radians() * 0.5;
        let q = Quat::new(Vec3::new(0.0, 0.0, half.sin()), half.cos());
        let body = self.world.create_body(
            f.body_def_builder()
                .body_type(BodyType::Dynamic)
                .position([origin_mm[0] * 1e-3, origin_mm[1] * 1e-3, origin_mm[2] * 1e-3])
                .rotation(q)
                .linear_damping(0.15)
                .angular_damping(0.25)
                .enable_sleep(false)
                .allow_fast_rotation(true)
                .build()?,
        )?;
        let legs = legs_mm * 1e-3;
        let sd = f.shape_def_builder().density(100.0).friction(0.8).build()?;
        // Landing gear footprint and the centre stack.
        self.world.create_hull_shape(body, &sd, &BoxHull::offset(0.06, 0.06, 0.004, [0.0, 0.0, -legs + 0.004])?)?;
        self.world.create_hull_shape(body, &sd, &BoxHull::offset(0.035, 0.035, 0.012, [0.0, 0.0, 0.006])?)?;
        // Real mass properties from the parts.
        let total: f64 = masses.iter().map(|m| m.mass).sum::<f64>().max(1e-3);
        let mut c = [0.0f64; 3];
        for m in masses {
            for k in 0..3 {
                c[k] += m.mass * f64::from(m.pos_mm[k]) * 1e-3 / total;
            }
        }
        let mut i = [[0.0f64; 3]; 3];
        for m in masses {
            let r = [f64::from(m.pos_mm[0]) * 1e-3 - c[0], f64::from(m.pos_mm[1]) * 1e-3 - c[1], f64::from(m.pos_mm[2]) * 1e-3 - c[2]];
            let r2 = r[0] * r[0] + r[1] * r[1] + r[2] * r[2];
            for a in 0..3 {
                for b in 0..3 {
                    i[a][b] += m.mass * (if a == b { r2 } else { 0.0 } - r[a] * r[b]);
                }
            }
            let s = [f64::from(m.size_mm[0]) * 1e-3, f64::from(m.size_mm[1]) * 1e-3, f64::from(m.size_mm[2]) * 1e-3];
            i[0][0] += m.mass * (s[1] * s[1] + s[2] * s[2]) / 12.0;
            i[1][1] += m.mass * (s[0] * s[0] + s[2] * s[2]) / 12.0;
            i[2][2] += m.mass * (s[0] * s[0] + s[1] * s[1]) / 12.0;
        }
        let v = |a: usize| Vec3::new(i[a][0] as f32, i[a][1] as f32, i[a][2] as f32);
        let mut md = self.world.body_mass_data(body)?;
        md.mass = total as f32;
        md.center = Vec3::new(c[0] as f32, c[1] as f32, c[2] as f32);
        md.inertia = Matrix3 { cx: v(0), cy: v(1), cz: v(2) };
        self.world.set_body_mass_data(body, md)?;
        let p = [origin_mm[0] * 1e-3, origin_mm[1] * 1e-3, origin_mm[2] * 1e-3];
        self.airframes.push(Airframe { board, body, thrusters: Vec::new(), prev_v: [0.0; 3], accel_body: [0.0, 0.0, 9.81], gyro_body: [0.0; 3], position: p, rotation: [0.0, 0.0, q.v.z, q.s], velocity: [0.0; 3], mass: total, thrust: 0.0 });
        Ok(self.airframes.len() - 1)
    }

    /// Make the rotor of `part` push airframe `af` at `local_mm` (board coordinates).
    pub fn attach_thruster(&mut self, af: usize, part: Id, local_mm: [f32; 3], ccw: bool) {
        let Some(rotor) = self.rotors.iter().position(|r| r.part == part) else { return };
        if let Some(a) = self.airframes.get_mut(af) {
            a.thrusters.push(Thruster { rotor, local: [local_mm[0] * 1e-3, local_mm[1] * 1e-3, local_mm[2] * 1e-3], spin: if ccw { 1.0 } else { -1.0 } });
        }
    }

    pub fn airframe(&self, board: Id) -> Option<&Airframe> {
        self.airframes.iter().find(|a| a.board == board)
    }

    fn add_rotor(&mut self, part: Id, device: DeviceId, drive: Drive, inertia: f64, limits: Option<(f32, f32)>) -> boxddd::Result<()> {
        let f = foundation()?;
        // Rotors live far apart on a line so they can never touch each other.
        // (Below the bench slab, out of reach of anything that collides.)
        let x = self.rotors.len() as f32 * 2.0;
        let mount = self.world.create_body(f.body_def_builder().position([x, 0.0, -100.0]).build()?)?;
        let body = self.world.create_body(
            f.body_def_builder()
                .body_type(BodyType::Dynamic)
                .position([x, 0.0, -100.0])
                .gravity_scale(0.0)
                .angular_damping(0.0)
                .enable_sleep(false)
                .allow_fast_rotation(true)
                .build()?,
        )?;
        self.world.create_sphere_shape(body, &f.shape_def_builder().density(1000.0).build()?, &Sphere::new([0.0, 0.0, 0.0], 0.01))?;
        // Real rotor inertia about the shaft (the shape only exists to give Box3D a body).
        let i = inertia as f32;
        let mut md = self.world.body_mass_data(body)?;
        md.mass = 0.01;
        md.center = Vec3::ZERO;
        md.inertia = Matrix3 { cx: Vec3::new(i, 0.0, 0.0), cy: Vec3::new(0.0, i, 0.0), cz: Vec3::new(0.0, 0.0, i) };
        self.world.set_body_mass_data(body, md)?;
        let mut def = RevoluteJointDef::new(mount, body);
        if let Some((lo, hi)) = limits {
            def = def.limit(true, lo, hi).motor(true, 0.0, 0.0);
        }
        let joint = self.world.create_revolute_joint(def)?;
        self.rotors.push(Rotor { part, device, drive, body, joint, angle: 0.0, omega: 0.0, torque: 0.0 });
        Ok(())
    }

    /// Brushed DC motor: rotor inertia from the motor model.
    pub fn add_dc_motor(&mut self, sim: &mut Simulator, part: Id, device: DeviceId, load_inertia: f64) -> boxddd::Result<()> {
        let Some(m) = sim.device_mut::<DcMotor>(device) else { return Ok(()) };
        m.external_mechanics = true;
        let inertia = m.model.inertia + load_inertia;
        self.add_rotor(part, device, Drive::Dc, inertia, None)
    }

    /// Hobby servo: output shaft + horn, gear-train motor limited to the stall torque,
    /// mechanical end stops at 0° and 180°.
    pub fn add_servo(&mut self, sim: &mut Simulator, part: Id, device: DeviceId, load_inertia: f64) -> boxddd::Result<()> {
        let Some(s) = sim.device_mut::<Servo>(device) else { return Ok(()) };
        s.external_mechanics = true;
        let lim = std::f32::consts::FRAC_PI_2 * 0.985;
        // Reflected inertia of motor + gears at the output shaft.
        self.add_rotor(part, device, Drive::Servo, 4e-6 + load_inertia, Some((-lim, lim)))?;
        Ok(())
    }

    /// Brushless motor + propeller behind an ESC.
    pub fn add_esc(&mut self, sim: &mut Simulator, part: Id, device: DeviceId, load_inertia: f64) -> boxddd::Result<()> {
        let Some(e) = sim.device_mut::<EscMotor>(device) else { return Ok(()) };
        e.external_mechanics = true;
        let inertia = e.motor.as_ref().map_or(1e-6, |m| m.inertia) + load_inertia;
        self.add_rotor(part, device, Drive::Esc, inertia, None)
    }

    /// Advance the mechanics by `dt` seconds of simulated time (fixed internal steps).
    pub fn advance(&mut self, sim: &mut Simulator, dt: f64) -> boxddd::Result<()> {
        if self.is_empty() {
            return Ok(());
        }
        self.accumulator += dt;
        while self.accumulator >= MECH_DT {
            self.accumulator -= MECH_DT;
            self.step(sim)?;
        }
        Ok(())
    }

    fn step(&mut self, sim: &mut Simulator) -> boxddd::Result<()> {
        // 1. Electrical -> mechanical: torques and servo commands.
        for r in &mut self.rotors {
            let w = r.omega;
            match r.drive {
                Drive::Dc => {
                    let Some(m) = sim.device::<DcMotor>(r.device) else { continue };
                    let model = &m.model;
                    let te = m.torque();
                    let drive = te - model.viscous * w - m.load_torque;
                    r.torque = te;
                    if w.abs() < 1e-3 && drive.abs() <= model.friction {
                        // Static friction holds the shaft.
                        self.world.set_body_angular_velocity(r.body, [0.0, 0.0, 0.0])?;
                    } else {
                        let dir = if w.abs() > 1e-3 { w.signum() } else { drive.signum() };
                        let t = drive - model.friction * dir;
                        self.world.apply_torque(r.body, [0.0, 0.0, t as f32], true)?;
                    }
                }
                Drive::Esc => {
                    let Some(e) = sim.device::<EscMotor>(r.device) else { continue };
                    let Some(m) = e.motor.as_ref() else { continue };
                    let te = e.torque();
                    let drag = m.torque_coeff * w * w + 1e-6 * w;
                    r.torque = te;
                    self.world.apply_torque(r.body, [0.0, 0.0, (te - drag) as f32], true)?;
                }
                Drive::Servo => {
                    let Some(s) = sim.device::<Servo>(r.device) else { continue };
                    let t = s.terminals();
                    let vsup = sim.voltage(t[1]) - sim.voltage(t[2]);
                    let powered = vsup > 3.0;
                    let scale = (vsup / s.nominal_voltage).clamp(0.0, 1.5);
                    let target = (s.target_deg - 90.0).to_radians();
                    let angle = f64::from(self.world.revolute_joint_angle(r.joint)?);
                    // Position loop of the servo's control board (proportional with
                    // speed saturation), the motor torque limit is the stall torque.
                    let vmax = s.speed_dps.to_radians() * scale;
                    let speed = if powered { (12.0 * (target - angle)).clamp(-vmax, vmax) } else { 0.0 };
                    // Unpowered gear trains still hold through friction.
                    let max_t = if powered { s.stall_torque * scale } else { 0.02 };
                    self.world.set_revolute_joint_motor_speed(r.joint, speed as f32)?;
                    self.world.set_revolute_joint_max_motor_torque(r.joint, max_t as f32)?;
                }
            }
        }
        // 1b. Propellers push their airframes: thrust along the motor axis at the mount
        // point, and the motor's reaction torque about that axis.
        for a in &mut self.airframes {
            let mut total = 0.0;
            for t in &a.thrusters {
                let r = &self.rotors[t.rotor];
                let Some(e) = sim.device::<EscMotor>(r.device) else { continue };
                let Some(m) = e.motor.as_ref() else { continue };
                let w = r.omega.max(0.0);
                let thrust = m.thrust_coeff * w * w;
                total += thrust;
                let fw = self.world.body_world_vector(a.body, [0.0, 0.0, thrust as f32])?;
                let pw = self.world.body_world_point(a.body, t.local)?;
                self.world.apply_force(a.body, fw, pw, true)?;
                let tw = self.world.body_world_vector(a.body, [0.0, 0.0, (-t.spin * r.torque) as f32])?;
                self.world.apply_torque(a.body, tw, true)?;
            }
            a.thrust = total;
            // Quadratic air drag on the frame (≈ 0.03 m² frontal area, Cd ≈ 1): a
            // 250-class quad tops out around 30 m/s instead of accelerating forever.
            let v = self.world.body_linear_velocity(a.body)?;
            let speed = (v.x * v.x + v.y * v.y + v.z * v.z).sqrt();
            if speed > 1e-3 {
                let k = 0.5 * 1.2 * 1.0 * 0.03 * speed;
                self.world.apply_force_to_center(a.body, [-k * v.x, -k * v.y, -k * v.z], true)?;
            }
        }
        // 2. Integrate.
        self.world.step(MECH_DT as f32, SUBSTEPS)?;
        // 2b. Airframe state: pose, and the specific force / rate an IMU would measure.
        for a in &mut self.airframes {
            let v = self.world.body_linear_velocity(a.body)?;
            let v = [f64::from(v.x), f64::from(v.y), f64::from(v.z)];
            let acc = [(v[0] - a.prev_v[0]) / MECH_DT, (v[1] - a.prev_v[1]) / MECH_DT, (v[2] - a.prev_v[2]) / MECH_DT + 9.81];
            a.prev_v = v;
            let fb = self.world.body_local_vector(a.body, [acc[0] as f32, acc[1] as f32, acc[2] as f32])?;
            a.accel_body = [f64::from(fb.x), f64::from(fb.y), f64::from(fb.z)];
            let w = self.world.body_angular_velocity(a.body)?;
            let wb = self.world.body_local_vector(a.body, w)?;
            a.gyro_body = [f64::from(wb.x), f64::from(wb.y), f64::from(wb.z)];
            let p = self.world.body_position(a.body)?;
            let q = self.world.body_rotation(a.body)?;
            a.position = [p.x as f32, p.y as f32, p.z as f32];
            a.rotation = [q.v.x, q.v.y, q.v.z, q.s];
            a.velocity = [v[0] as f32, v[1] as f32, v[2] as f32];
        }
        // 3. Mechanical -> electrical: angular velocity (back-EMF) and positions.
        for r in &mut self.rotors {
            let w = f64::from(self.world.body_angular_velocity(r.body)?.z);
            match r.drive {
                Drive::Dc => {
                    r.omega = w;
                    r.angle += w * MECH_DT;
                    if let Some(m) = sim.device::<DcMotor>(r.device) {
                        if (m.omega - w).abs() > 1e-4 * w.abs() + 1e-3 {
                            if let Some(m) = sim.device_mut_smooth::<DcMotor>(r.device) {
                                m.omega = w;
                                m.angle = r.angle.rem_euclid(std::f64::consts::TAU);
                            }
                        }
                    }
                }
                Drive::Esc => {
                    let w = w.max(0.0);
                    if w == 0.0 {
                        self.world.set_body_angular_velocity(r.body, [0.0, 0.0, 0.0])?;
                    }
                    r.omega = w;
                    r.angle += w * MECH_DT;
                    if let Some(e) = sim.device::<EscMotor>(r.device) {
                        if (e.omega - w).abs() > 1e-4 * w.abs() + 1e-3 {
                            if let Some(e) = sim.device_mut_smooth::<EscMotor>(r.device) {
                                e.omega = w;
                                e.angle = r.angle.rem_euclid(std::f64::consts::TAU);
                            }
                        }
                    }
                }
                Drive::Servo => {
                    let a = f64::from(self.world.revolute_joint_angle(r.joint)?);
                    r.omega = w;
                    r.angle = a;
                    r.torque = f64::from(self.world.revolute_joint_motor_torque(r.joint)?);
                    let deg = 90.0 + a.to_degrees();
                    if let Some(s) = sim.device::<Servo>(r.device) {
                        let moving = w.abs() > 0.05 || (s.target_deg - deg).abs() > 2.0 && s.stall_torque > 0.0;
                        if (s.angle_deg - deg).abs() > 0.01 || s.is_moving() != moving {
                            let changed_state = s.is_moving() != moving;
                            if changed_state {
                                if let Some(s) = sim.device_mut_smooth::<Servo>(r.device) {
                                    s.set_mechanics(deg, moving);
                                }
                            } else if let Some(s) = sim.device_mut_quiet::<Servo>(r.device) {
                                s.set_mechanics(deg, moving);
                            }
                        }
                    }
                }
            }
        }
        Ok(())
    }

    pub fn rotor(&self, part: Id) -> Option<&Rotor> {
        self.rotors.iter().find(|r| r.part == part)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn airframe_imu_axes() {
        let mut m = Mechanics::new().unwrap();
        let masses = [MassPoint { mass: 0.5, pos_mm: [0.0, 0.0, 0.0], size_mm: [100.0, 100.0, 20.0] }];
        let af = m.add_airframe(1, [0.0, 0.0, 500.0], 0.0, &masses, 30.0).unwrap();
        let body = m.airframes[af].body;
        // Roll right (right side down) = positive rotation about +Y.
        m.world.set_body_angular_velocity(body, [0.0, 1.0, 0.0]).unwrap();
        m.world.set_body_linear_velocity(body, [0.0, 0.0, 0.0]).unwrap();
        let mut sim = Simulator::new(cs_engine::Circuit::new(), cs_engine::SimulatorOptions::default());
        for _ in 0..200 {
            m.step(&mut sim).unwrap();
        }
        let a = &m.airframes[af];
        println!("gyro {:?} accel {:?} rot {:?}", a.gyro_body, a.accel_body, a.rotation);
        assert!(a.gyro_body[1] > 0.5, "gyro y {:?}", a.gyro_body);
    }
}
