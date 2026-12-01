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

/// The Box3D world holding all rotors.
pub struct Mechanics {
    world: World,
    pub rotors: Vec<Rotor>,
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
        Ok(Self { world, rotors: Vec::new(), accumulator: 0.0 })
    }

    pub fn is_empty(&self) -> bool {
        self.rotors.is_empty()
    }

    fn add_rotor(&mut self, part: Id, device: DeviceId, drive: Drive, inertia: f64, limits: Option<(f32, f32)>) -> boxddd::Result<()> {
        let f = foundation()?;
        // Rotors live far apart on a line so they can never touch each other.
        let x = self.rotors.len() as f32 * 2.0;
        let mount = self.world.create_body(f.body_def_builder().position([x, 0.0, 0.0]).build()?)?;
        let body = self.world.create_body(
            f.body_def_builder()
                .body_type(BodyType::Dynamic)
                .position([x, 0.0, 0.0])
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
    pub fn add_dc_motor(&mut self, sim: &mut Simulator, part: Id, device: DeviceId) -> boxddd::Result<()> {
        let Some(m) = sim.device_mut::<DcMotor>(device) else { return Ok(()) };
        m.external_mechanics = true;
        let inertia = m.model.inertia;
        self.add_rotor(part, device, Drive::Dc, inertia, None)
    }

    /// Hobby servo: output shaft + horn, gear-train motor limited to the stall torque,
    /// mechanical end stops at 0° and 180°.
    pub fn add_servo(&mut self, sim: &mut Simulator, part: Id, device: DeviceId) -> boxddd::Result<()> {
        let Some(s) = sim.device_mut::<Servo>(device) else { return Ok(()) };
        s.external_mechanics = true;
        let lim = std::f32::consts::FRAC_PI_2 * 0.985;
        // Reflected inertia of motor + gears at the output shaft.
        self.add_rotor(part, device, Drive::Servo, 4e-6, Some((-lim, lim)))?;
        Ok(())
    }

    /// Brushless motor + propeller behind an ESC.
    pub fn add_esc(&mut self, sim: &mut Simulator, part: Id, device: DeviceId) -> boxddd::Result<()> {
        let Some(e) = sim.device_mut::<EscMotor>(device) else { return Ok(()) };
        e.external_mechanics = true;
        let inertia = e.motor.as_ref().map_or(1e-6, |m| m.inertia);
        self.add_rotor(part, device, Drive::Esc, inertia, None)
    }

    /// Advance the mechanics by `dt` seconds of simulated time (fixed internal steps).
    pub fn advance(&mut self, sim: &mut Simulator, dt: f64) -> boxddd::Result<()> {
        if self.rotors.is_empty() {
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
        // 2. Integrate.
        self.world.step(MECH_DT as f32, SUBSTEPS)?;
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
