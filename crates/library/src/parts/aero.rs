//! Multirotor parts: frame and arm-mounted motors with their ESCs.

use cs_engine::devices::*;

use crate::*;

/// Motor-to-motor diagonal of the frame (mm).
pub const WHEELBASE: f32 = 250.0;

pub fn defs() -> Vec<ComponentDef> {
    vec![
        ComponentDef {
            id: "quad_frame",
            name: "Quadcopter frame 250",
            category: Category::Electromechanical,
            description: "250 mm carbon-fibre quad frame: four 12 mm arms (place it rotated 45° on the centre PCB for an X layout), bottom plate, landing legs and the battery tray under the arms. Put it on an airframe board: in flight the board, the frame and everything on it move as one rigid body (160 g frame).",
            prefix: "FR",
            params: || vec![ParamSpec::number("legs", "Leg height", "mm", 15.0, 80.0, 1.0, 34.0)],
            footprint: |p| {
                let legs = p.f("legs") as f32;
                let carbon = Material::Plastic([24, 24, 26]);
                let z_arm = -1.6 - 2.2;
                // Arms along ±X / ±Y (the part is turned 45° for an X frame) with round
                // motor mounts and lightening slots, and the bottom plate: Blender model.
                let mut body = vec![Primitive::model("frame250", [0.0; 3], carbon.clone())];
                // Aluminium standoffs between bottom plate and the PCB.
                for (x, y) in [(22.0f32, 22.0f32), (-22.0, 22.0), (22.0, -22.0), (-22.0, -22.0)] {
                    body.push(Primitive::cylinder([x * 0.707 - y * 0.707, x * 0.707 + y * 0.707, -1.6 - 4.5], Axis::Z, 5.0, 9.0, Material::Metal { color: [200, 60, 50], roughness: 0.35 }));
                }
                // Landing legs (soft feet) under each arm, reaching the ground.
                let top = z_arm - 2.0;
                let bottom = -legs - 1.6;
                for (x, y) in [(55.0f32, 0.0f32), (-55.0, 0.0), (0.0, 55.0), (0.0, -55.0)] {
                    body.push(Primitive::cuboid([x, y, (top + bottom) * 0.5 + 2.0], [5.0, 5.0, top - bottom - 4.0], carbon.clone()));
                    body.push(Primitive::dome([x, y, bottom], 9.0, 4.0, Material::Rubber([200, 60, 50])));
                }
                // Battery strap.
                body.push(Primitive::cuboid([0.0, 0.0, z_arm - 4.2], [20.0, 110.0, 0.6], Material::Rubber([30, 30, 32])));
                Footprint { pads: Vec::new(), body, courtyard: [WHEELBASE * 0.72, WHEELBASE * 0.72], is_module: false }
            },
            build: |_, _| {},
            summary: |_| "250 mm X".into(),
            interaction: Interaction::None,
            free_standing: false,
        },
        ComponentDef {
            id: "quad_motor",
            name: "Quad motor + ESC (arm mount)",
            category: Category::Electromechanical,
            description: "Brushless outrunner with propeller and its ESC zip-tied to the arm (servo-style 1000-2000 µs throttle at up to 490 Hz, arms at minimum throttle). On an airframe its thrust and reaction torque act on the frame; 'spin' sets the propeller direction (yaw control relies on CW / CCW pairs).",
            prefix: "M",
            params: || {
                vec![
                    ParamSpec::choice("model", "Motor / prop", &["2204 2300KV + 5045", "2207 1750KV + 5\" tri"], "2204 2300KV + 5045"),
                    ParamSpec::choice("spin", "Propeller rotation (from above)", &["CW", "CCW"], "CW"),
                ]
            },
            footprint: |p| {
                // 28 mm bells, 5" propellers; the 2207 stator is taller.
                let h = if p.s("model").starts_with("2207") { 20.0 } else { 18.0 };
                let ccw = p.s("spin") == "CCW";
                let tri = p.s("model").contains("tri");
                let color = if ccw { [30, 160, 220] } else { [235, 120, 30] };
                let body = vec![
                    Primitive::model("motor_base", [0.0; 3], Material::Metal { color: [40, 40, 44], roughness: 0.4 }),
                    // The shaft cylinder sets the rotation axis of the rotor parts.
                    Primitive::cylinder([0.0, 0.0, 4.0 + h + 1.5], Axis::Z, 8.0, 3.0, Material::STEEL).tagged(Tag::Rotor),
                    Primitive::model(if h > 19.0 { "motor_bell_20" } else { "motor_bell_18" }, [0.0; 3], Material::Metal { color: [180, 40, 40], roughness: 0.3 }).tagged(Tag::Rotor),
                    Primitive::model(&format!("prop5_{}b_{}", if tri { 3 } else { 2 }, if ccw { "ccw" } else { "cw" }), [0.0, 0.0, 4.0 + h + 1.2], Material::Plastic(color)).tagged(Tag::Rotor),
                    Primitive::cylinder([0.0, 0.0, 4.0 + h + 4.0], Axis::Z, 6.0, 4.0, Material::Metal { color: [200, 60, 50], roughness: 0.3 }).tagged(Tag::Rotor),
                    // ESC under the arm, heat-shrunk.
                    Primitive::cuboid([0.0, -45.0, -9.5], [13.0, 26.0, 5.0], Material::Plastic([30, 70, 160])).labeled("20A"),
                ];
                let pads = vec![Pad::terminal("1", "BAT+", -4.0, -60.0, -9.5, 1.6), Pad::terminal("2", "BAT-", 0.0, -60.0, -9.5, 1.6), Pad::terminal("3", "SIGNAL", 4.0, -60.0, -9.5, 1.0)];
                Footprint { pads, body, courtyard: [32.0, 32.0], is_module: true }
            },
            build: |p, ctx| {
                let (bp, bn, sig) = (ctx.pin("1"), ctx.pin("2"), ctx.pin("3"));
                let model = match p.s("model") {
                    "2207 1750KV + 5\" tri" => BldcModel::quad_2207_1750kv(),
                    _ => BldcModel::quad_2204_2300kv_5045(),
                };
                let name = ctx.name("");
                let id = ctx.circuit.add_device(EscMotor::new(name, bp, bn, sig, Some(model)));
                ctx.bind(Binding::Esc { device: id });
            },
            summary: |p| format!("{} {}", p.s("model"), p.s("spin")),
            interaction: Interaction::None,
            free_standing: false,
        },
    ]
}
