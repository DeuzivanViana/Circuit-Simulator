//! Mechanical parts: geometric shapes to build structures (robots, arms, frames),
//! wheels and spur gears. They have no electrical model; they can be glued to other
//! parts (servo horns, motor shafts, other shapes) and then move with them, and their
//! mass and inertia load the motor that turns them. Gears mesh with each other when
//! their axes are parallel and their centres sit at m·(z1 + z2) / 2.

use crate::*;

/// Material choices: (name, density kg/m³, colour, metallic).
pub const MATERIALS: [(&str, f64, [u8; 3], bool); 8] = [
    ("PLA (white)", 1240.0, [232, 230, 222], false),
    ("PLA (orange)", 1240.0, [240, 120, 30], false),
    ("PLA (black)", 1240.0, [36, 36, 38], false),
    ("Acrylic (blue)", 1180.0, [60, 120, 220], false),
    ("Plywood", 600.0, [196, 160, 110], false),
    ("Aluminium", 2700.0, [200, 202, 205], true),
    ("Steel", 7850.0, [170, 172, 176], true),
    ("Brass", 8500.0, [205, 170, 80], true),
];

pub const GEAR_MATERIALS: [(&str, f64, [u8; 3], bool); 4] = [("POM (white)", 1410.0, [236, 234, 226], false), ("Nylon (black)", 1150.0, [40, 40, 42], false), ("Brass", 8500.0, [205, 170, 80], true), ("Steel", 7850.0, [170, 172, 176], true)];

pub const MODULES: [&str; 5] = ["0.5", "0.8", "1.0", "1.5", "2.0"];

fn material_of(name: &str, list: &[(&str, f64, [u8; 3], bool)]) -> (f64, Material) {
    let (_, rho, c, metal) = list.iter().find(|m| m.0 == name).copied().unwrap_or(list[0]);
    (rho, if metal { Material::Metal { color: c, roughness: 0.4 } } else { Material::Plastic(c) })
}

fn names(list: &[(&'static str, f64, [u8; 3], bool)]) -> Vec<&'static str> {
    list.iter().map(|m| m.0).collect()
}

/// Gear geometry from its parameters: (module mm, teeth, thickness mm).
pub fn gear_params(p: &Params) -> (f32, u32, f32) {
    let m: f32 = p.s("module").parse().unwrap_or(1.0);
    (m, p.f("teeth").round().max(6.0) as u32, p.f("thickness") as f32)
}

/// Mass (kg) of a mechanical part.
pub fn mass(def: &str, p: &Params) -> Option<f64> {
    let mm3 = 1e-9;
    match def {
        "shape_box" => Some(material_of(p.s("material"), &MATERIALS).0 * p.f("width") * p.f("depth") * p.f("height") * mm3),
        "shape_cylinder" => Some(material_of(p.s("material"), &MATERIALS).0 * std::f64::consts::PI * (p.f("diameter") / 2.0).powi(2) * p.f("height") * mm3),
        "shape_beam" => {
            let len = p.f("holes") * 8.0;
            let holes = p.f("holes") * std::f64::consts::PI * 2.1f64.powi(2) * 4.0;
            Some(material_of(p.s("material"), &MATERIALS).0 * (len * 12.0 * 4.0 - holes) * mm3)
        }
        "wheel" => {
            let (d, w) = (p.f("diameter"), p.f("width"));
            // Rubber tyre (8 mm section) and a PLA hub.
            let tyre = 1100.0 * std::f64::consts::PI * ((d / 2.0).powi(2) - (d / 2.0 - 8.0).powi(2)) * w;
            let hub = 1240.0 * std::f64::consts::PI * (d / 2.0 - 8.0).powi(2) * w * 0.35;
            Some((tyre + hub) * mm3)
        }
        "gear" => {
            let (m, z, t) = gear_params(p);
            let r = f64::from(m) * f64::from(z) / 2.0;
            Some(material_of(p.s("material"), &GEAR_MATERIALS).0 * std::f64::consts::PI * r * r * f64::from(t) * mm3)
        }
        _ => None,
    }
}

pub fn defs() -> Vec<ComponentDef> {
    vec![
        ComponentDef {
            id: "shape_box",
            name: "Block / plate",
            category: Category::Mechanical,
            description: "Rectangular block or plate in a real material (mass from its density). Glue it to a servo horn, a motor shaft or another shape to build arms, frames and robots.",
            prefix: "MB",
            params: || {
                vec![
                    ParamSpec::number("width", "Width (X)", "mm", 1.0, 400.0, 0.5, 40.0),
                    ParamSpec::number("depth", "Depth (Y)", "mm", 1.0, 400.0, 0.5, 20.0),
                    ParamSpec::number("height", "Height (Z)", "mm", 0.5, 400.0, 0.5, 3.0),
                    ParamSpec::choice("material", "Material", &names(&MATERIALS), "PLA (white)"),
                ]
            },
            footprint: |p| {
                let (w, d, h) = (p.f("width") as f32, p.f("depth") as f32, p.f("height") as f32);
                let (_, mat) = material_of(p.s("material"), &MATERIALS);
                Footprint { pads: Vec::new(), body: vec![Primitive::cuboid([0.0, 0.0, h * 0.5], [w, d, h], mat)], courtyard: [w, d], is_module: true }
            },
            build: |_, _| {},
            summary: |p| format!("{:.0}×{:.0}×{:.1} mm {}", p.f("width"), p.f("depth"), p.f("height"), p.s("material")),
            interaction: Interaction::None,
            free_standing: true,
        },
        ComponentDef {
            id: "shape_cylinder",
            name: "Cylinder / disc",
            category: Category::Mechanical,
            description: "Round rod, standoff or disc in a real material.",
            prefix: "MC",
            params: || {
                vec![
                    ParamSpec::number("diameter", "Diameter", "mm", 1.0, 300.0, 0.5, 20.0),
                    ParamSpec::number("height", "Height", "mm", 0.5, 400.0, 0.5, 10.0),
                    ParamSpec::choice("material", "Material", &names(&MATERIALS), "Aluminium"),
                ]
            },
            footprint: |p| {
                let (dia, h) = (p.f("diameter") as f32, p.f("height") as f32);
                let (_, mat) = material_of(p.s("material"), &MATERIALS);
                Footprint { pads: Vec::new(), body: vec![Primitive::cylinder([0.0, 0.0, h * 0.5], Axis::Z, dia, h, mat)], courtyard: [dia, dia], is_module: true }
            },
            build: |_, _| {},
            summary: |p| format!("Ø{:.0}×{:.0} mm {}", p.f("diameter"), p.f("height"), p.s("material")),
            interaction: Interaction::None,
            free_standing: true,
        },
        ComponentDef {
            id: "shape_beam",
            name: "Beam with holes",
            category: Category::Mechanical,
            description: "12 × 4 mm structural beam with Ø4.2 mm holes on an 8 mm pitch (M4 screws), the usual robot-kit profile.",
            prefix: "MB",
            params: || vec![ParamSpec::number("holes", "Holes", "", 2.0, 40.0, 1.0, 7.0), ParamSpec::choice("material", "Material", &names(&MATERIALS), "Aluminium")],
            footprint: |p| {
                let n = p.f("holes").round().max(2.0) as usize;
                let len = n as f32 * 8.0;
                let (_, mat) = material_of(p.s("material"), &MATERIALS);
                let mut body = vec![Primitive::cuboid([0.0, 0.0, 2.0], [len, 12.0, 4.0], mat)];
                for i in 0..n {
                    let x = -len * 0.5 + 4.0 + i as f32 * 8.0;
                    body.push(Primitive::cylinder([x, 0.0, 2.0], Axis::Z, 4.2, 4.06, Material::Plastic([12, 12, 12])));
                }
                Footprint { pads: Vec::new(), body, courtyard: [len, 12.0], is_module: true }
            },
            build: |_, _| {},
            summary: |p| format!("{} holes, {} mm", p.f("holes"), p.f("holes") * 8.0),
            interaction: Interaction::None,
            free_standing: true,
        },
        ComponentDef {
            id: "wheel",
            name: "Wheel",
            category: Category::Mechanical,
            description: "Robot wheel: PLA hub with a rubber tyre, axle along its local X. Glue it to a DC motor shaft or a servo horn.",
            prefix: "W",
            params: || vec![ParamSpec::choice("diameter_c", "Diameter", &["42", "65", "80"], "65"), ParamSpec::number("width", "Width", "mm", 5.0, 40.0, 1.0, 26.0)],
            footprint: |p| {
                let d: f32 = p.s("diameter_c").parse().unwrap_or(65.0);
                let w = p.f("width") as f32;
                let body = vec![
                    Primitive::cylinder([0.0, 0.0, d * 0.5], Axis::X, d, w, Material::Rubber([26, 26, 28])),
                    Primitive::cylinder([0.0, 0.0, d * 0.5], Axis::X, d - 14.0, w + 0.4, Material::Plastic([240, 200, 40])),
                    Primitive::cylinder([0.0, 0.0, d * 0.5], Axis::X, 9.0, w + 2.0, Material::Plastic([230, 230, 225])),
                ];
                Footprint { pads: Vec::new(), body, courtyard: [w, d], is_module: true }
            },
            build: |_, _| {},
            summary: |p| format!("Ø{} × {} mm", p.s("diameter_c"), p.f("width")),
            interaction: Interaction::None,
            free_standing: true,
        },
        ComponentDef {
            id: "gear",
            name: "Spur gear",
            category: Category::Mechanical,
            description: "Involute spur gear (20° pressure angle). Two gears of the same module mesh when their axes are parallel and their centres are m·(z1+z2)/2 apart: the driven one turns at −z1/z2 of the driver, and its inertia (×ratio²) loads the motor. Glue the driving gear to a motor or servo; others spin on their own axle.",
            prefix: "G",
            params: || {
                vec![
                    ParamSpec::choice("module", "Module", &MODULES, "1.0"),
                    ParamSpec::number("teeth", "Teeth", "", 8.0, 150.0, 1.0, 20.0),
                    ParamSpec::number("thickness", "Face width", "mm", 1.0, 30.0, 0.5, 5.0),
                    ParamSpec::choice("material", "Material", &names(&GEAR_MATERIALS), "POM (white)"),
                ]
            },
            footprint: |p| {
                let (m, z, t) = gear_params(p);
                let (_, mat) = material_of(p.s("material"), &GEAR_MATERIALS);
                let tip = m * (z as f32 + 2.0);
                let mut g = Primitive::cylinder([0.0, 0.0, t * 0.5], Axis::Z, tip, t, mat);
                g.shape = Shape::Gear;
                g.model = Some(format!("{z}"));
                let body = vec![g, Primitive::cylinder([0.0, 0.0, t * 0.5], Axis::Z, 3.0, t + 0.06, Material::Plastic([12, 12, 12]))];
                Footprint { pads: Vec::new(), body, courtyard: [tip, tip], is_module: true }
            },
            build: |_, _| {},
            summary: |p| {
                let (m, z, _) = gear_params(p);
                format!("m{m} z{z}, pitch Ø{:.1} mm", m * z as f32)
            },
            interaction: Interaction::None,
            free_standing: true,
        },
    ]
}
