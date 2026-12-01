//! Bounding boxes of the generated part models (assets/models/*.glb).
//! Written by tools/blender/make_models.py: do not edit by hand.

/// (name, bounding-box centre, size) in footprint millimetres.
pub const MODELS: &[(&str, [f32; 3], [f32; 3])] = &[
    ("esp32_devkit_pcb", [-0.325, 0.000, 4.677], [52.150, 28.300, 4.445]),
    ("esp32_shield", [4.500, 0.000, 6.500], [17.600, 15.800, 3.200]),
    ("frame250", [0.000, 0.000, -4.800], [277.972, 277.972, 6.000]),
    ("fs1000a_board", [0.387, -1.937, 21.136], [19.775, 5.075, 37.273]),
    ("gy521_board", [0.000, 2.650, 3.538], [21.000, 17.300, 2.075]),
    ("motor_base", [0.000, 0.000, 2.150], [30.000, 30.000, 4.300]),
    ("motor_bell_18", [0.000, 0.000, 13.000], [28.000, 28.000, 18.000]),
    ("motor_bell_20", [0.000, 0.000, 14.000], [28.000, 28.000, 20.000]),
    ("prop5_2b_ccw", [0.000, 0.000, 0.000], [127.000, 16.058, 10.062]),
    ("prop5_2b_cw", [0.000, 0.000, 0.000], [127.000, 16.058, 10.062]),
    ("prop5_3b_ccw", [14.559, 0.000, 0.000], [97.881, 111.436, 10.062]),
    ("prop5_3b_cw", [14.559, 0.000, 0.000], [97.881, 111.436, 10.062]),
    ("xymk5v_board", [0.387, -1.063, 18.636], [30.775, 6.824, 32.273]),
];

/// Bounding box (centre, size) of a model.
pub fn bbox(name: &str) -> Option<([f32; 3], [f32; 3])> {
    MODELS.iter().find(|m| m.0 == name).map(|m| (m.1, m.2))
}
