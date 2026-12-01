//! Sensor modules.

use cs_engine::devices::*;

use crate::*;

pub fn defs() -> Vec<ComponentDef> {
    vec![ComponentDef {
        id: "mpu6050",
        name: "MPU-6050 IMU (GY-521)",
        category: Category::Integrated,
        description: "3-axis gyroscope + 3-axis accelerometer on I²C (GY-521 breakout with 3.3 V LDO and 4.7 kΩ pull-ups). The registers are emulated (WHO_AM_I, PWR_MGMT_1, config, ACCEL/TEMP/GYRO_OUT); readings come from the rigid body the module is mounted on, so on a flying frame it measures the real motion.",
        prefix: "U",
        params: || vec![ParamSpec::choice("address", "I2C address (AD0)", &["0x68", "0x69"], "0x68")],
        footprint: |_| {
            let lift = 2.5;
            let labels = ["VCC", "GND", "SCL", "SDA", "XDA", "XCL", "AD0", "INT"];
            let mut pads = Vec::new();
            let mut body = vec![Primitive::model("gy521_board", [0.0; 3], Material::Pcb([20, 50, 140]))];
            for (i, l) in labels.iter().enumerate() {
                let x = (i as f32 - 3.5) * 2.54;
                pads.push(Pad::tht((i + 1).to_string(), *l, x, -4.5, 1.7, 1.0));
                body.push(Primitive::cuboid([x, -4.5, lift * 0.5], [2.54, 2.54, lift], Material::BLACK_PLASTIC));
                body.push(square_post(x, -4.5, -3.0, lift + 2.2));
            }
            body.push(Primitive::cuboid([0.0, 3.5, lift + 1.6 + 0.45], [4.0, 4.0, 0.9], Material::Epoxy).labeled("MPU6050"));
            body.push(Primitive::cuboid([-6.5, 6.0, lift + 1.6 + 0.6], [3.0, 1.6, 1.2], Material::Epoxy));
            body.push(Primitive::cuboid([6.5, 6.5, lift + 1.6 + 0.3], [1.6, 0.8, 0.6], Material::Lens([255, 40, 30])));
            Footprint { pads, body, courtyard: [21.5, 17.0], is_module: true }
        },
        build: |p, ctx| {
            let (vcc, gnd, scl, sda) = (ctx.pin("1"), ctx.pin("2"), ctx.pin("3"), ctx.pin("4"));
            // On-board LDO feeds the sensor; the I²C lines are pulled up to its 3.3 V.
            let v33 = ctx.internal("3v3");
            let n = ctx.name("LDO");
            ctx.circuit.add_device(LinearRegulator::new(n, vcc, gnd, v33, RegulatorModel::mcp1700(3.3)));
            for (k, line) in [("R_SCL", scl), ("R_SDA", sda)] {
                let n = ctx.name(k);
                ctx.circuit.add_device(Resistor::new(n, line, v33, 4.7e3));
            }
            let led_a = ctx.internal("led");
            let n = ctx.name("R_LED");
            ctx.circuit.add_device(Resistor::new(n, v33, led_a, 1e3));
            let n = ctx.name("LED");
            let led = ctx.circuit.add_device(Diode::new(n, led_a, gnd, DiodeModel::led(2.0, 0.02, 1.9, 10.0)));
            ctx.bind(Binding::Led { device: led, color: [255, 40, 30], nominal_current: 0.001 });
            let n = ctx.name("");
            let mut load = SupplyLoad::new(n, v33, gnd, 0.0039);
            load.knee = 1.0;
            ctx.circuit.add_device(load);
            let address = if p.s("address") == "0x69" { 0x69 } else { 0x68 };
            ctx.bind(Binding::Imu { vcc: v33, gnd, sda, scl, address });
        },
        summary: |p| format!("6-axis IMU @{}", p.s("address")),
        interaction: Interaction::None,
        free_standing: false,
    }]
}
