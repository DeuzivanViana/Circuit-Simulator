# Circuit Simulator

A 3D electronics bench for real projects. You place real components with millimetre-accurate footprints on boards, wire them up and power them. The circuit then runs in real time: an analog circuit solver, cycle-accurate AVR microcontrollers running real Arduino firmware (`.hex`), an emulated SSD1306 OLED, and Box3D rotor mechanics for servos and drone motors.

Written in Rust. Rendering uses raylib (custom PBR shaders, shadow mapping) and the interface uses Dear ImGui with docking. MIT licensed.

## Running

```bash
tar xzf circuit-sim-linux-x86_64.tar.gz
cd circuit-sim
./circuit-sim                      # opens the "Arduino Nano + OLED" example
./circuit-sim assets/projects/digispark_oled.json
./circuit-sim --example nano_servo_esc
./circuit-sim --help               # lists the examples
```

The release binary needs glibc 2.30 or newer (Debian 11, 12 and 13, Ubuntu 20.04+), OpenGL 3.3 and X11. On Wayland desktops it runs through XWayland. Keep the `assets` folder next to the executable.

## Controls

| Input | Action |
|---|---|
| Right mouse (hold) + mouse | Look around (free-flying camera) |
| W A S D, E/Space, Q | Fly forward/left/back/right, up, down (Shift = faster) |
| Mouse wheel | Dolly towards the cursor. Over a knob (pot, LDR, supply), it turns the knob instead (Shift = fine) |
| F | Frame the selection (or the whole bench) |
| 1 2 3 4 | Select, Wire, Trace, Probe tools |
| Click / drag | Select and move. Parts snap to 1.27 mm on boards and 1 mm on the desk. Hold Alt to place freely |
| Click while running | Press buttons (hold), flip switches. Alt + drag still moves them |
| R / Shift+R | Rotate ±90° (also the part being placed) |
| Del | Delete the selection |
| Ctrl+Z / Ctrl+Y, Ctrl+D | Undo / redo, duplicate |
| Ctrl+S / Ctrl+O / Ctrl+N | Save / open / new project |
| F5, V | Run or pause, voltage overlay |

## Workflow

1. **Add a board**: *Add → Perfboard / PCB*. A board is a group. Its parts move with it, and copper traces stay on it.
2. **Place parts** from the *Library* panel. Components that need a board, such as resistors, show a red ghost when you hover over the desk. Free-standing parts, such as the bench supply, batteries, motors and modules, can go anywhere.
3. **Connect**:
   - *Trace* (3) draws copper between two pads on the same board.
   - *Wire* (2) draws a jumper wire between any two pads, including between boards and desk parts.
   - Click pad after pad to chain connections.
4. **Power it**. Nothing works without a source: a bench supply (with current limit), a battery, USB or a barrel jack.
5. **Measure**:
   - The *Inspector* shows live readouts and every pad voltage.
   - The *Probe* tool (4) or the Inspector check boxes add up to 4 oscilloscope channels.
   - Hover a pad to see its voltage and net.
   - *Warnings* lists parts operating outside their ratings.

### Running your own Arduino code

Firmware runs exactly as compiled, with nothing interpreted:

1. Write the sketch for **Arduino Nano / Uno (ATmega328P)** or **Digispark (ATtiny85)**.
2. In the Arduino IDE, use *Sketch → Export compiled Binary*. This produces a `.hex` file.
3. Select the microcontroller and choose the file in *Properties → Firmware*. Either copy the `.hex` into `assets/firmware/`, where it shows up in the list, or type its full path and press *Load*.
4. After recompiling, press *Reset* to reload it.

`firmware/` contains the example sketches and `build.sh`, which builds them with avr-gcc and the Arduino AVR core.

## What is simulated

- **Circuit engine (`crates/engine`)**: Modified nodal analysis with Newton-Raphson, voltage limiting, trapezoidal and backward-Euler integration, adaptive time steps, breakpoints and steady-state skipping. Device models:
  - resistors, capacitors (with ESR and leakage), inductors;
  - diodes and LEDs (Shockley model with colour-dependent Vf);
  - BJTs (Gummel-Poon subset) and MOSFETs (level 1, Shichman-Hodges);
  - op-amps, comparators, the 555, linear regulators (dropout, current limit);
  - batteries with internal resistance, a bench supply with CV/CC;
  - relays (coil inductance, pull-in/drop-out), DC motors (back-EMF, inertia, friction);
  - an ESC with a brushless motor and propeller load.
- **Microcontrollers (`crates/avr`)**: a cycle-counted AVR core (ATmega328P at 16 MHz, ATtiny85 at 16.5 MHz) with GPIO, timers and PWM, the USART (serial monitor), ADC, TWI (I²C), EEPROM and interrupts. Pins are mixed-signal: outputs drive the analog circuit through their real output resistance, and inputs read real voltages with thresholds.
- **SSD1306 OLED**: the controller is emulated from the I²C bytes the firmware sends, including init sequence, addressing modes, contrast, inversion and remap. The panel current depends on how many pixels are lit.
- **Mechanics**: Box3D rigid bodies on revolute joints for DC-motor rotors, servo output shafts (joint motor with the datasheet speed and stall torque) and drone propellers.
- **Copper**: optionally, every trace and jumper wire becomes a resistor computed from its length, width, copper weight and wire gauge (*Simulation → Copper & wire resistance*). Component tolerances can be enabled too.
- **Threads**: the simulation runs on its own thread, paced against the wall clock. The UI reads lock-free snapshots.

## Status and known limitations

This is the first usable version. These parts are not done yet:

- **ESP32**: modelled electrically only (3.3 V supply current). Xtensa firmware is not executed.
- **ATtiny85 USI** (hardware I²C/SPI) is not emulated. The Digispark example bit-bangs I²C. SPI on the ATmega328P is not emulated either.
- **The CH340 / V-USB USB-serial bridges** are not modelled. The serial monitor talks to the MCU's UART directly.
- **There is no Gerber/PCBWay export** and no geometric DRC yet. The project format (JSON) already stores board outlines, pads, traces and copper weight for that.
- **Drones** spin their propellers and report thrust, but free flight of a whole airframe is not implemented.
- **Shortcuts and clicks**: very short key taps or clicks can be missed at low frame rates.

## Project layout

```
crates/engine    circuit solver and device models
crates/avr       AVR core, peripherals, SSD1306 controller, Intel HEX loader
crates/library   component catalogue: parameters, variants, 3D footprints, electrical build
crates/project   bench model, netlist extraction, runtime, Box3D mechanics, worker thread, examples
crates/app       raylib renderer, camera, Dear ImGui backend and panels, editor
assets/          fonts (Inter, JetBrains Mono, SIL OFL) and example firmware
firmware/        example Arduino sketches and their build script
tools/           packaging scripts
```

### Adding a component

Add a `ComponentDef` to a file in `crates/library/src/parts/`. A definition has:

- parameters and variants (`ParamSpec`);
- a footprint made of primitives in millimetres, with pads;
- a `build` function that stamps engine devices between its pins.

The library, editor, netlist and renderer pick it up automatically.

## Building

```bash
cargo run --release -p circuit-sim     # development build (host glibc)
cargo test --release --workspace       # engine accuracy, AVR firmware and example tests
tools/build-debian.sh                  # portable release in dist/ (needs zig + cargo-zigbuild)
```

Build dependencies on Debian/Ubuntu: `cmake clang libx11-dev libxrandr-dev libxinerama-dev libxcursor-dev libxi-dev libgl-dev`.

## License

MIT, see [LICENSE](LICENSE). Bundled fonts: Inter and JetBrains Mono, under the SIL Open Font License 1.1 (see `assets/fonts`).
