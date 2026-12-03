# Circuit Simulator

A 3D electronics bench for real projects. You place real components with millimetre-accurate footprints on boards and breadboards, wire them up and power them. The circuit then runs in real time: an analog circuit solver, cycle-accurate AVR microcontrollers running real Arduino firmware (`.hex`), an emulated SSD1306 OLED, HD44780 character LCD (I²C backpack) and MPU-6050 IMU, simulated 433 MHz and RC radio links, and Box3D mechanics for servos, motors and whole quadcopters that you can fly.

Written in Rust. Rendering uses raylib (custom PBR shaders, shadow mapping) and the interface uses Dear ImGui with docking. MIT licensed.

![The bench running the toy prop timer example: Nano, LCD1602, keypad and buzzer on a breadboard, with the inspector and serial monitor](docs/screenshots/interface.jpg)

See the [gallery](#gallery) for every built-in example.

## Gallery

All screenshots are taken from the release build running the built-in examples (*Examples* menu, or `./circuit-sim --example <id>`).

### Microcontrollers running real firmware

<table>
<tr>
<td width="50%" valign="top"><img src="docs/screenshots/nano-oled-pot.jpg" alt="Arduino Nano + OLED + pot"><br><b>Arduino Nano + OLED + pot</b><br><code>nano_oled_pot</code>: a Nano rebuilt part by part (TQFP ATmega328P, crystal, AMS1117, USB) running the Arduino core: pot on A0, PWM LED, button, SSD1306 over I²C.</td>
<td width="50%" valign="top"><img src="docs/screenshots/digispark-oled.jpg" alt="Digispark ATtiny85 + OLED"><br><b>Digispark ATtiny85 + OLED</b><br><code>digispark_oled</code>: ATtiny85 at 16.5 MHz bit-banging I²C to an SSD1306. The board copper is autorouted on two layers and passes DRC.</td>
</tr>
<tr>
<td width="50%" valign="top"><img src="docs/screenshots/prop-timer.jpg" alt="Toy prop timer"><br><b>Toy prop timer</b><br><code>prop_timer</code>: a game-prop countdown (airsoft / escape-room style) built from real parts: Nano on 9 V, LCD1602 with I²C backpack, 4×3 membrane keypad and an active buzzer behind a 2N2222.</td>
<td width="50%" valign="top"><img src="docs/screenshots/prop-timer-lcd.jpg" alt="HD44780 + PCF8574 emulation"><br><b>HD44780 + PCF8574 emulation</b><br>The LCD shows exactly what the firmware sent over I²C: 4-bit init by instruction, DDRAM writes, backlight bit. Here the timer is armed and counting down.</td>
</tr>
<tr>
<td width="50%" valign="top"><img src="docs/screenshots/rf-link.jpg" alt="433 MHz radio link"><br><b>433 MHz radio link</b><br><code>rf_link</code>: two Nanos on breadboards, FS1000A transmitter and XY-MK-5V receiver. The UART bits travel over the pins and the radio model; the receiver shows them on an OLED.</td>
<td width="50%" valign="top"><img src="docs/screenshots/servo-esc.jpg" alt="Servo + drone motor"><br><b>Servo + drone motor</b><br><code>nano_servo_esc</code>: Timer1 servo and ESC pulses from a Nano, a 3S LiPo and a 2204 motor with a 5" prop; an aluminium beam is glued to the servo horn.</td>
</tr>
</table>

### Breadboards

<table>
<tr>
<td width="50%" valign="top"><img src="docs/screenshots/breadboard-555.jpg" alt="555 flasher on a breadboard"><br><b>555 flasher on a breadboard</b><br><code>breadboard_555</code>: the DIP straddles the channel, parts snap to the holes and every pin joins its 5-hole clip.</td>
<td width="50%" valign="top"><img src="docs/screenshots/esp32-breadboards.jpg" alt="ESP32 DevKit on two breadboards"><br><b>ESP32 DevKit on two breadboards</b><br><code>esp32_breadboard</code>: the 30-pin DevKit is too wide for one 830 breadboard, so it straddles two with the inner rails removed, as on a real bench.</td>
</tr>
</table>

### Analog circuits

<table>
<tr>
<td width="50%" valign="top"><img src="docs/screenshots/led-basics.jpg" alt="LED, button & dimmer"><br><b>LED, button & dimmer</b><br><code>led_basics</code>: bench supply with current limit, push button and a potentiometer dimming an LED.</td>
<td width="50%" valign="top"><img src="docs/screenshots/night-light.jpg" alt="LDR night light"><br><b>LDR night light</b><br><code>night_light</code>: 9 V → 7805, LDR divider into an LM393 comparator with a trimmer threshold.</td>
</tr>
<tr>
<td width="50%" valign="top"><img src="docs/screenshots/motor-driver.jpg" alt="MOSFET motor driver"><br><b>MOSFET motor driver</b><br><code>motor_driver</code>: IRLZ44N low-side switch with a Schottky flyback diode; the 130 motor rotor runs in Box3D.</td>
<td width="50%" valign="top"><img src="docs/screenshots/led-burnt.jpg" alt="Real ratings"><br><b>Real ratings</b><br>Parts fail when they leave their datasheet limits: this LED was wired without a resistor and burnt open. It stays dead until you replace it.</td>
</tr>
</table>

### Mechanics and flight

<table>
<tr>
<td width="50%" valign="top"><img src="docs/screenshots/gear-train.jpg" alt="Gear train"><br><b>Gear train</b><br><code>gear_train</code>: a vertical 130 motor drives involute spur gears (12:36, then 12:48, 1:12 overall). Gears mesh by geometry and their reflected inertia loads the motor.</td>
<td width="50%" valign="top"><img src="docs/screenshots/group-gizmo.jpg" alt="Group selection"><br><b>Group selection</b><br>Shift+click or drag a box to select parts and boards together, then move them on any axis with the 3D gizmo.</td>
</tr>
<tr>
<td width="50%" valign="top"><img src="docs/screenshots/quadcopter.jpg" alt="Flyable quadcopter"><br><b>Flyable quadcopter</b><br><code>quad_flight</code>: ATmega328P flight controller (PPM, MPU-6050, PID), four 2204 motors on 5" props, 3S LiPo.</td>
<td width="50%" valign="top"><img src="docs/screenshots/quadcopter-flying.jpg" alt="Flight mode"><br><b>Flight mode</b><br>Press G: the keyboard becomes the RC transmitter and the airframe is a free Box3D rigid body pushed by its propellers.</td>
</tr>
</table>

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
| G | Flight mode (benches with an RC receiver), see below |

### Flight mode

Press **G** (or *▲ Fly* in the toolbar) on a bench with an `rc_receiver`, such as the *Flyable quadcopter* example. The keyboard becomes the RC transmitter that feeds the receiver's PPM output, and the camera chases the airframe over an open field.

| Input | Stick |
|---|---|
| Enter | Arm / disarm (arming needs the throttle low) |
| W / S | Throttle up / down (it stays where you leave it; Shift = fine), X cuts it |
| ← → / ↑ ↓ | Roll / pitch |
| A / D | Yaw |
| M | Angle (self-levelling) / acro mode |
| Mouse wheel | Chase distance |
| G or Esc | Leave flight mode (disarms) |

A gamepad, or a USB RC transmitter that shows up as one, works too: left stick throttle and yaw, right stick roll and pitch, A arms, Y switches the mode. The HUD shows the stick positions, altitude, speed, thrust-to-weight ratio and tilt.

## Workflow

1. **Add a board**: *Add → Perfboard / PCB*, or *Add → Breadboard* (830, 400 or 170 tie points). A board is a group. Its parts move with it, and copper traces stay on it. On a breadboard, parts snap to the holes, and every pin that lands in a hole joins that hole's spring clip (5-hole strips on each side of the channel, full-length power rails). Jumper wires plug into the holes with Dupont housings.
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

`firmware/` contains the example sketches and `build.sh`, which builds them with avr-gcc and the Arduino AVR core:

- `rf_tx` / `rf_rx`: two Nanos talking over 433 MHz modules. Packets have a preamble, a start byte and a checksum, the receiver shows them on the OLED.
- `quad_fc`: a small flight controller for the quadcopter. It reads PPM on INT0, runs the MPU-6050 over I²C, uses a complementary filter, angle and rate PIDs and an X mixer with desaturation, and drives four ESCs with 1000–2000 µs pulses from Timer1 and Timer2.

## What is simulated

- **Circuit engine (`crates/engine`)**: Modified nodal analysis with Newton-Raphson, voltage limiting, trapezoidal and backward-Euler integration, adaptive time steps, breakpoints and steady-state skipping. Device models:
  - resistors, capacitors (with ESR and leakage), inductors;
  - diodes and LEDs (Shockley model with colour-dependent Vf);
  - BJTs (Gummel-Poon subset) and MOSFETs (level 1, Shichman-Hodges);
  - op-amps, comparators, the 555, linear regulators (dropout, current limit);
  - batteries with internal resistance, a bench supply with CV/CC;
  - relays (coil inductance, pull-in/drop-out), DC motors (back-EMF, inertia, friction);
  - an ESC with a brushless motor and propeller load.
- **Microcontrollers (`crates/avr`)**: a cycle-counted AVR core (ATmega328P at 16 MHz, ATtiny85 at 16.5 MHz) with GPIO, timers and PWM, the USART, ADC, TWI (I²C), EEPROM and interrupts. Pins are mixed-signal: outputs drive the analog circuit through their real output resistance, and inputs read real voltages with thresholds. The USART works at bit level: TX produces the real waveform on PD1, and RX samples PD0 when something is wired to it (otherwise the serial monitor feeds it).
- **SSD1306 OLED**: the controller is emulated from the I²C bytes the firmware sends, including init sequence, addressing modes, contrast, inversion and remap. The panel current depends on how many pixels are lit.
- **LCD1602 with I²C backpack**: the PCF8574 port expander and the HD44780 controller are emulated separately. The firmware has to clock E through I²C writes and run the 4-bit init sequence; DDRAM/CGRAM, entry modes, display shift, cursor and blink work, and an uninitialised panel shows the row of dark boxes. The backlight bit switches ~22 mA of supply current.
- **Matrix keypad**: each key is a real ~100 Ω contact between its row and column, so the firmware's scan (drive a column low, read the rows) works electrically. Microcontroller pins that drive other parts stop the CPU at each edge and settle the circuit for 2 µs, so read-back right after a write sees the new level.
- **Buzzer sound**: while an active buzzer draws current the app plays its ~2.7 kHz tone (silent without an audio device or with `CS_NO_AUDIO=1`).
- **MPU-6050 (GY-521)**: register-level model (WHO_AM_I, sleep, DLPF, full-scale ranges, burst reads). On a flying airframe it measures the body's real specific force and rotation rates, with noise and a per-chip gyro bias.
- **Radio**: the RF field itself is not solved, but the links behave like the real modules. A 433 MHz ASK transmitter (FS1000A) keys its carrier while DATA is high. Every powered receiver (XY-MK-5V) on the same frequency reproduces it, with a ~40 µs bandwidth limit, and with AGC noise when no carrier is present, so firmware must frame its packets. The RC receiver outputs an 8-channel PPM frame (22.5 ms) from the keyboard or gamepad sticks.
- **Mechanics**: Box3D rigid bodies on revolute joints for DC-motor rotors, servo output shafts (joint motor with the datasheet speed and stall torque) and drone propellers. A board of kind *airframe* is a free rigid body whose mass and inertia come from the parts on it. Each propeller pushes it with thrust `ct·ω²` at its motor and twists it with the motor's reaction torque. Quadratic air drag and the ground are included.
- **Copper**: optionally, every trace and jumper wire becomes a resistor computed from its length, width, copper weight and wire gauge (*Simulation → Copper & wire resistance*). Component tolerances can be enabled too.
- **Threads**: the simulation runs on its own thread, paced against the wall clock. The UI reads lock-free snapshots.

## Status and known limitations

This is the first usable version. These parts are not done yet:

- **ESP32** (WROOM module and the 30-pin DevKit V1): modelled electrically only (USB/VIN supply, AMS1117, supply current, power LED). Xtensa firmware is not executed, so the GPIOs stay high-impedance.
- **ATtiny85 USI** (hardware I²C/SPI) is not emulated. The Digispark example bit-bangs I²C. SPI on the ATmega328P is not emulated either.
- **The CH340 / V-USB USB-serial bridges** are not modelled. The serial monitor talks to the MCU's UART directly.
- **There is no Gerber/PCBWay export** yet. Copper DRC and a two-layer autorouter exist; the project format (JSON) stores board outlines, pads, both copper layers, vias and copper weight.
- **Mechanics of glued parts and gears**: glued shapes and meshed gears follow their driver kinematically and load it with their (reflected) inertia, but gravity torque, tooth friction and backlash are not modelled.
- **Displays**: the LCD contrast trimmer is fixed at a readable setting; the HD44780 busy flag is not readable (firmware must use delays, as most libraries do).
- **Flight**: the airframe is one rigid body. Frame flex, propeller wash, ground effect and wind are not modelled. Without GPS or a barometer the example drifts slowly, like a real angle-mode quad.
- **Radio range**: links work at any distance and through anything. There is no path loss or interference between different transmitters on the same frequency.
- **Shortcuts and clicks**: very short key taps or clicks can be missed at low frame rates.

## Project layout

```
crates/engine    circuit solver and device models
crates/avr       AVR core, peripherals, SSD1306 / HD44780 controllers, Intel HEX loader
crates/library   component catalogue: parameters, variants, 3D footprints, electrical build
crates/project   bench model, netlist, DRC and autorouter, runtime, Box3D mechanics, gears, examples
crates/app       raylib renderer, camera, Dear ImGui backend and panels, editor
assets/          fonts (Inter, JetBrains Mono, SIL OFL), example firmware, part models (glTF)
firmware/        example Arduino sketches and their build script
docs/screenshots README images (taken from the release build)
tools/           packaging scripts; tools/blender/make_models.py generates the part models
```

### Adding a component

Add a `ComponentDef` to a file in `crates/library/src/parts/`. A definition has:

- parameters and variants (`ParamSpec`);
- a footprint made of primitives in millimetres, with pads. A primitive can also be a detailed model (`Primitive::model`) generated in Blender by `tools/blender/make_models.py` (`blender -b --factory-startup -P tools/blender/make_models.py -- assets/models crates/library/src/models.rs`);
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
