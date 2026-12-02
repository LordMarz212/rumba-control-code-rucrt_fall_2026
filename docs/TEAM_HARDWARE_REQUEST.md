# Rumba: the hardware facts we still need

This is deliberately shorter than a general hardware questionnaire. The Rust control layer already has the driver mapping, iBUS decoder, receiver timeout, controlled-stop latch, robosim bridge, and generic SK9822 renderer. Please do not re-decide those.

## Already decided / usable assumptions

- Transmitter: RadioMaster Zorro 4-in-1; use AFHDS 2A for the FlySky receiver.
- Receiver target: **FlySky FS-RX2A Pro**. Software currently targets standard iBUS channel frames.
- Main controller: Teensy 4.0.
- Robot control: keep the existing `robosim` control core; do not rewrite its movement logic.
- Target spin: 3,000 RPM.
- Driver mapping: left stick vertical = spin throttle; right stick X/Y = translation relative to the LED virtual front; one switch = spin enable. Channel indices and stick inversion are configurable.
- Spin sensors in the robosim design: two H3LIS331DL high-g accelerometers, no gyro.
- Heading sensor in the latest BOM: TFmini-S. The source tree also contains older TFmini Plus assumptions/helper code, so the installed model needs to be confirmed before final sensor UART setup.
- LEDs: the selected BTF-LIGHTING SK9822 strip, one on each face. The renderer supports different pixel counts and calibration for the two faces.

## What we genuinely need from the team

### 1. A photo of the actual receiver board and its output wiring

We already have the model name FS-RX2A Pro. What remains uncertain is the exact board/revision and output mode: listings for RX2A Pro variants do not consistently describe the same serial output (some describe iBUS, others describe S.BUS).

Please send:
- a clear photo of both sides of the actual receiver, including its label/revision and connector/pads;
- which output pad/wire is connected (or intended to connect) to the Teensy;
- confirmation whether that output is iBUS or S.BUS, and whether the output is inverted.

**Why it matters:** our current decoder expects iBUS frames. S.BUS uses a different frame format and UART configuration. The Teensy UART must be configured to match the actual signal; software cannot decode the wrong protocol just by choosing different channel mappings.

Also tell us the receiver's configured behavior when the Zorro is switched off / RF link is lost: does it stop transmitting, hold the last channel values, or keep sending preset failsafe values? If it sends preset values, tell us the configured values for the enable switch and throttle.

**Why it matters:** a receiver can keep sending perfectly valid serial frames after RF loss. A byte-stream timeout alone will not detect that. The intended fallback is enable OFF and throttle minimum, and we need to bench-test that behavior.

### 2. The actual ESC model and signal mode

The current robosim drivetrain BOM lists Tekko32 F4 45 A AM32 ESCs, but the physical build and firmware settings must be confirmed.

Please provide:
- exact ESC model/revision and firmware;
- whether the Teensy should command PWM, OneShot, DShot, or another protocol;
- the signal update rate and the documented neutral/disarm values;
- what the ESC does if the command signal disappears or becomes invalid;
- which ESC drives which motor.

**Why it matters:** robosim produces logical motor commands; the board firmware must convert those into the exact electrical signal the ESC expects. Getting this wrong can cause motors not to arm, spin unexpectedly, or fail to stop as intended.

### 3. Confirm the installed sensors and how they are wired

The robosim design assumes:
- two H3LIS331DL accelerometers, mounted opposite each other;
- a TFmini-S heading/range sensor (older source notes also mention TFmini Plus);
- a battery-voltage measurement, because the controller checks voltage before arming.

Please send:
- photos/part numbers of the two accelerometer boards and the ToF sensor label;
- whether the accelerometers use SPI or I²C, their chip-select/data-ready pins, and their Teensy pin connections;
- the ToF UART pins and its configured baud rate;
- the battery-voltage ADC pin and voltage-divider resistor values, if already built;
- a simple sketch or photo showing sensor orientation and mounting positions.

**Why it matters:** the control algorithm depends on fresh, correctly timestamped measurements and the accelerometers' physical orientation. The exact ToF model determines its setup/serial details. The battery voltage input is also required by robosim's arming checks.

### 4. Existing Teensy wiring (only if it is already wired)

If the receiver, sensors, ESCs, or LEDs are already connected, send a pin map or clear photos showing every Teensy connection and any pins already reserved.

If the board is **not wired yet**, just say so. We can choose the pin assignments ourselves; you do not need to decide them for us.

**Why it matters:** we should not assign a UART/SPI pin that is already occupied, but there is no reason to ask the team to choose pins before a wiring plan exists.

### 5. LED installation details (needed for final board setup, not for the renderer)

Please confirm:
- number of SK9822 pixels installed on each face;
- whether the two strips have separate data/clock connections or are daisy-chained;
- which 5 V supply powers them and its current rating/fuse;
- whether the strip has one row of LEDs or a multi-row/matrix layout.

**Why it matters:** the Rust renderer is already generic. Pixel count is needed to instantiate its fixed-size frames, and the power/wiring details are needed before driving the strips. A single row can show a moving marker and one-dimensional patterns; a detailed 2D logo/video needs a matrix or multiple rows.

## Things we can determine or implement ourselves

- Channel order, stick direction, dead zones, and switch mapping: configurable in Rust and calibratable from receiver readings. We do not need the team to decide an AETR channel order in advance.
- UART parsing, channel normalization, receiver timeout, stop latch, and driver logic: software work.
- LED marker placement and face-specific phase offsets: calibrate on the assembled robot with motors disabled.
- Teensy pin choices: we can choose them if the board is not already wired.
- robosim API mapping: the current repository already vendors the matching control-core source revision and has a concrete adapter.
- Rust host tests and target compilation: handled by the repository's GitHub Actions workflow.

## Important boundary

The current repository is a portable, tested Rust control library, **not yet a complete flashable Teensy firmware image**. The remaining board-specific work is UART/SPI setup, sensor acquisition and timestamping, ESC signal generation, LED transport/power integration, startup/linker configuration, and watchdog behavior. Those are the pieces that depend on the actual hardware and wiring above.

For a first reply, the most useful items are **1–3**. Items 4–5 can follow if the wiring and LED installation are not finalized.
