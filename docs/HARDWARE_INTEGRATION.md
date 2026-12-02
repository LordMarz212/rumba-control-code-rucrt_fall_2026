# Hardware integration notes

## What is already implemented

The portable Rust layer includes:
- standard iBUS channel-frame decoding and checksum validation;
- remappable driver channels, throttle-to-3,000-RPM mapping, translation, and spin-enable handling;
- receiver timeout / invalid-frame failsafe and controlled stopping;
- a concrete adapter to the vendored robosim `control-core`;
- two-face SK9822 frame rendering with an always-visible virtual-front marker.

The repository's GitHub Actions workflow currently runs host tests, a `no_std` check, and a `thumbv7em-none-eabihf` target check. This verifies the libraries compile; it does **not** mean a Teensy firmware image has been linked, flashed, or tested on a physical robot.

## Receiver: known target, remaining variant check

The transmitter is the RadioMaster Zorro 4-in-1 and the selected receiver target is the **FlySky FS-RX2A Pro**. The software currently targets standard iBUS servo-channel frames.

Do not ask the team to choose a receiver model again. What must be identified is the exact physical RX2A Pro board/revision and the output mode of that unit. RX2A Pro listings/variants are inconsistent: some describe iBUS channel output, while upgraded versions are described as S.BUS output. If the installed unit is S.BUS, the current `IbusDecoder` cannot decode it; we would add/use an SBUS decoder and configure the UART accordingly.

Before connecting it:
- identify the exact signal pad/wire from a photo/manual;
- confirm iBUS vs S.BUS, UART baud/framing, inversion, and output voltage;
- confirm receiver supply voltage and common ground;
- verify the Zorro's AFHDS 2A model configuration and successful binding.

Teensy 4.0 GPIO is 3.3 V and is not 5 V tolerant. Never connect an unverified 5 V signal directly to it.

Pass every received byte to `RumbaFirmware::push_receiver_byte(byte, now_us)`. Call `receiver_io_error()` after UART overrun/framing errors. Call `RumbaFirmware::tick(now_us, &mut robot_port)` continuously at the controller loop rate, including when no bytes arrive.

### RF-loss behavior

Standard iBUS channel frames contain channel values and a checksum, not a universal RF-link-valid bit. A receiver may keep sending valid frames with preset failsafe values or hold-last values after RF loss. A timeout only detects missing/stale frames; it cannot detect valid repeated fallback frames.

Configure the receiver so RF loss produces enable OFF and throttle minimum if supported, then bench-test transmitter power-off. Also test receiver power cycling and UART disconnect with the motors/ESCs physically disconnected. Do not assume channel value `000` is a universal kill signal.

## robosim controller and sensors

The adapter in `robosim_adapter.rs` transfers operator commands into the pinned robosim `control-core`, runs its controller, schedules the resulting `Output`, and maps state/diagnostics back to driver feedback. It does not duplicate the meltybrain control math.

The supplied robosim design documents:
- two H3LIS331DL high-g accelerometers, ±400 g, nominal 1 kHz, mounted opposite each other;
- no gyro in the current Rumba profile;
- a TFmini-S in the latest CAD/BOM notes;
- a 3,000-RPM target;
- a battery-voltage measurement used by the controller's arming checks.

There is a source-history mismatch worth resolving before writing the sensor UART setup: older robosim docs and the existing helper refer to TFmini Plus, while the later BOM says TFmini-S. Confirm the label on the actual unit. The accelerometer helper is a register/measurement decoder, not an SPI/I²C bus driver; board code still has to acquire coherent samples, capture acquisition and delivery timestamps, and rotate chip axes into the controller's body frame.

The physical sensor board part numbers, buses, chip-select/data-ready pins, sensor orientation, ToF UART pins/configuration, and battery-voltage ADC divider/pin are not in the portable control layer. Those details determine whether measurements are decoded, timestamped, and scaled correctly. On a read failure, the board adapter must still return an `Input` with affected measurements invalid and `transport_ok = false`; it must not skip the controller tick. The robosim adapter then runs the controller and schedules the safe output. ESC scheduling errors are propagated, so a hardware watchdog must force safe outputs if scheduling fails or the loop stalls.

**Controller configuration warning:** do not blindly instantiate the robosim controller with `Config::default()`. The default enables a gyro and has no ToF configuration, whereas the supplied Rumba controller profile disables the gyro and enables ToF. The adapter now exposes `rumba_profile_config()`, which reproduces the matching `controllers/rumba.ron` simulation profile so the board app does not accidentally use the generic defaults. Those profile values are simulation-derived, not hardware-validated; remeasure timing and validate the translation limit before powered operation.

## ESC / motor output

The robosim controller returns logical motor outputs and a drive mode. The board driver must convert these into the exact signal protocol and timing required by the installed ESCs, and schedule them for `Output.apply_at_us`.

The current robosim drivetrain BOM lists Tekko32 F4 45 A AM32 ESCs, but its reversal/limiting behavior is not hardware-verified. Confirm the physical ESC model, firmware, input protocol (PWM / OneShot / DShot / other), update rate, motor-side mapping, arming/neutral values, and signal-loss behavior before implementing the output driver.

A software controlled-stop request is not a substitute for verified ESC failsafe behavior or a physical power-isolation procedure. The board firmware also needs a watchdog so a stalled control loop cannot leave a stale motor command active.

## LEDs

The Rust renderer supports two independently calibrated faces:
- `LedFaces<FACE_A, FACE_B>` accepts separate pixel counts and per-face phase offsets/direction;
- the marker is layered over optional artwork and fails dark if phase is invalid;
- `LedFrame::encode_sk9822` produces SK9822 start-frame, BGR pixel data, and end-frame bytes.

The selected strip is BTF-LIGHTING SK9822. The board implementation still needs the installed pixel count on each face, data/clock pin assignments, SPI/DMA transport, strip direction, and a verified external 5 V supply/current budget. Do not power the strip from a Teensy GPIO. Join signal grounds and use suitable signal-level hardware where required.

The current strip concept is a single row. It can show the virtual-front marker and one-dimensional patterns. A detailed 2D Rutgers logo or sponsor video requires multiple radial rows or a matrix, plus actual artwork assets.

## Actual information needed from the team

See [TEAM_HARDWARE_REQUEST.md](TEAM_HARDWARE_REQUEST.md) for the short request. In summary, the genuinely external facts are:
1. exact receiver board/revision, output mode, electrical details, and RF-loss behavior;
2. physical ESC model/protocol/failsafe;
3. installed sensor part numbers and wiring/orientation, including the battery-voltage measurement;
4. existing Teensy wiring/pin reservations (only if already wired; otherwise we can choose pins);
5. LED pixel counts and power/data wiring.

Channel order, stick inversion, dead zones, LED mode mapping, and the renderer are software-configurable; we do not need the team to decide those before coding.
