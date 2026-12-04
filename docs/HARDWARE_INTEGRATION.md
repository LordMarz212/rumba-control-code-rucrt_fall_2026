# Hardware integration notes

## What is implemented in the portable Rust layer

- standard iBUS channel-frame decoding and checksum validation;
- remappable driver channels, throttle-to-3,000-RPM mapping, translation, and spin-enable handling;
- receiver timeout / invalid-frame failsafe and controlled stopping;
- a concrete adapter to the vendored robosim `control-core`;
- two-face SK9822 frame rendering and virtual-front marker;
- TFmini-S standard 9-byte UART frame parser;
- H3LIS331DL 1 kHz / ±400 g register configuration constants and raw-sample conversion;
- battery ADC divider scaling helper;
- DShot packet encoder, timer-tick waveform helper, and configurable signed reversible-throttle mapping;
- centralized software defaults and candidate Teensy 4.0 pin/resource plan (`profile.rs`, `pin_plan.rs`).

These sensor/actuator modules are still portable cores, not complete board drivers. The new defaults and candidate pins provide a coherent build target, but actual UART/SPI/I²C/ADC/FlexPWM/DMA initialization and physical signal verification remain.

The repository now includes a Teensy 4.0 RTIC/BSP application shell. GitHub Actions runs host tests, a `no_std` check, a Cortex-M7 target check, and links the release firmware ELF. This verifies that the application links; it does **not** mean it has been flashed or tested on a physical robot.

## Development defaults and assumptions

See [`ASSUMPTIONS.md`](ASSUMPTIONS.md) for the default profile, candidate pin map, confidence levels, and safety boundaries. The current profile assumes AETR channel order, 100 ms receiver timeout, 1 kHz control cadence, DShot600, 60 SK9822 pixels per face, and a candidate Teensy resource map. These are centralized and replaceable; the ESC's reversible mode and neutral values remain unverified and motor output stays disabled.

## Radio and receiver: selected direction, receiver open

The intended transmitter is a **RadioMaster Pocket ELRS, FCC-region version**. Verify the actual unit, internal ELRS firmware, RF power/configuration, and location-specific regulatory settings before operation. The exact receiver has not been selected or confirmed; the FlySky FS-RX2A Pro is not a committed choice and must not be assumed compatible with ELRS.

Select a receiver compatible with the Pocket's **2.4 GHz ExpressLRS** system, then confirm its output interface and protocol. ExpressLRS UART receivers commonly use CRSF; this repository currently parses iBUS only, so CRSF parser support and board UART setup remain incomplete if CRSF is selected. The `ReceiverFrame`/`DriverMapper` boundary is protocol-neutral, so another decoder can be added without rewriting channel mapping or motion control. The existing iBUS helper uses 115200 baud, 8N1; do not apply those settings to a different protocol without checking its receiver documentation. Teensy 4.0 GPIO is 3.3 V and is not 5 V tolerant; verify signal voltage, polarity/inversion, UART direction and common ground before wiring.

For a U.S. setup, configure both ELRS devices to a matching supported 2.4 GHz domain appropriate to the region (ExpressLRS identifies `Regulatory_Domain_ISM_2400` for the non-EU 2.4 GHz domain). Follow the radio/receiver firmware's supported settings and equipment authorization; do not infer compliance from a sticker or select power/frequency settings outside the device's authorized configuration. See the [ExpressLRS firmware options](https://www.expresslrs.org/quick-start/firmware-options/), [receiver serial protocols](https://www.expresslrs.org/software/serial-protocols/), [RadioMaster Pocket product variants](https://radiomasterrc.com/products/pocket-radio-controller-m2), and [FCC Part 15 operating conditions](https://www.ecfr.gov/current/title-47/chapter-I/subchapter-A/part-15).

Once protocol and receiver are confirmed, configure its UART accordingly. Pass each received byte to the selected protocol decoder and call `receiver_io_error()` after UART overrun/framing errors. Call `RumbaFirmware::tick(now_us, &mut robot_port)` continuously, including when no bytes arrive.

### RF-loss behavior

Standard iBUS channel frames contain channel values and a checksum, not a universal RF-link-valid bit. A receiver may keep sending valid frames with preset failsafe values or hold-last values after RF loss. A timeout detects missing/stale frames; it cannot detect valid repeated fallback frames.

Configure the selected receiver so RF loss produces enable OFF and throttle minimum if supported, then bench-test transmitter power-off. Also test receiver power cycling and UART disconnect with motors/ESCs physically disconnected. Do not assume channel value `000` is a universal kill signal or that serial silence is the only receiver failsafe behavior.

## Sensors

### H3LIS331DL accelerometers

The portable module now provides:
- 1 kHz normal-mode / XYZ-enable register value;
- block-data-update and ±400 g register value;
- a bus-agnostic initialization and six-byte burst-read driver core for SPI or I²C adapters;
- conversion of the sensor's signed, left-justified 12-bit output to m/s²;
- configurable signed axis permutation into robot-body coordinates;
- WHO_AM_I register and expected device ID.

The chip supports SPI and I²C, ±100/±200/±400 g, and up to 1 kHz output data rate. The exact bus, pin assignments, chip-select/address, sample-ready strategy, and mounting orientation remain board facts. The board driver must timestamp each acquisition, detect overwritten/missed samples, and rotate the two sensors' native axes into robosim's expected body frame. The two accelerometers must be sampled close enough in time for the controller's paired-acceleration calculation.

### TFmini-S

The portable parser now handles the default standard 9-byte UART data frame and checksum, converting distance from centimetres to metres. The documented default is 115200 baud, 8 data bits, no parity, one stop bit, and 3.3 V LVTTL logic. The sensor itself requires a 5 V supply; do not confuse its power input with its UART signal level.

The Rumba control profile/parser currently targets TFmini-S, while the robosim firmware adapter and some model notes refer to TFmini Plus. The installed sensor label is not confirmed. Resolve this cross-repository discrepancy before wiring; the board driver also needs the actual UART pins, timestamps, and configured output format/baud if changed from defaults.

### Battery voltage

The portable `VoltageDivider` helper converts ADC readings to battery volts, but its resistor values and ADC configuration must match the physical divider. We need the actual divider resistor values, ADC pin, ADC reference/resolution, and safe maximum battery voltage before enabling arming checks from that measurement.

On any sensor read/transport failure, the board adapter must still return an `Input` with affected measurements invalid and `transport_ok = false`; it must not skip the controller tick. The robosim adapter then runs the controller and schedules the safe output. ESC scheduling errors are propagated, so a hardware watchdog must force safe outputs if scheduling fails or the loop stalls.

**Controller configuration warning:** do not blindly instantiate the robosim controller with `Config::default()`. The adapter exposes `rumba_profile_config()`, reproducing the matching `controllers/rumba.ron` simulation profile. Those values are simulation-derived, not hardware-validated; remeasure timing and validate geometry and translation limits before powered operation.

## ESC / motor output

The portable DShot module now encodes standard 16-bit packets with normal CRC and offers an inverted-CRC constructor for bidirectional DShot. It also converts packets into timer high-time ticks for a supplied timer clock and has a configurable signed-throttle mapper for an ESC confirmed to be in AM32 3D/reversible mode. Rumba's robosim controller emits signed motor duties, so reversible forward/neutral/reverse behavior is essential; do not use the mapper until the ESC's neutral/deadband/endpoints are verified. The module describes DShot150/300/600/1200 rates but does not generate a timed waveform or handle Drive/Coast/Brake/Disarm mode policy.

Holybro documents DShot1200 and PWM support for the **Tekko32 F4 45A single ESC**. The separate Tekko32 F4 4-in-1 products have different models/specifications. The robosim BOM's short name is not enough to prove which physical unit is installed.

Before finalizing the board output driver, identify the exact ESC model/revision and firmware, confirm DShot input is enabled, confirm 3D/bidirectional motor mode is enabled (or determine how the installed hardware otherwise implements signed reverse commands), confirm which ESC channel drives each motor, and verify motor direction, neutral/deadband, brake-on-stop, disarm/idle behavior, and signal-loss behavior. Then implement the Teensy timer/DMA waveform and safe arming policy for that exact topology. Do not connect motors or batteries for initial waveform testing.

## LEDs

The Rust renderer and SK9822 byte encoder are portable; the encoder now emits the datasheet's full 32-bit all-ones end frame. The board implementation still needs installed pixel count on each face, data/clock pin assignments, SPI/DMA transport, strip direction, and a verified external 5 V supply/current budget. Because SK9822 input-high thresholds are not clearly guaranteed for 3.3 V controllers, plan a suitable 5 V-compatible level shifter rather than relying on direct Teensy drive. The selected BTF-LIGHTING SK9822 product family is 5 V, clock+data, addressable RGB, with multiple density/length variants. The product page lists 0.3 W per LED, while its manual lists up to 28.8 W/m for 144 LEDs/m (0.2 W/LED); treat that rating discrepancy conservatively and verify the exact purchased SKU/power supply. The exact purchased variant and cut pixel count are not implied by the product family name.

Do not power the strip from a Teensy GPIO. Join signal grounds and use suitable signal-level hardware where required. A single row supports a virtual-front marker and one-dimensional patterns. A detailed 2D Rutgers logo or sponsor video requires multiple radial rows or a matrix plus actual artwork assets.

## What remains for a flashable Teensy firmware

The repository now has an initial Teensy 4.0 RTIC/BSP application shell and CI builds the board-target application. The shell only boots a heartbeat task and constructs the portable Rumba control layer; it intentionally does not command motors. Remaining engineering work:

1. Add a Teensy 4.0 board crate/HAL and startup/linker configuration.
2. Configure iBUS UART, TFmini-S UART, accelerometer SPI/I²C, SK9822 SPI/DMA, ESC timer/DMA outputs, ADC, and watchdog.
3. Implement non-blocking sensor acquisition and coherent timestamps.
4. Convert robosim motor outputs to the verified ESC command convention and schedule at `Output.apply_at_us`.
5. Add external LED power/ground integration and two-face output.
6. Build a no-motor bench test harness, then perform controlled motor/robot tests only after electrical and mechanical checks.

## Genuine external facts

The concise team request is in [TEAM_HARDWARE_REQUEST.md](TEAM_HARDWARE_REQUEST.md). It should ask only for facts that cannot be established from the software repo or published part documentation: actual installed board variants, wiring, calibration, and already-reserved pins. Channel mapping, dead zones, protocol parsers, sensor scaling helpers, DShot packet construction, and LED rendering are now software work.


## Published references used for the implementation

- [ST H3LIS331DL application note AN5881](https://www.st.com/resource/en/application_note/an5881-h3lis331dl-highg-400-g-full-scale-lowpower-3axis-digital-accelerometer-stmicroelectronics.pdf) — registers, 12-bit left-justified samples, ODR, full-scale, SPI/I²C.
- [Benewake TFmini-S user manual](https://ai.benewake.com/en/resources/technical-documents/tfmini-s-user-manual/) — power, logic level, UART framing, standard nine-byte frame.
- [Holybro Tekko32 F4 45A single ESC](https://holybro.com/products/tekko32-f4-45a-esc) — exact single-ESC product specifications and supported input protocols.
- [AM32 ESC settings guide](https://github.com/am32-firmware/am32-wiki/blob/main/docs/guides/ESC-Settings-Explained.md) — reverse rotation, bidirectional/3D mode, braking settings.
- [BTF-LIGHTING SK9822 product page](https://www.btf-lighting.com/products/1-sk9822-led-pixel-strip-data-and-clock-dc5v) and [SK9822 datasheet](https://cdn-shop.adafruit.com/product-files/2239/SK9822_SHIJI.pdf) — strip variants, supply, clock/data and frame structure.
- [PJRC Teensy 4.0 specifications](https://www.pjrc.com/store/teensy40.html) — pin voltage limits and board I/O capabilities.
- [teensy4-bsp 0.6.0 documentation](https://docs.rs/teensy4-bsp/0.6.0/teensy4_bsp/) — Rust runtime, memory map, and supported Teensy boards.
