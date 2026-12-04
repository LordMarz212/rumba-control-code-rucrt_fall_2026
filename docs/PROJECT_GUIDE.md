# Project guide: code, hardware, and integration

This is the **Rumba control-layer** repository. It contains portable receiver,
driver, failsafe, sensor-protocol, LED-rendering, and actuator-format code plus a
Teensy application shell. The robot's motion estimator and motor controller live
in **robosim**; this repository adapts driver intent and board measurements to
that existing controller. It does not reimplement the motion algorithm.

Start with this page if you are reviewing the repository. For present completion
state, see [project status](PROJECT_STATUS.md) or the short [sitrep](PROJECT_SITREP.md).
For the parts list, see [hardware BOM](HARDWARE_BOM.md); for team-supplied
physical facts, see [the hardware request](TEAM_HARDWARE_REQUEST.md).

## Read the project in this order

1. [README](../README.md): repository purpose and high-level control flow.
2. [Driver controls](DRIVER_CONTROLS.md): radio controls, virtual-front behavior,
   translation, stopping, and receiver-loss interlock.
3. [Assumptions](ASSUMPTIONS.md): defaults, candidate pins, confidence, and what
   is deliberately disabled.
4. [Hardware integration](HARDWARE_INTEGRATION.md): module capability vs. the
   remaining board work.
5. The source map below: where to trace a feature or make an edit.

## Runtime path

The intended on-robot data path is:

```text
Receiver UART bytes
  -> selected receiver protocol adapter (iBUS or CRSF; CRSF is provisional profile default)
  -> ReceiverFrame (validated channels + timestamp)
  -> DriverMapper (channel map + failsafe + virtual-front reference)
  -> RobotOperator
  -> RobotControlPort
  -> robosim Controller::update(Input)
  -> RobotFeedback + predicted phase
  -> LED renderer / board output drivers
```

`RumbaFirmware::tick` runs continuously at the control cadence. It uses the most
recent valid receiver frame, asks `DriverMapper` for a fresh safe command, calls
the robot adapter, and stores feedback for the next tick. Missing or invalid
receiver data requests controlled stopping. Recovery from link loss requires an
observed enable-OFF channel before a later ON can arm.

`RumbaFirmware::new` retains iBUS as its compatibility default. The Teensy
profile explicitly uses `new_with_protocol` with the CRSF default from
`profile.rs`; change that profile only after the actual receiver output is
confirmed.

Sensor acquisition is a separate board responsibility. The board reads and
timestamps sensors, converts them to robosim `Input`, and schedules returned
motor output at the controller's requested application time. The current Teensy
application does not yet implement this path; see [status](PROJECT_STATUS.md).

## Source map

| Path | What it owns | Start reading here |
|---|---|---|
| `crates/rumba-control/src/lib.rs` | Public module exports and `no_std` boundary | Crate-level API |
| `receiver/ibus.rs` | Incremental iBUS frame decoding, checksum, resynchronization | `IbusDecoder::push` |
| `receiver/crsf.rs` | Incremental CRSF packed-channel decoding, DVB-S2 CRC and conversion to microseconds | `CrsfDecoder::push`; hardware receiver still must be confirmed |
| `receiver/mod.rs` | Timestamped `ReceiverFrame` plus protocol selector/decoder dispatch | `ReceiverDecoder` |
| `driver.rs` | Channel config, stick normalization, translation transform, enable state, virtual-front capture, optional LED switches | `DriverMapper::update` |
| `failsafe.rs` | Channel sanity checks, stale/future/missing frame errors | `validate_frame` |
| `firmware.rs` | Joins byte parser, mapper, and robot-control port on each tick | `RumbaFirmware::tick` |
| `robot_interface.rs` | Stable `RobotOperator`, `RobotFeedback`, and robot-state types | Command/feedback fields |
| `robosim_adapter.rs` | Copies command into vendored robosim controller, calls it, schedules output through a board trait | `RobosimHardware`, `RobosimControlPort` |
| `leds/mod.rs` | Phase-to-front rendering, two-face calibration, artwork overlay | `LedFaces`, `LedDisplay` |
| `leds/sk9822.rs` | SK9822 byte-frame sizing/framing helper | `required_sk9822_bytes` |
| `sensors/h3lis331dl.rs` | Register configuration, burst-read conversion, axis transform, optional bus trait | `H3lis331dl`, `decode_sample` |
| `sensors/tfmini_s.rs` | Standard nine-byte TFmini-S frame parser | `TfminiSDecoder` |
| `sensors/voltage.rs` | Divider-ratio ADC conversion helper | `VoltageDivider` |
| `actuators/dshot.rs` | DShot packet, timer compare waveform helper, candidate signed throttle mapping | `DshotPacket`, `DshotWaveform` |
| `profile.rs` | Centralized software defaults | `driver_config`, `led_config` |
| `firmware/teensy4/src/main.rs` | RTIC/BSP startup shell and heartbeat | Application entry point |
| `firmware/teensy4/src/pin_plan.rs` | Centralized candidate pin/resource assignments | Pin constants |
| `crates/control-core/` | Vendored robosim motion-controller source | Its [sync note](../crates/control-core/README.md) |
| `docs/` | Assumptions, integration boundaries, driver behavior, team questions | This guide |

### What a “driver” means in this tree

The portable H3LIS331DL module can issue register reads through a small bus trait,
but it does not configure a Teensy I²C/SPI peripheral. The TFmini-S module parses
bytes, but it does not own a UART. The DShot module creates packet/waveform values,
but it does not drive FlexPWM/DMA pins or choose safe ESC state transitions.
Likewise, the SK9822 helper renders bytes but does not transmit them or provide
LED power. These boundaries let host code be reused without implying that the
physical buses are ready.

## Hardware facts and confidence

The repository has a **software target profile**, not a verified wiring diagram.
The table distinguishes project/design inputs from confirmed physical installation.

| Component | Project/software target | Physical status / next confirmation |
|---|---|---|
| Radio | RadioMaster Pocket ELRS (FCC-region version intended); CRSF is provisional profile default and iBUS is also supported | Identify actual ELRS receiver, output protocol/electrical levels, wiring, channel map, regulatory-domain config and transmitter-off behavior. FS-RX2A Pro is not confirmed |
| Main MCU | Teensy 4.0 application target | Confirm board revision and existing wiring. Candidate pins in `pin_plan.rs` are not verified; Teensy GPIO is 3.3 V only |
| Accelerometers | Two H3LIS331DL; helper targets 1 kHz and ±400 g | Confirm exact boards, bus, addresses/chip-selects, mounting axes, calibration, acquisition cadence and pair skew |
| ToF sensor | TFmini-S is the user-selected intended part and Rumba parser target | Confirm physical label, UART pins/settings and mount. A TFmini Plus in a robosim simulation/model document is not proof of the physical unit |
| Motors | Design notes list Propdrive v2 2836 1200 Kv motors | Confirm exact installed motors and wheel/motor mapping |
| ESCs | User specified Tekko32 2–6S AM32; DShot600 and reversible mapping are software candidates | Confirm count, installation and settings. Listing defaults to single-direction; verify AM32 3D/reversible mode, neutral/deadband, motor map, brake/coast and loss behavior before output |
| LEDs | User-selected BTF SK9822 1 m strip; 15 pixels/face is a provisional buffer estimate assuming about 4 inches per face at the BOM's 144/m figure | It is not specified whether 4 inches is per face or total; verify actual density/cut count, wiring, supply, ground, fuse, logic levels and physical phase/index calibration |
| Battery | Active simulation config records two GNB 4S 660 mAh packs in parallel; resistance and SOC behavior are modeled | Verify the actual harness, polarity, cell count and fully charged voltage before connecting or charging |
| Battery sensing | Divider-scaling helper exists; interlock disabled | Provide resistor values and ADC wiring; calibrate against a meter before using it |
| Control rate | 1 kHz software target; 3000 RPM controller target | These are design targets, not measured Teensy deadlines or a validated operating envelope |

For receiver RF loss, do not assume channel value zero is a universal stop.
Protocol framing and RF-link status depend on the selected receiver/output
protocol. iBUS and CRSF parsers detect complete valid frames and the mapper
detects missing/stale/invalid data. A receiver may instead continue sending
preset fallback values. The driver requires an enable-OFF cycle after detected
loss, but the selected receiver's behavior must be configured and tested
separately.

### Distinguish robot parts from simulation metadata

The physical parts list and the robosim model may name different components or
variants. TFmini Plus metadata in robosim does not override the selected
TFmini-S hardware direction; APA102 metadata does not override the user-selected
SK9822 strip; and old Repeat/Vortex 80 A ESC BOM rows do not override the newer
Tekko32 product specified by the user. Keep these records separate until
physical labels and inventory are confirmed. See [hardware BOM](HARDWARE_BOM.md).

## Safe interpretation of defaults

- **Intended** means user direction (the Pocket ELRS FCC-region transmitter),
  not proof of the purchased unit, receiver, firmware, or RF configuration.
- **Implemented** means a protocol helper exists (iBUS and CRSF), not evidence
  that it matches the selected receiver.
- **Documented** means a published device property or protocol setting.
- **Simulation/design target** means a value used by the model/profile, not a
  measurement of Rumba.
- **Candidate** or **placeholder** means code can compile or render with it, but
  it must be checked before physical use.
- **Unknown** means the repository lacks a reliable physical fact.

Never use a candidate pin map, DShot neutral, LED count, receiver failsafe, or
battery divider value to authorize powered tests. See the staged procedure in
[hardware integration](HARDWARE_INTEGRATION.md).

## Build and inspect

From the repository root:

```sh
cargo test --workspace
cargo check --workspace --no-default-features
cargo check --workspace --target thumbv7em-none-eabihf
cargo build --release -p rumba-teensy4 --features firmware --target thumbv7em-none-eabihf
```

Host tests exercise portable parsing/mapping/rendering and the vendored controller.
The target build verifies compilation/linking only. It does not flash a board or
verify pin mux, timing, electrical levels, ESC behavior, LED power, or motor
safety. Keep those validation claims separate in reviews and project updates.

For the complete hardware facts the team needs to report, use
[TEAM_HARDWARE_REQUEST.md](TEAM_HARDWARE_REQUEST.md). For simulator usage, build
requirements, and controls, use the separate [robosim repository](https://github.com/ARandomNeko/robosim)
and its `docs/viewer-ui.md`.
