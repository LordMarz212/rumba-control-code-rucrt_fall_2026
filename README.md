# Rumba control code

Rust control and LED layer for Rutgers Combat Robotics' Rumba meltybrain.

**New to the repository?** Start with the [project guide](docs/PROJECT_GUIDE.md)
for the code map, runtime data path, hardware confidence labels, and edit points.
The [project status](docs/PROJECT_STATUS.md) separates software complete from
hardware integration still outstanding.

This repository is deliberately separate from the existing **robosim** project. It does not reimplement the robot's motion controller. It turns receiver packets into driver intent, applies receiver-loss safety behavior, exposes a narrow command interface for robosim, and renders the SK9822 virtual-front display.

## Architecture

```text
RadioMaster Pocket ELRS (FCC-region version intended; exact firmware/configuration not yet verified)
          |
          v
ELRS-compatible receiver -- exact model TBD; CRSF is the software default
          |
          v
iBUS or CRSF adapter -> ReceiverFrame
          |
          v
DriverMapper -> RobotOperator + failsafe state
          |
          v
firmware::RobotControlPort
          |
          v
robosim control_core::Operator / Input -> existing movement controller

robosim phase estimate + latched virtual front -> LedFaces -> SK9822 frames
```

### What lives here

- **Receiver decoding:** allocation-free iBUS and CRSF parsers are implemented behind one protocol-neutral `ReceiverFrame`. The Teensy profile selects CRSF as a provisional default for the intended RadioMaster Pocket ELRS; the exact receiver and its configured output must still be confirmed.
- **Firmware loop:** `RumbaFirmware` retains the last valid frame, feeds receiver bytes, requests safe output on UART errors/timeouts, and calls a `RobotControlPort` implementation every control tick.
- **Driver mapping:** configurable channel assignments, stick inversion, throttle-to-RPM mapping, translation dead zone, and up to four optional LED-mode switch bindings.
- **Failsafe:** frame timeout, malformed/missing/out-of-range data validation, stop latch, and a required toggle-off cycle after link loss.
- **Robot interface:** `RobotControlPort` accepts `RobotOperator` and returns state, spin rate, validity, and phase. The default `robosim` feature provides `RobosimControlPort`, backed by the vendored robosim `control-core` source at a documented upstream commit. Board code implements `RobosimHardware` for sensor acquisition and ESC/indicator/debug output. No motion math is duplicated here.
- **LEDs:** phase-to-virtual-front mapping, persistent directional marker layered above optional artwork, independent calibration for both faces, and SK9822 byte framing.
- **Sensor helpers:** TFmini-S UART parser, bus-agnostic H3LIS331DL initialization/burst-read driver, 1 kHz / ±400 g register and sample conversion, configurable body-axis transforms, and battery-divider ADC scaling.
- **Actuator helper:** DShot packet encoder/rate definitions, timer-tick waveform generation, and configurable signed-throttle mapping for a confirmed reversible/3D-mode ESC; board-specific timer/DMA scheduling and Drive/Coast/Brake/Disarm policy remain to be implemented.
- **Build profile:** centralized 1 kHz loop target, CRSF default (420 kbaud; iBUS remains supported), 100 ms receiver timeout, 3000 RPM target, DShot600 candidate, and 15 LEDs per face as a placeholder derived from a rough 4-inch estimate and an unconfirmed nominal 144 LED/m density. Whether 4 inches applies per face or total is unknown. See `docs/ASSUMPTIONS.md`.

## Default profile and assumptions

We use documented defaults and sensible placeholders to keep software moving. They are centralized in `crates/rumba-control/src/profile.rs` and `firmware/teensy4/src/pin_plan.rs`; their confidence and safety status are in `docs/ASSUMPTIONS.md`. Placeholder values are valid for compilation, host testing, and non-powered bring-up. They do not authorize ESC arming.

## Driver mapping

Default channel indices use the common AETR order as a starting point; **verify and calibrate them against the Pocket model setup and selected receiver before powering motors**:

| Receiver channel | Placeholder use | Driver control |
|---:|---|---|
| CH1 | Right X | Translation X |
| CH2 | Right Y | Translation Y |
| CH3 | Left Y | Spin throttle |
| CH5 | Switch | Spin enable |

All indices are zero-based in `ChannelMap`. They are configuration, not assumptions baked into the decoder. The AETR mapping is a placeholder until transmitter model setup and receiver channel output are inspected. Throttle maps 1000..2000 us to 0..max_rpm (default 3000). Translation maps 1000..2000 us to -1..1 with a configurable dead zone.

Optional LED switches are configured separately in `DriverConfig::auxiliary`. Each binding selects a mode while that switch is ON; OFF returns to `VirtualFront` unless another mapped switch is ON. Unbound switches have no software effect. The default map binds none. If more than one mapped switch is ON, the last configured binding has priority. The mapper reports only a `LedMode` selection: the firmware's artwork provider can add or replace images without changing receiver parsing or drive mapping. Optional modes are reported only while feedback says the robot is spinning; `VirtualFront` is always the fallback.

## Stop and receiver-loss behavior

The existing robosim controller distinguishes two commands:

- `enable = false`: disarm immediately.
- `enable = true, stop = true`: enter its controlled stopping state (zero spin target); after feedback confirms the robot is stopped, this layer releases enable.

Therefore, the physical enable toggle is **not** copied directly into `enable`. Turning it off requests a controlled stop. If the receiver stream times out or the frame is invalid, the layer also requests controlled stopping and requires the driver toggle to be observed OFF before it will accept a later ON. It does not automatically re-arm just because packets return.

Neither parser infers RF-link health from channel values. A frame timeout detects missing/stale packets, but a receiver may continue sending fallback channel frames after RF loss. Configure the exact receiver's failsafe to put enable OFF and throttle at minimum if supported, then bench-test transmitter power-off behavior. Do not treat this software as a substitute for receiver configuration, ESC signal-loss behavior, watchdogs, or physical safety procedures.

## LEDs

The virtual front is captured while the enable switch is OFF and robosim reports a valid, stopped phase. The mapper sends that reference to robosim while disarmed, as required by the controller's stopped-alignment contract. Enabling is refused until alignment succeeds. The reference stays fixed while Rumba spins. Driver translation is rotated from the virtual-front frame into arena coordinates before passing it to the controller. LEDs show the front's position on the rotating body from `reference_heading_rad - predicted_phase_rad`. Use `LedFaces` with a separate `LedConfig` for each side so each phase offset and index direction can be calibrated independently. `LedArtworkProvider` owns replaceable logo/animation assets. The marker is drawn **after** optional artwork, so graphics cannot cover it; invalid phase fails dark rather than showing unmarked artwork. Physical phase mapping must be calibrated on the assembled robot.

The currently described strip is a single row of pixels. It supports directional markers and one-dimensional color/pattern effects. A detailed 2D Rutgers logo or sponsor video needs additional radial rows or a matrix display; the artwork interface does not create pixels the hardware does not have.

SK9822 uses clock + data and BGR pixel ordering. The renderer produces bytes; the board-specific SPI/DMA transport and power system are not included yet.

## Build and test

Requires Rust (edition 2021):

```sh
cargo test --workspace
cargo check --workspace --no-default-features
```

The control and Rumba libraries are `no_std` and allocation-free. Tests use the host test harness. `crates/control-core/README.md` records the upstream source commit and sync policy.

## Current integration boundary

This repository includes a Teensy application shell that builds, but it is not yet runnable robot firmware. The portable control path, iBUS/CRSF decoders, sensor helpers, LED renderer, DShot encoders, and robosim adapter are implemented. The receiver model/configuration, verified wiring, board-level sensor/actuator drivers, watchdog, actual LED count/power, and ESC reverse configuration remain open. In particular, the linked Tekko32 product listing defaults to single-direction operation; Rumba's controller can request signed motor outputs, so reversible behavior must be configured and bench-verified before ESC output is enabled.

See [hardware integration](docs/HARDWARE_INTEGRATION.md), [driver controls](docs/DRIVER_CONTROLS.md), and the [short list of genuinely required team details](docs/TEAM_HARDWARE_REQUEST.md) for Teensy bring-up.

## Documentation map

- [Project guide](docs/PROJECT_GUIDE.md): where code lives, how data flows, and how to read hardware assumptions.
- [Project status](docs/PROJECT_STATUS.md): implemented software, unverified hardware, and remaining sequence.
- [Project sitrep](docs/PROJECT_SITREP.md): concise done / placeholder / unknown / next summary.
- [Hardware BOM](docs/HARDWARE_BOM.md): parts, listed counts, and unresolved inventory conflicts.
- [Driver controls](docs/DRIVER_CONTROLS.md): how radio controls map into robot motion and safety behavior.
- [Assumptions](docs/ASSUMPTIONS.md): centralized defaults, candidate pins, and confidence labels.
- [Hardware integration](docs/HARDWARE_INTEGRATION.md): available helpers vs. board-specific work.
- [Team hardware request](docs/TEAM_HARDWARE_REQUEST.md): exact physical facts and photos still needed.
- [Vendored control core](crates/control-core/README.md): source revision and synchronization boundary.
