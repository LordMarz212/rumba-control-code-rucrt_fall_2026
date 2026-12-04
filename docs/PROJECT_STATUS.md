# Project status

Updated 2026-12-04. This page separates software implementation from physical
integration and testing. See the [sitrep](PROJECT_SITREP.md) for the short
summary and [hardware BOM](HARDWARE_BOM.md) for the remembered parts list.

## Build validation

- `cargo check --workspace`: passed on 2026-12-04.
- `cargo check --workspace --no-default-features --locked`: passed on 2026-12-04.
- `cargo test --workspace --locked`: passed on 2026-12-04 (64 tests).
- `cargo build --release -p rumba-teensy4 --features firmware --target thumbv7em-none-eabihf`: passed on 2026-12-04.
- The Teensy image was not flashed; no physical or bench validation has been
  performed.

## Software completed in this repository

| Area | Status | Current implementation |
|---|---|---|
| Receiver parsing | Implemented | Incremental iBUS and CRSF parsers convert validated channel frames into the same `ReceiverFrame`; Teensy profile selects CRSF provisionally |
| Driver controls | Implemented | Configurable channel map, normalization/dead zone, throttle-to-RPM, translation, enable state, virtual-front capture, optional LED modes |
| Failsafe | Implemented | Missing/stale/future/invalid-frame checks, controlled stop, and enable-OFF recovery cycle; actual receiver RF-loss behavior still needs bench confirmation |
| Robosim adapter | Implemented | Copies operator/sensor input into the vendored `control-core`, returns feedback and schedules outputs through a board interface |
| LED logic | Implemented | Two-face virtual-front renderer, replaceable artwork interface, SK9822 byte framing |
| Sensor helpers | Implemented | TFmini-S UART frame parser, H3LIS331DL register/sample helpers, axis transform, battery-divider calculation |
| ESC formatting | Implemented | DShot packet/compare-tick helpers and configurable signed mapping; no Teensy pin waveform/output driver |
| Teensy target | Shell only | RTIC/BSP boot heartbeat, candidate pin plan, and portable firmware construction; no runnable robot I/O loop |
| Project record | Updated | Assumptions, BOM, sitrep, status, code guide and remaining hardware request |

“Implemented” means portable software exists. It does not certify a part, pin,
signal, calibration, or behavior on the physical robot.

## Placeholders and assumptions

- The intended radio is RadioMaster Pocket ELRS in its FCC-region version. The
  exact receiver is unknown; CRSF is the Teensy software default because it is a
  common ELRS UART output. iBUS remains supported.
- Channel order and switch assignments are AETR placeholders. The receiver's
  channel map and RF-loss configuration have not been observed.
- Teensy pins, I²C addresses, sensor orientations, DShot timing, LED pixel count,
  and reversible DShot values are candidate software settings only.
- The LED buffer uses 15 pixels per face, estimated from about 4 inches at the
  BOM's 144 LEDs/m figure. It is unclear whether the 4-inch estimate is per
  face or total; exact SK9822 density and installed cut count are not confirmed.
- The user specified the Tekko32 2–6S AM32 soldered ESC. The seller lists
  single-direction default configuration. Quantity and purchase/installation
  status, firmware/settings, and AM32 reversible/3D mode are unconfirmed.
- The BOM's 80 A ESC entries are retained as older inventory notes; they do not
  override the newer Tekko32 direction and do not prove installed hardware.
- Battery inventory, total costs, and several purchased quantities conflict in
  the source BOM; see [hardware BOM](HARDWARE_BOM.md).

## Still required for complete Teensy firmware

The firmware is **not yet flash-and-run robot firmware**. Remaining engineering
work is:

1. Confirm which receiver and exact output/configuration are used; set up and
   bench-check transmitter/receiver region, channel mapping, RF-loss behavior,
   signal voltage and wiring.
2. Confirm actual Teensy wiring or finalize the candidate pin/peripheral plan.
3. Implement board UART/I²C/SPI/ADC setup, nonblocking sensor acquisition,
   timestamps, conversions into robosim `Input`, and transport error reporting.
4. Implement the 1 kHz RTIC control task around `RumbaFirmware::tick` and
   `RobosimControlPort` using measured sensors.
5. Implement watchdog and safe boot/fault outputs.
6. Confirm the number and installation status of the specified Tekko32 ESC,
   configure AM32 for signed forward/neutral/reverse operation, characterize neutral/deadband, then
   implement and scope-test the Teensy FlexPWM/DMA output backend. Motor output
   must remain disabled until that work is complete.
7. Implement SK9822 SPI/DMA transport, level shifting as required, external
   power/ground/fusing, exact pixel count and phase calibration.
8. Measure battery-divider values and ADC behavior before adding a voltage
   interlock.
9. Bench-test receiver loss, sensor values, ESC signal/disarm, watchdog and LEDs
   with motors disconnected; then perform a restrained, supervised robot test
   and record results.

## Completion checklist

- [x] Portable driver/control mapping and receiver-loss logic.
- [x] iBUS and CRSF protocol adapters behind a shared receiver-frame interface.
- [x] Vendored robosim control-core adapter and sensor/LED/DShot helper modules.
- [x] Teensy 4.0 RTIC/BSP application shell and centralized candidate pin plan.
- [x] Hardware list and explicit assumptions/unknowns documented.
- [ ] Confirm receiver identity, RF domain, output protocol/electrical levels,
  channel setup and RF-loss behavior.
- [ ] Configure actual Teensy peripherals and implement sensor acquisition,
  robosim control scheduling, watchdog, safe output handling and motor output.
- [ ] Confirm/install/configure reversible ESCs and verify both motor directions,
  neutral, deadband, signal loss and disarm behavior.
- [ ] Implement powered SK9822 output and verify pixel count, electrical levels,
  power budget, fusing and virtual-front calibration.
- [ ] Calibrate sensors and battery ADC, complete no-motor bench validation,
  then record restrained robot validation.

See [TEAM_HARDWARE_REQUEST.md](TEAM_HARDWARE_REQUEST.md) for the physical facts
needed to close these items and [PROJECT_GUIDE.md](PROJECT_GUIDE.md) for code
ownership and edit locations.
