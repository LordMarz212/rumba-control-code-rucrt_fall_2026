# Rumba project sitrep

**Updated:** 2026-12-04
This page summarizes the repository's software state separately from hardware
and bench validation.

## Checks run

- `cargo check --workspace` passed.
- `cargo check --workspace --no-default-features --locked` passed.
- `cargo test --workspace --locked` passed: 64 tests, including CRSF decoding
  and firmware-mapper integration.
- Release build/link for `thumbv7em-none-eabihf` passed.
- The image was not flashed; no physical or bench validation has been performed.

## Done in software

- Protocol-neutral driver mapping and receiver-loss stop/recovery behavior.
- Incremental iBUS and CRSF frame decoders feeding the same `ReceiverFrame`;
  CRSF is the provisional Teensy profile for the Pocket ELRS direction.
- Adapter into the vendored robosim motion controller. Rumba interprets driver
  commands and supplies measured inputs; robosim remains the source of the
  motion-control logic.
- Portable TFmini-S and H3LIS331DL helpers, battery-divider math, two-face
  virtual-front LED rendering and SK9822 framing, DShot packet/waveform helpers.
- A Teensy 4.0 RTIC/BSP boot shell and centralized candidate pin plan.
- Updated [BOM](HARDWARE_BOM.md), [assumptions](ASSUMPTIONS.md),
  [hardware request](TEAM_HARDWARE_REQUEST.md), [project guide](PROJECT_GUIDE.md)
  and [status checklist](PROJECT_STATUS.md).

## Placeholder or assumed

- RadioMaster Pocket ELRS FCC-region version is the intended transmitter;
  receiver model, installed firmware and RF configuration are unknown.
- CRSF is the firmware default because it is common for ELRS UART receivers;
  confirm the receiver's actual output before using the UART.
- AETR channels, candidate Teensy pins, two I²C accelerometer addresses, 1 kHz
  loop target and DShot600 are software assumptions.
- SK9822 is the user's selected strip family. The 15-pixel buffer assumes about
  4 inches per face at the BOM's unverified 144 LEDs/m density; whether the
  4-inch estimate is per face or total is not specified.
- The user specified Tekko32 2–6S AM32; count, purchase/installation status and
  settings are unknown. The linked listing defaults to
  single-direction operation; do not enable Rumba's signed motor output until
  reversible mode and neutral/deadband are verified.
- Battery inventory and BOM costs/counts contain contradictions preserved in
  the hardware BOM.

## Still unknown / work remaining

The code is **not yet complete flash-and-run Teensy firmware**. The board shell
does not configure UART/I²C/SPI/ADC, acquire real sensors, call the 1 kHz
robosim-backed control loop, transmit SK9822 frames, drive ESC outputs, or run a
watchdog. It also has no recorded physical bench validation.

1. Confirm receiver model, protocol, signal level, channel map, ELRS region and
   RF-loss behavior.
2. Confirm physical pin wiring or adopt and verify the candidate pin plan.
3. Implement sensor/receiver acquisition and conversion into robosim inputs,
   RTIC control scheduling, error handling, watchdog and safe outputs.
4. Confirm ESC count/installation and settings; configure and validate reversible mode,
   DShot timing, neutral/deadband, motor directions and loss behavior. Then add
   the Teensy FlexPWM/DMA driver; leave motor output disabled until then.
5. Implement SK9822 transport and external power/level shifting, count pixels,
   and calibrate both faces.
6. Get battery divider values; calibrate sensor axes, ToF mounting and ADC.
7. Bench-test with motors disconnected, then run a restrained supervised robot
   test and document results.

For the detailed checklist, see [project status](PROJECT_STATUS.md). For the
specific hardware facts to request from the team, see
[team hardware request](TEAM_HARDWARE_REQUEST.md).
