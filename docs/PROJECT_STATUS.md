# Project status

Reviewed against this repository's current source on 2026-12-03. This page tracks
software implementation separately from physical hardware validation.

## Software in this repository

| Area | Status | What exists |
|---|---|---|
| iBUS input | Implemented, host-tested | Incremental frame parser, checksum validation, resynchronization and channel frames |
| Driver controls | Implemented, host-tested | Configurable channel map, stick inversion/dead zone, throttle-to-RPM, spin-enable state, virtual-front capture and optional LED mode bindings |
| Failsafe | Implemented, host-tested | Missing/stale/future/invalid-frame handling, controlled stop and enable-OFF recovery cycle |
| Robosim boundary | Implemented against vendored controller | Adapter passes `RobotOperator` and sensor `Input` through the pinned `control-core` |
| LED rendering | Implemented, host-tested | Virtual-front marker, per-face calibration, SK9822 byte framing and artwork interface |
| Sensor helpers | Implemented, host-tested | TFmini-S byte parser, H3LIS331DL register/sample helper and voltage-divider scaling |
| DShot helpers | Implemented, host-tested | Packet and timer-tick waveform helpers, plus provisional reversible signed-throttle conversion |
| Teensy app | Buildable application shell | RTIC/BSP entry point, RumbaFirmware construction and heartbeat task |
| CI | Configured | Host tests, `no_std` check, Cortex-M7 target check, and firmware ELF link |

“Implemented” refers to software functions in this repository. It does not certify
that the physical robot uses the assumed parts or wiring.

## Not complete yet

- The Teensy application does not configure receiver/sensor peripherals, acquire
  real samples, schedule SK9822 or ESC signals, monitor battery voltage, or run
  the complete 1 kHz control loop.
- No verified board pin map, DMA/FlexPWM routing, watchdog, or flash-and-boot
  procedure is present.
- Physical receiver RF-loss behavior, ESC reverse/neutral/signal-loss settings,
  sensor timing/calibration, LED power, and battery divider are unverified.
- No restrained motor bench test or powered robot validation has been recorded.
- Exact ToF product is unresolved across the project docs: Rumba helper targets
  TFmini-S while robosim documentation also names TFmini Plus.
- Cross-repository BOM/model notes also disagree about the ESC family (Repeat
  Vortex AM32 80 A vs. Tekko32 F4 45 A) and LED family (SK9822 vs. APA102).
  Confirm installed labels before finalizing the firmware profile.

## Needed from the hardware team

The outstanding physical facts are itemized with photo/wiring examples in
[TEAM_HARDWARE_REQUEST.md](TEAM_HARDWARE_REQUEST.md). The main blockers are the
actual receiver and ESC variants/configuration, sensor labels and wiring,
Teensy pin reservations, LED count/power, and battery-divider values. If the
board is not wired, the team only needs to say so; software can propose a pin
map after electrical constraints are known.

## What is safe to use now

- Host builds and tests of portable parsing, mapping, LED rendering, sensor
  helpers, DShot encoding, and the vendored robosim core.
- The Teensy target build as a compile/link check.
- Candidate defaults for simulation and non-powered development.

Do not treat the defaults or target build as permission to arm ESCs. ESC output
is not integrated in the Teensy shell, and the provisional neutral/reverse mapping
must not be used until the exact ESC is confirmed and bench-calibrated.

## Suggested next sequence

1. Collect the hardware facts in the team request.
2. Reconcile sensor model names and update the single profile/assumptions pages.
3. Finalize the pin/peripheral plan against the actual board and wiring.
4. Implement UART/I²C/SPI/ADC acquisition with acquisition timestamps and error handling.
5. Implement ESC timer/DMA output, safe disarm/stop policy and watchdog with motors disconnected.
6. Bench-check receiver loss and every signal waveform.
7. Calibrate sensors, LED phase and battery divider.
8. Only then run a restrained, supervised motor test and record results.

For code ownership and the exact file path for each area, see
[PROJECT_GUIDE.md](PROJECT_GUIDE.md).
