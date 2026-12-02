# Rumba Teensy 4.0 firmware

This is the Teensy 4.0 application shell for Rumba. It uses the `teensy4-bsp` runtime and RTIC scheduler, constructs the portable Rumba control layer, and provides a heartbeat task for initial board bring-up.

## Build

```sh
rustup target add thumbv7em-none-eabihf
cargo build --release -p rumba-teensy4 --features firmware --target thumbv7em-none-eabihf
```

## Development defaults

The default software profile and candidate pin assignments are centralized in:

- `rumba_control::profile`
- `firmware/teensy4/src/pin_plan.rs`
- `docs/ASSUMPTIONS.md`

These defaults let host tests and board integration proceed without waiting for every physical measurement. They are not a verified wiring diagram.

## Current hardware boundary

The current RTIC app is still a heartbeat/control-layer construction shell. The next implementation is the board HAL adapter: UART receive tasks, I²C accelerometer acquisition, SPI SK9822 transport, ADC sampling, and a DShot FlexPWM/DMA backend.

**Motor output remains disabled.** Do not arm ESCs using guessed pin routing, 3D-mode settings, or neutral values. The exact installed ESC's reversible mode, neutral/deadband, motor mapping, and signal-loss behavior must be confirmed before motor testing.
