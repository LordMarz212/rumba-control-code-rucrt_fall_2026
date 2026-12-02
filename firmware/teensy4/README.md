# Rumba Teensy 4.0 firmware shell

This package is the beginning of the actual board application. It uses the maintained `teensy4-bsp` runtime and RTIC scheduler, constructs the portable `RumbaFirmware` control layer, and runs a slow onboard-LED heartbeat.

**Safety boundary:** this milestone deliberately does not configure receiver UART, sensors, ESC outputs, or SK9822 output. It cannot spin the motors. No motor output is enabled until the physical ESC variant, signal wiring, sensor wiring, and board pin map have been confirmed and the hardware drivers have been reviewed.

Build the board image with:

```sh
rustup target add thumbv7em-none-eabihf
cargo build --release -p rumba-teensy4 --features firmware --target thumbv7em-none-eabihf
```

The Teensy 4 BSP provides the board runtime and memory map. A subsequent step will add a `.hex` conversion command using `cargo-binutils` / LLVM `objcopy` and the Teensy Loader.

Next integrations: iBUS UART + RF-loss verification; TFmini-S UART; dual H3LIS331DL SPI/I²C acquisition and timestamping; battery ADC; DShot timer/DMA output; SK9822 SPI/DMA output and external power; watchdog and hard fault policy.
