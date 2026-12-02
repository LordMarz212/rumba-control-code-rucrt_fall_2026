# Rumba default profile and assumptions

This file records the defaults used to keep development moving. A default is not proof that the physical robot is wired or configured this way. All tunable values are centralized in `crates/rumba-control/src/profile.rs` and the Teensy pin plan.

## Active software defaults

| Setting | Default | Why this is a reasonable starting point | Confidence |
|---|---:|---|---|
| Radio protocol | FlySky iBUS | Explicit project decision | Chosen |
| Receiver UART | 115200, 8N1 | Standard iBUS channel stream | Documented |
| Channel mapping | AETR; CH3 throttle, CH1/2 translation, CH5 enable | Common channel order; easy to remap | Assumption |
| Receiver timeout | 100 ms | About 10 missed 10 ms update intervals; conservative startup timeout | Software default |
| Channel range | 750–2250 µs | Broad sanity envelope around typical 1000–2000 µs channels | Software default |
| Max spin | 3000 RPM | Existing Rumba robosim target | Existing design |
| Control task | 1 kHz | Matches the simulation sensor profile and gives bounded update cadence | Engineering target |
| TFmini-S UART | 115200, 8N1 | Documented default | Documented |
| Accelerometer | H3LIS331DL, ±400 g, 1 kHz | Existing robosim Rumba profile | Existing design; physical variant unverified |
| Accelerometer bus | I²C0, 400 kHz; addresses 0x18 and 0x19 | Two devices can share bus if SA0 straps differ | Candidate only |
| ESC protocol | DShot600 | Conservative common digital ESC rate; AM32/Tekko product support must match exact ESC | Candidate only |
| ESC direction | Reversible/3D mode; 48 / 1048 / 2047 with 8-count deadband | Needed because robosim motor duties are signed | Unverified; never arm on guess |
| SK9822 pixels | 60 per face | Reasonable initial buffer/renderer size | Placeholder; count actual pixels |
| SK9822 brightness | 8/31 | Conservative startup brightness | Software default |
| LED phase offset | 0 rad, normal index direction | Neutral starting point; easy calibration | Placeholder |
| Battery ADC | Disabled until divider calibration | Avoid false voltage/arming decisions | Safety choice |

## Candidate Teensy 4.0 pin plan

These are proposed assignments for a board that has not yet been wired. They are deliberately centralized in `firmware/teensy4/src/pin_plan.rs`.

| Function | Candidate connection |
|---|---|
| iBUS receiver RX | Serial1 RX, pin 0 |
| TFmini-S RX | Serial2 RX, pin 7 |
| Both H3LIS331DL sensors | I²C0 SDA 18 / SCL 19, addresses 0x18 and 0x19 |
| SK9822 clock/data | SPI0 SCK 13 / MOSI 11 |
| Left/right ESC signals | pins 2 and 3 (FlexPWM/DMA capability must be verified in the implementation) |
| Battery divider ADC | A0 / pin 14 (disabled until actual divider is measured) |
| Built-in LED | pin 13; conflicts with SPI SCK, so do not use heartbeat LED while SPI0 LED transport is active |

This is a resource plan, not a verified board wiring diagram. If the robot is already wired differently, change this one file rather than scattering pin numbers through drivers. Verify peripheral mux and DMA routing before enabling outputs.

## Deliberately disabled until measured

- Battery voltage interlock: resistor divider and maximum pack voltage are unknown.
- Motor arming/output: exact ESC, firmware, reversible mode, neutral, deadband, and motor mapping are unknown.
- LED power budget: exact strip count, pixel count, supply, and wiring are unknown.
- Physical accelerometer calibration and body-axis transforms.
- LED phase offset/direction calibration.

## Safety rule

Placeholders may be used for host tests, compilation, simulation, and non-powered bring-up. They must not enable ESC output. On first board bring-up, keep motors disconnected and use a logic analyzer/oscilloscope to verify receiver, sensor, LED, and ESC signal waveforms. Only enable motor output after confirming the exact ESC's reversible mode and neutral behavior, then test with wheels/robot restrained and a separate power cutoff available.
