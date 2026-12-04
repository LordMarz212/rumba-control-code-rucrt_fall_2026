# Rumba defaults and assumptions

These values let software development proceed while the robot is being wired.
They are not evidence that installed hardware matches the profile. Change
software defaults in `crates/rumba-control/src/profile.rs` and candidate pins in
`firmware/teensy4/src/pin_plan.rs`.

## Active profile

| Setting | Current value | Status / what must be confirmed |
|---|---|---|
| Main controller | Teensy 4.0 | User-confirmed target; actual board wiring is not documented |
| Transmitter | RadioMaster Pocket ELRS, FCC-region version intended | User direction; confirm the exact transmitter firmware, regulatory domain and power settings |
| Receiver | ELRS-compatible UART receiver; exact model unknown | Confirm model, band, UART output, signal voltage/polarity and loss behavior |
| Receiver protocol | CRSF selected as the provisional firmware profile; iBUS parser also supported | CRSF is common for ELRS UART receivers, but check the selected receiver's configuration |
| CRSF UART | 420,000 baud, 8N1 | Protocol default; hardware UART setup is not yet integrated |
| iBUS UART | 115,200 baud, 8N1 | Used only if the receiver is configured for iBUS |
| Channel map | AETR placeholder: CH3 throttle, CH1/2 translation, CH5 enable | Inspect actual Pocket model setup and receiver output before operation |
| Receiver timeout | 100 ms | Software default; verify against receiver frame cadence and configured RF-loss output |
| Channel range | 750–2,250 μs | Software sanity range, not calibration |
| Spin target ceiling | 3,000 RPM | Existing robosim Rumba profile; not a hardware-validated operating limit |
| Control cadence | 1 kHz target | Not yet scheduled or measured on Teensy |
| Accelerometers | H3LIS331DL; two listed in BOM; helper configured for ±400 g, 1 kHz | Model is design input; verify breakout boards, bus, orientation and calibration |
| ToF sensor | TFmini-S Micro LiDAR | User-confirmed intended model; confirm the physical label and UART wiring |
| ToF UART | 115,200 baud, 8N1 | TFmini-S standard-frame default; board UART not configured |
| LEDs | BTF-LIGHTING SK9822, 1 m / 3.3 ft strip | User-confirmed family/product length; confirm actual cut, pixel count and power wiring |
| LED count | 15 pixels per face in the software buffer | Placeholder based on the approximate 4-inch estimate and the BOM's nominal 144 LEDs/m. It is not confirmed that 4 inches is per face; density/count on the actual SK9822 strip is unverified |
| LED brightness | 8/31 | Conservative software value; no output transport is enabled |
| ESC | User-specified Tekko32 2–6S AM32 soldered product from the supplied link | Model is known; quantity and purchase/installation status are unrecorded. Seller lists single-direction default; signed/reverse operation requires configured and verified AM32 3D mode |
| ESC signal | DShot600 candidate | Profile helper supports DShot rates; listing says this Tekko32 variant supports DShot1200, but actual ESC setup and Teensy output timing are unverified |
| Reversible DShot mapping | 48 / 1,048 / 2,047 with 8-count gap | Placeholder only. Confirm AM32 mode, neutral, deadband, endpoints, brake/coast, motor mapping and loss behavior before enabling |
| Battery | GNB 4S 660 mAh listed; two needed in BOM | Inventory is contradictory: six purchased and “need to buy” both appear. Confirm pack count, wiring, polarity and maximum voltage |
| Battery measurement | Disabled | Divider values, ADC wiring and calibration are unknown |

### Radio region

FCC-region hardware is the intended U.S. setup. Verify the Pocket and receiver
firmware use a matching, locally appropriate ELRS regulatory domain and
authorized settings. A product-region label alone does not confirm the installed
firmware or configuration. ExpressLRS identifies `Regulatory_Domain_ISM_2400`
as its non-EU 2.4 GHz firmware domain; confirm the TX and RX builds and their
authorized power/settings against the [ExpressLRS firmware options](https://www.expresslrs.org/quick-start/firmware-options/).
FCC Part 15 operation is also subject to the device's equipment authorization
and operating conditions; see [47 CFR Part 15](https://www.ecfr.gov/current/title-47/chapter-I/subchapter-A/part-15).

### Candidate Teensy 4.0 pin plan

These are software proposals only. They are not a wiring instruction until
checked against the physical board, pin mux and existing harness.

| Function | Candidate assignment |
|---|---|
| Receiver UART RX | Serial1 RX, pin 0 |
| TFmini-S UART RX | Serial2 RX, pin 7 |
| Two accelerometers | I²C0 SDA 18 / SCL 19, addresses 0x18 and 0x19 |
| SK9822 clock/data | SPI0 SCK 13 / MOSI 11 |
| Left/right ESC signals | pins 2 and 3, FlexPWM/DMA routes not implemented or verified |
| Battery divider ADC | A0 / pin 14, disabled |
| Board heartbeat LED | pin 13; conflicts with the proposed SK9822 SPI clock |

The Teensy GPIO uses 3.3 V logic. Verify every peripheral signal level and common
ground; do not connect a 5 V signal directly to a Teensy input.

## Deliberately not enabled

- ESC output and motor arming: firmware has no board output backend, and
  reversible mode/neutral are not physically confirmed.
- Battery interlock: divider and ADC calibration are unknown.
- Sensor acquisition: the parsers/register helpers do not configure Teensy buses.
- LED transmission: the renderer does not configure SPI/DMA, level shifting or
  external 5 V power.
- Watchdog and safe-output response to a stalled control loop.
- Physical axis, LED phase and motor-direction calibration.

Use placeholders for host development and non-powered bring-up only. They do not
authorize energizing motors or powering the LED strip from a Teensy GPIO.
