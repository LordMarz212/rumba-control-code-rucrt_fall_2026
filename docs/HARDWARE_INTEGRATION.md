# Hardware integration

## Portable software already implemented

- iBUS and CRSF channel decoders behind a shared `ReceiverFrame` interface;
- remappable channel controls, throttle/translation mapping, and failsafe stop
  plus toggle-off recovery logic;
- adapter from `RobotOperator` and sensor measurements into vendored robosim
  `control-core` and back to robot feedback;
- TFmini-S UART frame parser and H3LIS331DL register/sample helpers;
- two-face virtual-front renderer and SK9822 byte framing;
- battery-divider conversion helper and DShot packet/timer-tick calculations;
- centralized profile and candidate Teensy 4.0 pin plan.

These are portable building blocks, not complete board drivers. The Teensy
application currently boots an RTIC/BSP heartbeat and constructs `RumbaFirmware`;
it does not configure peripherals or operate the robot. See
[project status](PROJECT_STATUS.md) for the remaining firmware steps.

## Radio and receiver

The intended transmitter is a RadioMaster Pocket with ELRS in its FCC-region
version. The exact receiver is still unknown. The Teensy profile selects CRSF as
a provisional default: the decoder handles standard 16-channel packed frames,
and its serial profile is 420,000 baud, 8N1. iBUS is also supported at 115,200
baud, 8N1. Select the decoder only after confirming the receiver's configured
UART protocol, signal voltage/polarity, and wiring. Teensy GPIO is 3.3 V; verify
compatibility and common ground before connecting.

The parser validates frame CRC and timeout, but it cannot independently prove
that the RF link is alive if the receiver continues sending fallback channel
frames. Configure the receiver to make enable OFF and throttle minimum on RF
loss if supported, then bench-test transmitter power-off and receiver restart.
Do not assume channel value `000` is a universal kill signal. For U.S. operation,
ExpressLRS identifies `Regulatory_Domain_ISM_2400` as its non-EU 2.4 GHz domain;
confirm the Pocket and selected receiver use matching firmware/domain and only
authorized settings. A matching domain does not replace the device's equipment
authorization or the FCC Part 15 operating conditions. See the [ExpressLRS
firmware options](https://www.expresslrs.org/quick-start/firmware-options/) and
[47 CFR Part 15](https://www.ecfr.gov/current/title-47/chapter-I/subchapter-A/part-15).

## Sensors

### TFmini-S

The selected intended ToF model is TFmini-S. Its helper parses the standard
nine-byte UART frame and checksum and converts range to metres. The profile uses
115,200 baud, 8N1. The candidate Teensy RX pin is Serial2 RX / pin 7; verify
actual wiring and the sensor label before connection. The board integration
still needs to timestamp samples, check signal quality/range validity, handle
UART errors, and place valid measurements into robosim `Input`.

### H3LIS331DL

The portable helper provides WHO_AM_I validation, 1 kHz XYZ and ±400 g register
values, burst-read conversion, and signed axis mapping. Two sensors are in the
BOM. I²C pins 18/19 and addresses 0x18/0x19 are candidates only; breakout boards,
bus choice, straps, mount orientation, pair timing and calibration are unknown.
The board layer must read both close in time and rotate them to the body axes
expected by robosim.

### Battery voltage

The divider math helper exists, but battery monitoring is deliberately disabled.
The resistor values, ADC connection, maximum pack voltage and calibration are
unknown. Do not use a software estimate as an arming interlock until measured
against a meter.

## ESC and motors

The user specified the [Tekko32 2–6S AM32 soldered ESC](https://justcuzrobotics.com/products/tekko32-3s-6s-am32-brushless-esc-soldered).
The seller lists a 45 A continuous rating, AM32_TEKKO32_F421 firmware target,
DShot1200 support up to 32 kHz, and a **single-direction default**. The BOM's
older Repeat/Vortex 80 A rows remain unresolved inventory history. The specified
model is known; quantity and purchase/installation status are not recorded.

The current profile uses DShot600 as a candidate and the portable code can
encode DShot packets and timer values. There is no Teensy waveform backend and
no motor output in the app. Robosim motor duties are signed, so the selected ESC
must be configured for the correct reversible/3D mode and its actual neutral,
deadband, endpoints, brake/coast and signal-loss behavior must be measured.
Confirm ESC quantity, motor assignment and rotation. Keep motors disconnected
for waveform bring-up; do not enable the signed mapping based on defaults.

## SK9822 strip

The user-selected strip is BTF-LIGHTING SK9822, 1 m / 3.3 ft. The initial
installation estimate is about 4 inches; it is not specified whether that
length is per face or total. The BOM's 144 LEDs/m value belongs to an older
APA102 description and is not confirmed for this SK9822 SKU.
The code currently allocates 15 pixels per face as an editable placeholder.
Count the actual cut strip before LED output.

The renderer and byte framing are implemented; SPI/DMA output, two-face wiring,
strip orientation, supply, grounding, fuse, level shifting and power budget are
not. Use an external 5 V supply sized for the measured strip, common the signal
ground appropriately, and verify logic-level compatibility before connecting
Teensy outputs. Do not power the strip from a Teensy GPIO. Calibrate phase offset
and direction on the assembled robot.

## Candidate pin map and remaining board work

Candidate assignments are centralized in
[`firmware/teensy4/src/pin_plan.rs`](../firmware/teensy4/src/pin_plan.rs), with
confidence notes in [assumptions](ASSUMPTIONS.md). Pin 13 is both the proposed
SPI clock and onboard LED, so the heartbeat LED must be removed or moved before
using the LED SPI assignment. FlexPWM/DMA routing still needs implementation
and verification.

To finish flashable robot firmware, implement verified UART, I²C/SPI and ADC
drivers, bounded sensor acquisition, an RTIC control task at the measured
cadence, conversion to robosim `Input`, ESC scheduling/error handling, watchdog
safe outputs, and LED transport. Then scope signals with motors disconnected,
bench-test RF and sensor loss, calibrate and record a restrained robot test.

## References

- [ExpressLRS firmware options](https://www.expresslrs.org/quick-start/firmware-options/)
- [ExpressLRS serial protocols](https://www.expresslrs.org/software/serial-protocols/)
- [RadioMaster Pocket M2 product](https://radiomasterrc.com/products/pocket-radio-controller-m2)
- [Tekko32 product specifications and default configuration](https://justcuzrobotics.com/products/tekko32-3s-6s-am32-brushless-esc-soldered)
- [AM32 ESC settings guide](https://github.com/am32-firmware/am32-wiki/blob/main/docs/guides/ESC-Settings-Explained.md)
- [Benewake TFmini-S user manual](https://ai.benewake.com/en/resources/technical-documents/tfmini-s-user-manual/)
- [ST H3LIS331DL application note](https://www.st.com/resource/en/application_note/an5881-h3lis331dl-highg-400-g-full-scale-lowpower-3axis-digital-accelerometer-stmicroelectronics.pdf)
- [BTF-LIGHTING SK9822 product](https://www.btf-lighting.com/products/1-sk9822-led-pixel-strip-data-and-clock-dc5v) and [SK9822 datasheet](https://cdn-shop.adafruit.com/product-files/2239/SK9822_SHIJI.pdf)
- [PJRC Teensy 4.0 specifications](https://www.pjrc.com/store/teensy40.html)
