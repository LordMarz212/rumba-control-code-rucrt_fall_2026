# Rumba hardware list and inventory notes

This document preserves the parts and counts from the BOM pasted on 2026-12-03,
plus later hardware choices stated by the user. It does not silently reconcile
conflicting cost, quantity, or purchase-status entries. The source sheet shows
both `330` and `cost: 525`; its currency and total calculation are not stated.

## Current project direction

| Component | Current direction | What remains unverified |
|---|---|---|
| Main controller | Teensy 4.0 | Exact board wiring and reserved pins |
| Radio transmitter | [RadioMaster Pocket M2](https://radiomasterrc.com/products/pocket-radio-controller-m2), ELRS, FCC-region version intended | Exact installed firmware, regulatory domain and configuration |
| Receiver | Compatible ELRS receiver; model not selected/confirmed | Model, RF band, UART output protocol/voltage, channel setup, RF-loss behavior, and whether purchased |
| ToF | TFmini-S Micro LiDAR | Physical label, UART wiring and mount |
| LED | BTF-LIGHTING SK9822 strip, 1 m / 3.3 ft | Actual SKU/density, installed cut count, supply, wiring and fuse; about 4 inches was only an initial estimate, and whether that is per face or total is unspecified |
| ESC | User-specified [Tekko32 2–6S AM32 soldered ESC](https://justcuzrobotics.com/products/tekko32-3s-6s-am32-brushless-esc-soldered) | Quantity and purchase/installation status are not recorded; verify AM32 settings, wiring and reversible/3D behavior before motor use |

The BOM's APA102 LED description and 144 LEDs/m figure predate the direct SK9822
specification. The 144/m density is not confirmed for the actual strip. Likewise,
the older Repeat/Vortex 80 A ESC rows are retained below as inventory history;
the later Tekko32 link is the current intended ESC direction.

## BOM entries as pasted

Costs and weights below are copied as entered. No unit/currency is inferred.

| Part description | BOM model / identifier | Cost | Qty needed | Weight | Purchased / notes in sheet |
|---|---|---:|---:|---:|---|
| Drive motor | Propdrive 2836 1200KV ([CAD](https://grabcad.com/library/propdrive-v2-2836-brushless-outrunner-motor-with-mount-plate-1)) | 18 | 2 | 82 | 6 purchased; note says “have” |
| Battery | Gaoneng GNB 4S 660mAh ([CAD](https://grabcad.com/library/gnb-4s-lihv-lipo-1)) | 21 | 2 | 63 | 6 purchased, but note also says “need to buy” |
| ESC (old placeholder) | Repeat 80A ESC | 38 | 2 | 8 | 5 purchased; note says “update values” |
| Accelerometer | H3LIS331DL | 35 | 2 | 2 | Note says “update values” |
| ToF sensor | TFmini-S Micro LiDAR | 55 | 1 | 12 | 2 purchased; note says “update values” |
| Power switch | Finger Tech Switch | — | — | — | 3 purchased; other fields blank |
| Receiver | “Receiver” (no model) | — | 3 | — | Purchased field says “some amount” |
| Row labeled “microcontroller” | `apa102 led strip 144/m` | 22 | 1 | 5 | 1 purchased; appears mislabeled and is not treated as the MCU |
| LED strip | `apa102 led strip 144/m` | 24 | 1 | 3 | 2 purchased; superseded by the SK9822 direction above |
| Drive bearings | “Bearing” (no model) | — | — | — | 20 purchased |
| Nuts | [McMaster 90923A232](https://www.mcmaster.com/90923A232/) | — | 1 | — | 100 purchased |
| M4 screws, 20 mm | [McMaster 91294A196](https://www.mcmaster.com/91294A196/) | — | 1 | — | 100 purchased |
| M4 screws, 12 mm | [McMaster 91294A192](https://www.mcmaster.com/91294A192/) | — | 1 | — | 100 purchased |
| M4 screws, 16 mm | [McMaster 91294A194](https://www.mcmaster.com/91294A194/) | — | 1 | — | Quantity entered as `1 < qty < 1000` |
| M3 screws, 12 mm | [McMaster 91294A132](https://www.mcmaster.com/91294A132/) | — | 1 | — | Quantity entered as `1 < qty < 1000` |
| M3 screws, 6 mm | [McMaster 91290A111](https://www.mcmaster.com/91290A111/) | — | 1 | — | Quantity entered as `1 < qty < 1000` |
| Machined part | Sent-Cut-Send | 200 | 1 | — | Purchase status blank |
| ESC (extra line) | “ESC vortex 80a” | — | — | — | No quantity, cost, or purchase status provided |
| Transmitter | [RadioMaster Pocket M2](https://radiomasterrc.com/products/pocket-radio-controller-m2) | — | 1 listed | — | Later specified as ELRS / FCC-region version intended |

The sheet also has a top-level `330` entry and a separate `cost: 525` entry. The
battery row says six were purchased and “need to buy” at the same time. The
microcontroller row contains an LED description, so the Teensy 4.0 is recorded
from the user's separate explicit hardware confirmation, not inferred from
that row. “Qty needed = 1” for fasteners may mean one package/line item rather
than one individual fastener; confirm before ordering.

## Firmware impact

- Firmware currently uses a 15-pixel-per-face buffer as a placeholder: roughly
  4 inches × 144 LEDs/m, assuming that estimate applies to each face. That
  assumption and the strip density are unverified. Count the actual cut strip and change
  `LED_PIXELS_PER_FACE` in `crates/rumba-control/src/profile.rs` before LED
  output.
- The receiver profile defaults to CRSF but retains iBUS support. Confirm the
  actual receiver protocol before connecting it to the Teensy UART.
- DShot output is not active. The Tekko32 listing states single-direction
  default configuration; configure and scope-test reversible operation and
  neutral/deadband before enabling signed motor commands.
- Exact motor-to-ESC channel assignment, battery harness, sensor mounts, and
  wiring are not specified by the BOM.
