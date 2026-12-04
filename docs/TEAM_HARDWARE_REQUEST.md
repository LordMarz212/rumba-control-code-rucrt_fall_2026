# Rumba: only the hardware facts we still need

This is a request for physical facts, not software design decisions. We have already chosen iBUS as the receiver protocol target, implemented the control mapping and failsafe logic, added sensor protocol helpers, and built the portable DShot packet encoder. Please do not ask the team to choose channel mappings, dead zones, code architecture, or LED modes.

## 1. Receiver: actual board and signal

Target is FlySky FS-RX2A Pro with iBUS and RadioMaster Zorro 4-in-1 using AFHDS 2A.

Please provide:
- clear photos of both sides of the actual receiver, showing its label/revision and pads/connectors;
- which pad/wire will feed the Teensy and whether it is the iBUS output;
- receiver output voltage and whether the signal is inverted;
- what happens to the serial output when the transmitter is switched off: stops, holds last values, or continues sending preset failsafe values. If preset values are used, provide the enable-switch and throttle values.

**Why:** the Rust parser expects iBUS. We need the actual signal pad and electrical level before connecting it to a 3.3 V-only Teensy input. A receiver may continue sending valid serial frames after RF loss, so the actual failsafe behavior must be bench-tested.

## 2. ESC: exact installed model and wiring

Some BOM/study notes mention Tekko32 F4 45A AM32, while the active robosim model lists Repeat Vortex AM32 Drive 80A. Neither document proves which ESC is installed. Holybro and Repeat sell multiple variants with different wiring and specifications.

Please provide:
- exact model/revision (photo of the ESC and label, or purchase link);
- firmware name/version, whether DShot input is enabled, and whether AM32 3D/bidirectional mode is enabled (Rumba's two motor commands can be negative or positive);
- which ESC output/channel drives each motor;
- signal and ground wiring to the Teensy;
- configured neutral/deadband/endpoints, brake-on-stop behavior, motor reversal, idle/minimum, and signal-loss settings, if known.

**Why:** we now have a DShot packet encoder and configurable signed-throttle mapping, but Rumba needs genuine forward/neutral/reverse motor control. If the ESC is not in reversible/3D mode, signed robosim outputs cannot safely be mapped to it as-is. The board-level waveform, neutral/deadband/endpoints, brake/coast behavior, and safe arming must match the installed ESC. We must not guess which channel drives which motor or whether the ESC is configured for DShot.

## 3. Sensors and battery measurement: what is physically installed

The software now includes H3LIS331DL and TFmini-S protocol helpers. The latest design notes list two H3LIS331DL accelerometers and TFmini-S; older notes mention TFmini Plus.

Please provide:
- photo/part number of each accelerometer breakout and the ToF sensor label;
- if already wired: SPI or I²C for the accelerometers, their pins/addresses/chip-selects, and ToF UART pins;
- a photo/sketch showing how the two accelerometers are mounted and oriented relative to the robot body;
- battery-voltage divider resistor values, ADC pin, and any voltage-sense board details.

**Why:** published datasheets tell us how to talk to the chips, but not which breakout boards, buses, pins, orientations, or divider values the robot actually uses. Those details affect acceleration direction/scaling, coherent timestamps, ToF range input, and safe battery-voltage checks.

## 4. Teensy wiring status

If the Teensy or peripherals are already wired, send a clear photo or pin map of all connections and reserved pins.

If it is **not wired yet**, just say so. We can choose a pin assignment ourselves; the team does not need to design one.

**Why:** this only prevents pin/peripheral conflicts. There is no reason to ask the team to select pins before wiring exists.

## 5. LED installation and power

The Rumba control code currently targets BTF-LIGHTING SK9822, 5 V, clock + data; robosim's active robot metadata says APA102. The actual installed family is unconfirmed. We have an SK9822 renderer and byte helper, not a powered board driver.

Please provide:
- actual number of pixels installed on each face (or the exact product variant and cut length);
- whether the two faces are independently wired or daisy-chained;
- the 5 V supply model/current rating and fuse, plus where its ground joins Teensy ground;
- data/clock pin connections if already wired.

**Why:** pixel count determines the fixed-size frame buffers, and the power budget/wiring must be safe. The product family has multiple LED densities and lengths, so the product link alone does not establish how many pixels were installed.

---

## What we do not need the team to decide

We can handle all of this in software:
- iBUS parsing, channel mapping, stick inversion, dead zones, throttle scaling, and enable-switch behavior;
- receiver timeout and controlled-stop logic;
- TFmini-S frame parsing and H3LIS331DL register/sample conversion;
- DShot packet construction and DShot rate selection once the exact ESC is identified;
- battery divider math once resistor values are known;
- LED virtual-front rendering, optional patterns, and switch-to-mode mappings;
- Teensy pin assignments if the board is not already wired.

## Minimum useful reply

The most useful first response is **one photo each of the actual receiver, ESC, accelerometer boards, ToF sensor, and Teensy wiring (if wired)**, plus the battery-divider resistor values. We can extract labels and wiring details from those photos and only follow up on facts that remain unreadable.
