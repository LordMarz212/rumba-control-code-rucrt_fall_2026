# Rumba: only the hardware facts we still need

This is a request for physical facts, not software design decisions. The intended transmitter is RadioMaster Pocket ELRS in its FCC-region version. The receiver model and receiver output protocol are still unknown; FS-RX2A Pro is only an earlier possibility, not a confirmed choice. We have implemented protocol-neutral control mapping/failsafe logic, an iBUS parser, sensor helpers, and a portable DShot packet encoder. Please do not ask the team to choose code architecture or LED modes.

## 1. Receiver: actual board and signal

Please identify the actual receiver that will bind to the RadioMaster Pocket ELRS. It must be compatible with the intended 2.4 GHz ELRS radio. Do not assume FS-RX2A Pro or iBUS.

Please provide:
- clear photos of both sides of the actual receiver, showing its label/revision and pads/connectors;
- receiver output protocol/interface (for UART output, CRSF, iBUS, SBUS, or other) and the pad/wire that carries it;
- receiver output voltage and whether the signal is inverted;
- the RF band and firmware/configuration shown by the transmitter and receiver, including the ELRS regulatory domain and binding status;
- what happens to the output when the transmitter is switched off: stops, holds last values, or continues sending preset failsafe values. If preset values are used, provide enable-switch and throttle values.

**Why:** the current Rust byte parser supports iBUS only. ELRS UART receivers commonly output CRSF, which would need a protocol adapter before the Teensy code can read it. We need the exact protocol and electrical signal before choosing parser/UART settings or connecting anything to the Teensy's 3.3 V-only GPIO. A receiver may continue sending valid fallback frames after RF loss, so its actual failsafe behavior must be bench-tested.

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
- a CRSF or other receiver parser once the selected receiver's output protocol is confirmed;
- receiver timeout and controlled-stop logic;
- TFmini-S frame parsing and H3LIS331DL register/sample conversion;
- DShot packet construction and DShot rate selection once the exact ESC is identified;
- battery divider math once resistor values are known;
- LED virtual-front rendering, optional patterns, and switch-to-mode mappings;
- Teensy pin assignments if the board is not already wired.

## Minimum useful reply

The most useful first response is **one photo each of the actual receiver, ESC, accelerometer boards, ToF sensor, and Teensy wiring (if wired)**, plus the battery-divider resistor values. We can extract labels and wiring details from those photos and only follow up on facts that remain unreadable.
