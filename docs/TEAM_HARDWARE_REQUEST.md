# Rumba: physical facts still needed

Software already handles the driver mapping, failsafe logic, iBUS/CRSF parsing,
TFmini-S frame parsing, H3LIS331DL sample conversion, SK9822 rendering, and
DShot packet construction. The team only needs to report the actual parts,
wiring, configuration and measurements that software cannot infer.

## 1. Receiver and RF link

The intended transmitter is RadioMaster Pocket ELRS in its FCC-region version;
the exact receiver remains unknown. Please provide:

- the receiver make/model/revision and a clear photo of its label and pads;
- whether it is the matching 2.4 GHz ELRS receiver and which serial protocol it
  is configured to output (CRSF, iBUS, or other);
- receiver-to-Teensy signal wire/pad, voltage, polarity/inversion, UART pins,
  and common-ground path;
- transmitter/receiver ELRS firmware and regulatory-domain settings;
- what the receiver outputs after transmitter power-off (silence, held values,
  or repeated fallback frames) and its enable/throttle failsafe values.

CRSF is the current software default and iBUS is also supported. A valid stream
of fallback channel frames may not trigger the firmware's missing-frame timeout,
so the RF-loss behavior must be tested with motors disconnected.

## 2. ESCs, motors and battery

The selected ESC model is the user-linked [Tekko32 2–6S AM32 soldered
model](https://justcuzrobotics.com/products/tekko32-3s-6s-am32-brushless-esc-soldered).
The listing specifies a 45 A continuous rating, AM32 F421 firmware target,
DShot1200 support up to 32 kHz, and a single-direction default. Please confirm
whether this exact model is installed, how many are used, and send a
label/wiring photo. The listing's default is single-direction; Rumba's
robosim controller can produce signed motor outputs. Provide the AM32 firmware
version/settings and whether reversible/3D mode and DShot are configured,
including neutral/deadband, endpoints, brake/coast, idle and signal-loss
behavior. Show which ESC drives each motor, motor direction, signal/ground wires
and Teensy pins.

Also confirm actual Propdrive motor model/quantity and GNB battery count,
cell count, connector/harness layout and purchase status. The pasted BOM has
conflicting battery and ESC inventory entries. If battery voltage is measured,
provide the divider resistor values, ADC pin and sensing-board details.

## 3. Sensors

The intended sensor models are two H3LIS331DL accelerometers and one TFmini-S
ToF sensor. Please send photos of the actual boards and wiring, including:

- accelerometer bus (I²C or SPI), addresses/chip-selects and Teensy pins;
- mounting location and orientation of each accelerometer relative to robot
  body axes;
- TFmini-S UART pins and any baud/output-format changes from its standard
  115,200 baud frame;
- TFmini-S position relative to the robot's rotation center and its facing
  angle relative to the robot body/forward axis; a measured sketch or photo with
  dimensions is sufficient;
- whether the two accelerometers are physically installed and how their
  measurements should map to the robot body.

## 4. Teensy wiring

If anything is already wired, send a clear pin map or photos of the Teensy and
all peripheral connections, including pins reserved for other hardware. If it
is not wired yet, simply say so; the repo has a candidate pin plan we can finalize
once the actual peripheral and ESC requirements are known.

## 5. SK9822 strips and power

The selected strip family is BTF-LIGHTING SK9822, 1 m / 3.3 ft; the initial
estimate was about 4 inches of strip, but it is unclear whether this means per
face or total. Please confirm the actual cut
length/pixel count on each face, whether the faces are separately wired or
daisy-chained, the strip power-supply rating and fuse, ground connection, and
Teensy clock/data pins. Include any level shifter being used.

## Minimum useful reply

Photos of the receiver, ESC(s), sensor boards and mounts, Teensy wiring (if
wired), and LED power/wiring plus the battery-divider resistor values would
resolve most open items. If a part has not been purchased or the board has not
been wired, say so; that is useful status and avoids guessing.
