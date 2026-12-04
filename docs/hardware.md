# Hardware and wiring evidence

## Flight controller pin assignments (V5)

| ESP32-S3 pin | Function |
|---|---|
| GPIO4, 5, 6, 7 | Motor outputs M1, M2, M3, M4 |
| GPIO8 / GPIO9 | IMU SDA / SCL |
| GPIO10 | Battery ADC |
| GPIO11 / GPIO12 / GPIO13 | Radio MOSI / SCK / MISO |
| GPIO14 / GPIO15 | Radio CSN / CE |
| GPIO2 | Onboard buzzer, active-high firmware |

A technical note records M1 front left (CW), M2 rear left (CCW), M3 front right (CCW), M4 rear right (CW). A separate October note contains a conflicting older physical pin mapping. The current physical motor locations and rotation directions are therefore not confirmed. The schematics use only M1–M4 signal names.

## Drone power and components

- Reported 1S Tattu 550 mAh 75C battery and four 8523 motors.
- AO3400 low-side motor drivers and SS310 flyback diodes reported. Gate resistor/pull-down values and exact fitted circuit are not confirmed. The drawn motor channel is a provisional topology, not an inspection of the PCB.
- Battery divider: 100 kΩ / 100 kΩ recorded in the technical note, consistent with the V5 factor of two; verify fitted values.
- Receiver NRF24 supply: dedicated HT7333 regulator reported. 100 µF and 0.1 µF at radio; 470 µF and 0.1 µF at DC-DC converter reported. Input rail, converter output voltage, board supply pin and exact physical connections are not confirmed.
- IMU power and breakout pull-ups must be checked. A separate MPU test used 3.3 V, GPIO8/GPIO9; the actual installed sensor power wiring is not verified.
- IMU earlier called MPU-9265/MPU9250; V5 reads identity but does not require a specific ID. Independent test returned `0x70` (MPU6500 identity). Do not claim a verified 9-axis sensor.
- The notes disagree on propeller diameter (74 vs 75 mm); final takeoff mass and center of gravity not verified.

## Drawings and photo evidence

The five prototype photos show the airframe, four motors, electronics integration and a mass check. The displayed value is 87 g with the battery visible on the scale. Exact final takeoff mass, center of gravity and physical frame dimensions are not verified. Native SolidWorks files and nominal CAD sketch dimensions are documented in [Mechanical design](mechanical_design.md). The SVG/PNG schematic uses matching net labels for connections and common ground. Uncertain power paths are noted; the drawing is not a fabrication document.
