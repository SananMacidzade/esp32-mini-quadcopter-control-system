# ESP32-S3 Mini Quadcopter Control System

An experimental brushed-motor mini quadcopter with a custom ESP32-S3 flight controller, IMU attitude estimation, PID motor control and wireless ACK telemetry.

![Assembled mini quadcopter](images/05_assembled_quadcopter.jpg)

## Development safety review

This `development/rf-safety-review` branch changes firmware; main and archived versions remain unchanged. It coordinates channel 76 (2476 MHz) with the companion controller, adds a receiver disarm/rearm interlock after faults, checks live IMU data, uses calibrated ADC millivolt conversion, and fixes yaw-error wrapping. No new physical tests or flight results are claimed. See [review, calibration procedure and required bench tests](docs/rf-safety-review.md).

## Project Status

**Built prototype — bench testing and control development.** The communication problem was resolved after improvements to the RF power supply; communication is operational. Throttle response and telemetry were reported working. Stable hover and reliable roll, pitch and yaw control have not been demonstrated. This repository documents the drone itself; the [Arduino Nano Custom Radio Controller](https://github.com/SananMacidzade/arduino-nano-custom-radio-controller) is a companion project, not part of this firmware package.

## Project Objective

The aim is to develop and understand a small flight control system from individual electronic components. The work covers mechanical CAD design in SolidWorks, mechanical assembly, embedded programming, sensor integration, motor drivers, radio communication, power supply debugging and experimental control algorithms.

## System Architecture

```mermaid
flowchart LR
    TX[External radio controller] -->|Control packets| RF[nRF24L01 receiver]
    RF -->|ACK telemetry| TX
    RF -->|SPI| MCU[ESP32-S3 SuperMini]
    MCU -->|Status and telemetry| RF
    IMU[MPU6500 IMU] -->|I2C| MCU
    BAT[1S LiPo battery] --> ADC[Voltage divider]
    ADC -->|ADC| MCU
    MCU -->|Four PWM channels| DRV[AO3400 motor drivers]
    BAT -->|Motor supply| DRV
    DRV --> MOT[Four brushed coreless motors]
    MCU --> BZ[Buzzer]
```

The controller receives commands and validates packets. It reads the IMU, estimates attitude, calculates control corrections and sends PWM signals to four motor drivers. Battery and attitude information are prepared for radio acknowledgements. The diagram shows the functional architecture, not a complete power wiring plan.

## Technical Specifications

| Parameter | Specification |
|---|---|
| Flight controller | ESP32-S3 SuperMini |
| Airframe | Custom plywood cross frame; SolidWorks design files included |
| Motors | 4 × 8523 brushed coreless motors (reported) |
| Propellers | Approximately 74–75 mm (historical notes differ) |
| Motor drivers | AO3400 N-channel MOSFETs; SS310 flyback diodes (reported) |
| Battery | 1S Tattu 550 mAh 75C LiPo (reported) |
| Mass check | 87 g displayed in photographed configuration with battery on scale |
| Receiver | nRF24L01, SPI, channel 76 (2476 MHz), 250 kbps, address `DRN01`; update companion TX together |
| Receiver power | Dedicated HT7333 3.3 V regulator (reported) |
| IMU | MPU6500, WHO_AM_I: `0x70`, I2C address `0x68` |
| V5 IMU ranges | ±4 g accelerometer, ±500 °/s gyroscope |
| Motor PWM | 20 kHz, 10-bit, software maximum 900/1023 |
| Telemetry | Attitude, battery estimate, status flags, IMU and packet counters |

The mass photo records one configuration, not a verified final takeoff weight. The caliper photo documents a physical dimensional check. Separate CAD screenshots show nominal sketch dimensions of 115.00 mm between opposite motor-hole centers and 116.90 mm across the outside edges in another view. These values are not confirmed measurements of the final built frame.

## Mechanical Design — SolidWorks

The airframe was designed as a cross-shaped structure with four circular motor mounts and cutouts in the arms and central area. These cutouts reduce the amount of material while providing space for the electronics. Structural strength and mass savings were not quantified.

![Airframe CAD sketch](images/06_airframe_cad_isometric.webp)

The supplied dimensioned sketch shows a nominal 115.00 mm distance between opposite motor-hole centers. A separate sketch view shows a 116.90 mm outside-to-outside horizontal dimension. These are different dimension references, and the revision relationship between the two views has not been verified. Neither value is presented as a measured dimension of the final prototype.

![Dimensioned airframe sketch](images/08_airframe_cad_dimensioned_sketch.webp)

[Overall dimension view](images/07_airframe_cad_overall_dimension.webp) · [Mechanical design notes and native SolidWorks files](docs/mechanical_design.md)

The three original SolidWorks part files are included in `hardware/cad/`. They are editable CAD source files, not newly exported or verified manufacturing drawings.

## Hardware Components and Electrical Schematic

The wooden frame supports four motors, motor driver circuits and a central electronics assembly. The photographs show the controller board, IMU breakout, radio module and hand-wired electronics. The component identities and pin assignments below are based on the development notes and V5 source.

![Drone electrical schematic](hardware/drone_schematic.png)

[SVG drawing](hardware/drone_schematic.svg) · [Hardware and pin mapping](docs/hardware.md)

The drawing is a partial reconstruction, not an inspected as-built schematic. Unknown supply paths, gate resistor values and physical motor positions are marked for verification. It must not be used as a complete assembly guide without checking the actual hardware.

## Software Architecture

The main sketch is [drone.ino (V5)](firmware/drone/drone.ino). It includes direct IMU register access, startup gyro calibration, attitude estimation, radio packet validation, ACK telemetry, battery monitoring, motor mixing and PWM outputs.

V5 is the preferred development baseline, not a verified flight release. Main and archived source remain preserved; this branch contains the safety changes documented in [the development review](docs/rf-safety-review.md). Earlier versions and later experiments are stored in the [firmware archive](archive/README.md). The matching external transmitter is needed to exchange the V5 packet format; see [software and protocol notes](docs/software.md).

## Control Algorithms

At startup, 500 gyroscope samples are used to estimate offsets. A complementary filter (alpha = 0.98) combines accelerometer angles and integrated gyro data to estimate roll and pitch. Relative yaw is integrated from the Z-axis gyro and has no absolute heading reference.

PID controllers calculate corrections from attitude setpoints. A four-motor mixer combines these corrections with throttle and limits the PWM outputs. In V5, PID is enabled only when throttle command reaches 80. The physical motor mapping and correction signs still need verification, and the gains are experimental.

## Operating Modes and Features

| Feature | Status |
|---|---|
| Throttle control | Motor response reported |
| Normal / Sport | ±25° / ±45° angle limits implemented, flight response not validated |
| Arming | Receiver permission requires healthy sensors and low-throttle disarm then a new low-throttle ARM edge after boot/fault |
| Attitude control | PID implemented; directional response remains unresolved |
| RF failsafe | Motor stop after 500 ms without a valid packet; latched disarm/rearm recovery implemented, physical timing unverified |
| Battery monitoring | Warning at 3.55 V and critical stop at 3.30 V; millivolt ADC conversion and invalid-sensor lockout; physical calibration pending |
| ACK telemetry | Reported working with matching V5 transmitter |
| AutoLand | Experimental throttle reduction only; no verified landing function |
| Autopilot / Stabilize flags | Present in packet format, not separate receiver modes in V5 |

## Engineering Challenges and Solutions

| Challenge | Action and outcome |
|---|---|
| Unstable RF communication | Resolved the communication problem by improving the RF power supply with a separate HT7333 regulator and decoupling; ACK success reportedly reached at least 96%. |
| Firmware compilation | Worked through conflicting declarations in earlier versions and reorganized IMU, motor and radio code. |
| Low motor idle response | Adjusted startup and idle PWM; equal motor response is not yet confirmed. |
| Battery reading error | Compared firmware reading with a multimeter; V5.1 tried a new calibration factor, but final accuracy is unverified. |
| Roll, pitch and yaw response | Tried revised PID settings and activation threshold in V5.1; little improvement was reported. Further diagnosis is needed. |

## Testing and Results

| Test | Observed or reported result |
|---|---|
| Mechanical assembly | Physical prototype assembled with four motors and central electronics; see gallery |
| Mass check | Scale displays 87 g with the prototype and battery on it |
| RF communication | At least 96% ACK success reported after power improvements; test conditions not fully recorded |
| Motor response | Throttle responded, directional control remained unreliable |
| Telemetry | Reported working with the V5 pair |
| Battery voltage | Firmware about 3.65 V versus 3.80–3.81 V on multimeter |
| Hover | Rearward drift reported; stable controlled flight not confirmed |
| V5.1 experiment | Uploaded and tested, little improvement reported |

[Testing notes](docs/testing.md) distinguish observed behavior from implemented but unverified functions.

## Project Gallery

### Initial mechanical assembly
![Plywood airframe with four motors and propellers](images/01_airframe_and_motors.webp)

### Electronics integration and dimensional check
![Electronics assembly beside a caliper](images/02_electronics_and_dimension_check.webp)

### Prototype mass check
![Prototype and battery on a digital scale displaying 87](images/03_prototype_mass_check.webp)

### Assembled prototype
![Top view of assembled drone and electronics](images/04_assembled_prototype_top_view.webp)

All five prototype photographs and three CAD screenshots were supplied by the project author. They document hardware development, not proof of flight. See [image notes](docs/photos.md) for captions and the separate upload error screenshot.

## Current Limitations

- Reliable attitude control and stable hover are not verified.
- Motor positions, rotation directions and correction signs need physical confirmation.
- New RF/IMU/battery interlocks require propeller-free fault-injection and timing tests before use.
- Yaw is gyro-only and drifts; battery ADC calibration is incomplete.
- Channel 76 must be flashed on both intended endpoints. Verify local RF rules, interference and transmitter power; do not mix aircraft and quadcopter protocols.

See [known issues](docs/known_issues.md) for the detailed static review.

## Future Improvements

Confirm the actual wiring and IMU axes, verify channel and mixer behavior in safe bench tests, validate the new failsafe interlock, calibrate battery sensing, and evaluate motor consistency and center of gravity. A FlySky i-BUS receiver is a possible future alternative, not an implemented feature. No autonomous navigation or controlled flight performance is claimed.

## Repository Structure

```text
README.md
.gitignore
firmware/
  drone/drone.ino
hardware/
  drone_schematic.png
  drone_schematic.svg
  cad/
    frame_8523_son.SLDPRT
    frame_8523_3d.SLDPRT
    part1.SLDPRT
docs/
  hardware.md
  mechanical_design.md
  software.md
  testing.md
  known_issues.md
  photos.md
  repository_info.md
images/
  prototype photographs, CAD screenshots and development screenshot
archive/
  README.md and historical drone sketch folders
```

## Setup and Usage

Use Arduino IDE with ESP32 Arduino Core 3.x and the RF24 library (TMRh20). SPI and Wire are built in. Open `firmware/drone/drone.ino` and select the board settings appropriate for the ESP32-S3 SuperMini. Exact library versions were not recorded. The separate handheld controller must use the coordinated development channel 76 and compatible V5 protocol; its firmware is outside this repository. The source was not newly compiled or flashed during portfolio preparation.

**Bench testing only:** Remove propellers and disconnect motor power during wiring checks. Verify power connections and radio settings before use. Keep the IMU still during startup calibration. Use Serial Monitor at 115200 baud for diagnosis. Do not attempt flight until control direction, failsafe and sensor fault behavior are verified.

## Project Context

Personal engineering portfolio project focused on embedded systems, electronics integration and experimental flight control. It is separate from the fixed-wing RC aircraft project and the modular avionics diploma project.
