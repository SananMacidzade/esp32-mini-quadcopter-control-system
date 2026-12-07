# V5-based development firmware details

See [RF safety review](rf-safety-review.md) for the branch changes and required physical tests.

## Radio and data formats

This development pair uses `DRN01`, channel 76 (2476 MHz), 250 kbps, maximum PA setting, automatic acknowledgement, dynamic payloads and 16-bit hardware CRC. Update the companion transmitter together; legacy main/archive channel 108 is unchanged. Local channel/power authorization still needs review. The application uses an XOR checksum; this is not cryptographic integrity protection.

The packed control packet is 12 bytes: four signed 16-bit axes (throttle, yaw, pitch, roll), one byte of flags, one 16-bit packet counter, and one checksum byte. The telemetry packet is 17 bytes: four initial bytes (magic 0xA5, version 5, status and error), three signed 16-bit attitude values (degrees × 10), battery millivolts, IMU errors, packet count (three unsigned 16-bit fields), and checksum. The historical source comment says 16 bytes; the actual fields total 17. The historical matching V5 definitions are the same; this repository includes only the receiver sketch.

The companion transmitter send scheduling targets 10 ms; this is not a measured timing result. The receiver prepares ACK data every 20 ms; it may be received by the transmitter on a later packet. Telemetry freshness threshold is 1500 ms. No measured real-time loop frequency is available.

## Control

- Joystick values mapped to -500…500 with a deadband of 18. No learned per-axis endpoints.
- Roll/pitch targets ±25° normal and ±45° sport; yaw target integration nominally up to 120°/s.
- PID gains: roll/pitch 1.20 / 0.040 / 0.180, yaw 2.00 / 0.020 / 0.100. Integral limited ±200, output ±300 or ±200. Experimental values only.
- 20 kHz 10-bit PWM. Armed idle 18, positive throttle mapped from 25 to 900, no automatic USB motor-permission bypass. PID activation at throttle command 80.
- Mixer output is offset and scaled when limits are exceeded. No verified physical mapping. Old notes describe Madgwick and FreeRTOS tasks, but V5 actually uses a single loop and complementary filter, not that architecture.
- Onboard battery update every 100 ms, 16 ADC samples and EMA 0.05. Voltage conversion uses ESP32 millivolt calibration at explicit 11 dB attenuation, with configurable divider/gain/offset. Defaults are not physical calibration; invalid sensing blocks outputs.

The development branch adds a boot/fault receiver arming interlock, live IMU fault gating, checked MPU6500 initialization and yaw-wrap correction. Packet layouts, physical axes, PID gains and mixer coefficients are retained. See [known issues](known_issues.md) and [review](rf-safety-review.md) before hardware tests.
