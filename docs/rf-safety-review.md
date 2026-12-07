# RF safety development review

This document describes `development/rf-safety-review`, not a validated flight release. Main and archived firmware are preserved. No firmware was flashed and no new radio, motor, ADC or flight tests were performed during this review.

## Coordinated RF migration

The receiver and the companion [Arduino Nano controller development branch](https://github.com/SananMacidzade/arduino-nano-custom-radio-controller/tree/development/rf-safety-review) must both use channel **76**, nominal center **2476 MHz**, 250 kbps, address `DRN01`, dynamic payloads and 16-bit RF CRC. This replaces legacy channel 108 (2508 MHz). There is no automatic legacy-channel fallback. Confirm local channel/power rules and interference before transmitting; choosing an ISM-band center is not certification of the assembled radio or antenna.

The fixed-wing aircraft also has a coordinated TX/RX migration, but uses its own protocol and the distinct `PLN01` address. This quadcopter pair retains `DRN01`. The separate address reduces accidental cross-protocol reception; it is not authentication. Both pairs use channel 76 and can still interfere, so power only the intended pair during testing and avoid simultaneous operation until coexistence is measured.

## Receiver arming interlock

At boot, RF timeout, invalid/critical battery reading or IMU failure, motor permission is latched off. A healthy link returning with ARM held cannot restart motors. Recovery requires a valid packet with ARM clear and throttle at or below zero, followed by a later ARM rising edge at low throttle. An ARM edge at positive throttle is rejected; lowering throttle with ARM held cannot complete it. Repeated faults invalidate any pending handshake.

The timeout is checked **before** queued RF packets refresh the timestamp, including after sensor work, and the old RX FIFO is flushed once on entering timeout. Sensors are checked before accepting arming transitions. Every validated packet is processed in FIFO order, so a high-throttle ARM edge cannot be hidden by a later low-throttle ARM packet in the same batch. Payload length, checksum, reserved flags and control bounds are checked before accepting a packet. This is fault handling, not authentication or replay protection: the protocol still has only an XOR checksum and an unauthenticated radio address.

All four motor PWM attachments must succeed before arming is permitted. A failed attachment keeps outputs off and reports error code 6 (`MOTOR_FAIL`); power-cycle and diagnose the PWM allocation rather than expecting automatic recovery. Any unsafe condition resets the arming initialization state, including yaw-setpoint initialization on the next intentional arm.

Telemetry ARM now reports receiver motor permission rather than the transmitter's requested arm flag. Successful RF ACK alone does not confirm motor permission.

## ADC measurement and calibration

GPIO10 uses `analogReadMilliVolts()` at explicit 11 dB attenuation and 12-bit resolution; it no longer assumes ideal 3.3 V full scale. Sixteen samples are averaged every 100 ms and an EMA is retained for display. Critical cutoff checks both the current average and EMA. Missing/shorted/out-of-range sensing inhibits motors, and low ADC voltage no longer enables a permissive USB test mode. A floating disconnected input cannot be reliably diagnosed by software alone.

`BAT_DIVIDER_RATIO=2.0`, `BAT_ADC_GAIN=1.0`, and `BAT_ADC_OFFSET_V=0.0` are historical/default values, **not measured calibration**. The voltage is:

`battery volts = measured ADC pin volts * divider ratio * gain + offset`

Measure the fitted resistor ratio and ADC pin voltage first, including the maximum fully charged battery voltage. The recorded 100 kΩ/100 kΩ divider has high source impedance; inspect settling and any fitted filter capacitor. With propellers removed and motor supply isolated, record two or more known battery voltages and simultaneous ADC millivolts/multimeter readings. After entering the measured divider ratio, calculate gain from the slope and offset from the intercept. Validate an independent third point and repeat under load. Do not copy the historical V5.1 factor 1.04 without new measurements.

Warning (3.55 V) and critical (3.30 V) thresholds are preserved and need validation for the actual cell and load. Default calibration and a plausible ADC number do not prove undervoltage protection works.

## IMU, PID and mixer review

Startup requires the specified MPU6500 identity `WHO_AM_I=0x70`, successful register writes and all 500 gyro calibration reads. A current I2C read failure inhibits output and requires the disarm/rearm handshake after recovery. The sensor must remain stationary during calibration; complete reads do not prove stationarity or bias accuracy.

Yaw error and its derivative delta now take the shortest path across ±180°. PID gains, complementary filter coefficient, activation threshold, physical axes, motor pin order, motor direction assumptions, mixer coefficients and PWM limits are unchanged. The yaw estimate remains gyro-only and will drift. Mixer offset/scaling can couple collective throttle and correction authority; this requires bench measurement rather than guessed gains.

The existing AutoLand code is still an unvalidated loop-count throttle reduction with persistent state and no height feedback. Keep AutoLand off; it is not a verified landing or emergency-stop function. Autopilot and Stabilize flags do not add separate receiver modes in this baseline.

## Required physical verification

1. Remove all propellers and isolate motor power. Verify battery divider, grounds, RF regulator and actual MPU6500 ID; record sensor axes and motor-channel labels physically.
2. Flash both intended endpoints to their development versions. Verify packet format/channel and radio power. Test boot with ARM already requested: all motor outputs must remain off.
3. Confirm low-throttle disarm then new arm works. Test high-throttle arm rejection, lowering throttle while ARM stays high, lost packets, a transmitter reboot, recovery with ARM held, and disconnection longer than 500 ms while packets are queued.
4. Interrupt IMU reads and ADC sensing. Confirm outputs stop and never resume automatically; recover the sensor, then test the complete handshake. Use a scope/logic analyzer to measure actual stop latency, including I2C, ADC and RF work.
5. Calibrate ADC against the multimeter; sweep warning/cutoff thresholds and test loaded voltage sag. Verify an open ADC wire cannot yield a permissive plausible value.
6. With propellers removed, verify each channel individually, then tilt around each known body axis and confirm restorative mixer signs. Establish motor positions and rotations before changing any mapping or PID gain. Check saturation, low-throttle behavior and yaw wrap.
7. Record command timing, packet counts, ACK rate and telemetry freshness under simultaneous OLED/audio activity on the controller. The historical ≥96% ACK report is retained as history, not a result for this branch.

`tests/receiver_safety_test.cpp` exercises the actual pure C++ arming helper, ordered FIFO transitions and yaw-wrap helper. Build with a host C++11 compiler, for example `c++ -std=c++11 tests/receiver_safety_test.cpp -o receiver_safety_test`, then run it. These software tests cannot validate wiring, RF operation or flight.

## Build verification (2026-12-08)

Local Arduino CLI 1.6.0 builds were attempted with AVR core 1.8.8 and ESP32 core 3.3.12. The installed target compilers could not start on Windows (`Illegal System DLL Relocation`), before source compilation. This is an environment failure, not a successful compile. The branch includes `.github/workflows/firmware-safety.yml` to run the actual C++ safety tests and pinned Arduino target builds on Linux; its run status must be checked before flashing. No upload or physical test was performed.

Native C++ regression execution was also attempted using Zig 0.13.0. Its Windows runtime-library/cache subprocesses failed in this execution environment (`Unexpected`), so these tests are **not recorded as passed**. The committed test sources are ready for the Linux workflow. `git diff --check` passed. Physical tests remain pending.

Technical references: [Nordic nRF24L01+ product specification](https://devzone.nordicsemi.com/cfs-file/__key/communityserver-discussions-components-files/4/nRF24L01P_5F00_PS_5F00_v1.0.pdf) (channel center formula), [Espressif Arduino ADC API](https://docs.espressif.com/projects/arduino-esp32/en/latest/api/adc.html) (calibrated millivolt API), and [Arduino CLI action](https://github.com/arduino/setup-arduino-cli).

## Confirmed Linux software validation

The [GitHub Actions run](https://github.com/SananMacidzade/esp32-mini-quadcopter-control-system/actions/runs/47916621350) passed on source commit `42ec53c6959d54e58c0d0af917c186d830032e5c`:

- Actual C++ receiver interlock / queued ARM-high then ARM-low / yaw-wrap regression tests passed with `g++ -std=c++11 -Wall -Wextra -Werror -pedantic`.
- `esp32:esp32:esp32s3`, ESP32 core 3.3.12, Arduino CLI 1.6.0, RF24 1.6.2: compilation passed.
- Flash: 362421 / 1310720 bytes. Static RAM: 24320 / 327680 bytes.

This successful Linux build supersedes the failed local Windows build attempts for software verification only. It does not demonstrate RF range, calibrated ADC accuracy, correct motor/IMU orientation, reliable timing or flight. All physical checks above remain pending.
