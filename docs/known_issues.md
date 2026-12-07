# Known issues and review findings

These are observations from the development history and the development safety review. Firmware was not flashed and no new hardware tests were performed. Compilation results, where available, are software validation only. Do not operate this prototype in flight in its present state. See [review and test plan](rf-safety-review.md).

| Issue | Evidence / impact |
|---|---|
| Motor order and correction signs | The documented historical motor positions conflict; V5 mixer groups pitch and roll in ways that may not match the earlier diagram. Verify actual physical axes before changing gains. |
| PID inactive at low throttle | Below command 80, all motor outputs are equal. Directional stick changes will not affect the mixer in that range. |
| RF recovery | Development code now locks motor permission after timeout and requires healthy sensors, low-throttle disarm then a new low-throttle arm edge. Physical timeout/recovery testing remains required. |
| IMU failure while running | Development code now inhibits outputs on failed current reads, checks initialization writes and MPU6500 ID, and requires complete startup gyro sampling. Sensor motion/bias and hardware fault behavior remain unverified. |
| AutoLand | Static throttle cap decreases each loop and is not reset when mode is toggled; no height feedback and no guaranteed motor stop at the end. |
| Yaw | Gyro-only estimate still drifts. Development code wraps yaw error and derivative delta across ±180°; physical response is unverified. |
| ADC | Development code uses calibrated millivolts, explicit attenuation and configurable divider/gain/offset, rejects invalid sensing and removes automatic USB bypass. Divider, ADC settling and gain/offset still need measured calibration. |
| RF band | Development channel 76 is 2476 MHz; both endpoints must migrate together. Legacy channel 108 remains only in main/archive. Verify local authorization, interference and transmitter power before use. |
| Mode flags | Autopilot and Stabilize are not consumed as separate modes in V5. |
| Source comments | Telemetry size comment corrected to 17 bytes and compile-time packet-size assertions added; wire layout unchanged. |

Main, V5.1 and V6 archive files remain unchanged. This development branch is not a verified flight release.
