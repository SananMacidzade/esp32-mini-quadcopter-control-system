# Known issues and review findings

These are observations from the development history and static review of V5. No new compilation, flashing or hardware tests were performed. Do not operate this prototype in flight in its present state.

| Issue | Evidence / impact |
|---|---|
| Motor order and correction signs | The documented historical motor positions conflict; V5 mixer groups pitch and roll in ways that may not match the earlier diagram. Verify actual physical axes before changing gains. |
| PID inactive at low throttle | Below command 80, all motor outputs are equal. Directional stick changes will not affect the mixer in that range. |
| RF recovery | The receiver retains the most recent arm flag; a new valid armed packet can resume output after a timeout. No mandatory fresh disarm/rearm handshake. |
| IMU failure while running | Failed reads increment counters but do not always invalidate `imuOk`; stale angles can still be used. Initialization also does not check individual register write results. |
| AutoLand | Static throttle cap decreases each loop and is not reset when mode is toggled; no height feedback and no guaranteed motor stop at the end. |
| Yaw | Gyro-only estimate drifts; simple setpoint subtraction across ±180° can produce a discontinuity. |
| ADC | Ideal ADC formula, unconfirmed divider and calibration; USB detection uses voltage below 0.30 V and is not a substitute for a hardware safety interlock. |
| RF band | Legacy channel 108 corresponds to 2508 MHz, outside the usual 2400–2483.5 MHz ISM range; verify local authorization and update both radio endpoints before RF use. |
| Mode flags | Autopilot and Stabilize are not consumed as separate modes in V5. |
| Source comments | Historical telemetry size comment is incorrect; packed telemetry is 17 bytes. |

The source was deliberately not modified. V5.1 and V6 are archived for comparison; they are not presented as fixes for the above issues.
