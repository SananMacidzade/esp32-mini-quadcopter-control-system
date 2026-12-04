# Testing and development evidence

## Observed or reported results

- Photographs show a built airframe, electronics integration and a digital scale displaying 87 g with the battery on the scale. No final takeoff weight or exact physical dimensions are claimed. The CAD design dimensions are recorded separately in [Mechanical design](mechanical_design.md).

- Radio ACK success reportedly reached at least 96% after dedicated NRF supply and decoupling. This is not calibrated RSSI or a range test. Exact environment and sample count are not recorded.
- Throttle and telemetry functioned; roll/pitch/yaw response remained unsatisfactory. Rearward drift and suspected CG/vibration were reported; neither root cause was isolated.
- Some motors failed to spin at low idle; startup and idle values were adjusted. No repeatable four-motor thrust test is recorded.
- ADC estimate: about 3.65 V vs multimeter 3.80–3.81 V. V5.1 changed ADC factor to 1.04 but no verified recalibration is available.
- V5.1 was uploaded with little improvement. Later V6 caused OLED/buzzer problems per discussion; V5 remained the preferred basic code.
- Early V3 compiler log contains duplicated `DronePID`, PID instances and conflicting `updateAngles()` return types. An earlier upload attempt failed because COM15 was busy or unavailable (see [screenshot](../images/serial_upload_error.png)). Neither is evidence of flight performance.

## IMU identification context

A separate avionics experiment with a similar sensor returned ID `0x70` (MPU6500). It is not proof of the installed drone chip identity. No independent IMU test sketch or experimental sensor results from that other project are included here.

## Next verification steps

With propellers removed, verify actual sensor axes, radio inputs, motor channel mapping, PWM responses and correction signs. Check safe arming, signal loss/recovery and IMU fault handling before flight. No controlled hover or reliable flight has been demonstrated.
