#pragma once

// No Arduino dependencies: exercised by tests/receiver_safety_test.cpp.
class ReceiverSafety {
 public:
  bool armed = false;

  void lock() {
    armed = false;
    ready = false;
    previousArmRequest = true;  // A held ARM bit is never a new gesture.
  }

  void accept(bool armRequest, bool lowThrottle) {
    if (!armRequest) {
      armed = false;
      ready = lowThrottle;
    } else if (!previousArmRequest && !armed) {
      armed = ready && lowThrottle;
      ready = false;  // Rejecting a high-throttle edge consumes the gesture.
    }
    previousArmRequest = armRequest;
  }

 private:
  bool ready = false;
  bool previousArmRequest = true;
};

inline float wrappedAngleError(float error) {
  while (error > 180.0f) error -= 360.0f;
  while (error < -180.0f) error += 360.0f;
  return error;
}
