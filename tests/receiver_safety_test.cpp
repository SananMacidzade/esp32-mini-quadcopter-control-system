#include "../firmware/drone/receiver_safety.h"
#include <cassert>

int main() {
  ReceiverSafety safety;
  safety.accept(true, true);
  assert(!safety.armed);  // Power-up with the transmitter already armed.
  safety.accept(false, false);
  safety.accept(true, true);
  assert(!safety.armed);  // Disarm must also have low throttle.
  safety.accept(false, true);
  safety.accept(true, false);
  assert(!safety.armed);
  safety.accept(true, true);
  assert(!safety.armed);  // Lowering throttle with ARM held is insufficient.
  safety.accept(false, true);
  safety.accept(true, true);
  assert(safety.armed);
  safety.accept(true, false);
  assert(safety.armed);  // Normal throttle changes after intentional arming.
  safety.lock();
  safety.accept(true, true);
  assert(!safety.armed);  // RF/IMU/battery recovery cannot resume outputs.
  safety.accept(false, true);
  safety.lock();
  safety.accept(true, true);
  assert(!safety.armed);  // Another fault invalidates a pending handshake.
  safety.accept(false, true);
  safety.accept(true, true);
  assert(safety.armed);
  safety.accept(false, true);
  assert(!safety.armed);
  // Regression: a single RX FIFO batch must not collapse to its final packet.
  // Firmware calls accept for every validated frame, in this same order.
  struct Frame { bool arm; bool lowThrottle; };
  const Frame fifo[] = {{true, false}, {true, true}};
  for (const Frame &frame : fifo) safety.accept(frame.arm, frame.lowThrottle);
  assert(!safety.armed);  // High ARM edge was rejected; low held ARM stays off.
  const Frame recovery[] = {{false, true}, {true, true}};
  for (const Frame &frame : recovery) safety.accept(frame.arm, frame.lowThrottle);
  assert(safety.armed);
  safety.lock();  // PWM/IMU/battery fault also invalidates FIFO transitions.
  for (const Frame &frame : fifo) safety.accept(frame.arm, frame.lowThrottle);
  assert(!safety.armed);
  assert(wrappedAngleError(-358.0f) == 2.0f);
  assert(wrappedAngleError(358.0f) == -2.0f);
}
