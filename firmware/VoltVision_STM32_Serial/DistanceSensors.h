#pragma once
#include <Arduino.h>

namespace DistanceSensors {

// Physical order: FRONT, LEFT, RIGHT. A numeric distance is usable only if valid.
struct Reading {
  bool present;
  bool valid;
  uint16_t millimeters;
  uint8_t rangeStatus;
  uint32_t updatedAtMs;
  const char *state;
};

// Explicit SENSORS INIT only, with every servo output disabled. Wire must already
// use PB9/PB8. Restarts that controller with every XSHUT low; leaves PCA outputs
// disabled. XSHUT release requires each module's own appropriate pull-up.
void begin();
// Visits one sensor per 20 ms. Does not wait for a measurement to finish.
void poll(bool frontOnly = false);
// Also expires old samples if a caller has not been able to poll recently.
const Reading &reading(uint8_t index);

} // namespace DistanceSensors
