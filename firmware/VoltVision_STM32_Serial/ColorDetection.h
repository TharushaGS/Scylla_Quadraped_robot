#pragma once

#include <stdint.h>

// RGB-only classifier. Thresholds are starting settings for the actual balls,
// fixed grabber geometry and illumination; they are not a factory calibration.
namespace ColorDetection {
struct Settings {
  uint16_t minimumClear = 20;
  // Conservative clipping threshold for the present ~50 ms TCS34725 exposure.
  uint16_t saturation = 21000;
  uint16_t minimumMarginPercent = 20;
  uint8_t confirmationSamples = 3;
  // Larger than the current sensor integration time, to avoid counting the
  // same RGBC register sample when repeated SENSORS commands arrive quickly.
  uint32_t minimumSampleIntervalMs = 60;
  uint32_t staleAfterMs = 1000;
};

struct Reading {
  const char *label;    // RED, GREEN, BLUE or UNKNOWN
  const char *reason;
  bool valid;           // True only for a confirmed, fresh color.
  uint16_t marginPercent; // (winner - runner-up) / runner-up; 100 if runner-up=0.
  uint8_t samples;       // Number of consecutive agreeing, spaced samples.
};

void reset(const Settings &settings = Settings{});
// Call with the raw C/R/G/B sample and its read time, never with a screen's RGB
// values. An invalid transport/sample result immediately clears old evidence.
void update(uint16_t red, uint16_t green, uint16_t blue, uint16_t clear,
            bool valid, uint32_t nowMs);
Reading reading(uint32_t nowMs);
} // namespace ColorDetection
