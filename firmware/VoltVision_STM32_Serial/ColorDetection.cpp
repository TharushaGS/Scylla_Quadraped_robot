#include "ColorDetection.h"

namespace ColorDetection {
namespace {
enum class Winner : uint8_t { NONE, RED, GREEN, BLUE };
Settings configuration;
Winner candidate = Winner::NONE;
Reading result = {"UNKNOWN", "not initialized", false, 0, 0};
bool haveSample = false;
uint32_t sampleTime = 0;

const char *name(Winner winner) {
  switch (winner) {
    case Winner::RED: return "RED";
    case Winner::GREEN: return "GREEN";
    case Winner::BLUE: return "BLUE";
    default: return "UNKNOWN";
  }
}

void clearEvidence(const char *reason) {
  candidate = Winner::NONE;
  result = {"UNKNOWN", reason, false, 0, 0};
}

void reject(const char *reason, uint32_t nowMs) {
  clearEvidence(reason);
  haveSample = true;
  sampleTime = nowMs;
}
} // namespace

void reset(const Settings &settings) {
  configuration = settings;
  if (configuration.confirmationSamples == 0) configuration.confirmationSamples = 1;
  if (configuration.staleAfterMs == 0) configuration.staleAfterMs = 1;
  haveSample = false;
  sampleTime = 0;
  clearEvidence("waiting for samples");
}

void update(uint16_t red, uint16_t green, uint16_t blue, uint16_t clear,
            bool valid, uint32_t nowMs) {
  if (!valid) {
    reject("invalid sample or sensor unavailable", nowMs);
    return;
  }
  if (clear >= configuration.saturation || red >= configuration.saturation ||
      green >= configuration.saturation || blue >= configuration.saturation) {
    reject("saturated; reduce illumination", nowMs);
    return;
  }
  if (clear < configuration.minimumClear || (red == 0 && green == 0 && blue == 0)) {
    reject("too little light", nowMs);
    return;
  }

  const uint16_t channels[3] = {red, green, blue};
  unsigned winningIndex = 0;
  for (unsigned i = 1; i < 3; ++i) {
    if (channels[i] > channels[winningIndex]) winningIndex = i;
  }
  const uint16_t largest = channels[winningIndex];
  uint16_t second = 0;
  for (unsigned i = 0; i < 3; ++i) {
    if (i != winningIndex && channels[i] > second) second = channels[i];
  }
  const uint32_t differencePercent = uint32_t(largest - second) * 100U;
  if (largest == second || differencePercent < uint32_t(second) * configuration.minimumMarginPercent) {
    reject("RGB channels too close", nowMs);
    return;
  }

  // Unsigned subtraction deliberately supports millis() wrapping.
  if (haveSample && uint32_t(nowMs - sampleTime) >= configuration.staleAfterMs) {
    clearEvidence("waiting for fresh samples");
  }
  if (haveSample && uint32_t(nowMs - sampleTime) < configuration.minimumSampleIntervalMs) return;
  haveSample = true;
  sampleTime = nowMs;

  const Winner winner = static_cast<Winner>(winningIndex + 1);
  if (winner != candidate) {
    candidate = winner;
    result.samples = 1;
  } else if (result.samples < configuration.confirmationSamples) {
    ++result.samples;
  }
  const uint32_t margin = second ? differencePercent / second : 100;
  result.marginPercent = uint16_t(margin > 65535U ? 65535U : margin);
  result.valid = result.samples >= configuration.confirmationSamples;
  result.label = result.valid ? name(winner) : "UNKNOWN";
  result.reason = result.valid ? "confirmed RGB winner" : "confirming consecutive samples";
}

Reading reading(uint32_t nowMs) {
  if (haveSample && uint32_t(nowMs - sampleTime) >= configuration.staleAfterMs) {
    return {"UNKNOWN", "stale; waiting for new sample", false, 0, 0};
  }
  return result;
}
} // namespace ColorDetection
