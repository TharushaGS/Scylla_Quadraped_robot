#include "IrSettings.h"
#include "RobotConfig.h"
#include <string.h>

namespace IrSettings {
namespace {
uint16_t blackThreshold = IR_BLACK_THRESHOLD_ADC;
TapeBand bands[3] = {};
}
uint16_t threshold() { return blackThreshold; }
bool setThreshold(uint16_t value) {
  if (value > 4095) return false;
  blackThreshold = value;
  return true;
}
void clearBands() { for (auto &b : bands) b = {}; }
void reset() { blackThreshold = IR_BLACK_THRESHOLD_ADC; clearBands(); }

const char *name(Tape color) {
  switch (color) {
    case Tape::Red: return "RED";
    case Tape::Green: return "GREEN";
    case Tape::Yellow: return "YELLOW";
    case Tape::White: return "WHITE";
    case Tape::Black: return "BLACK";
    case Tape::Ambiguous: return "AMBIGUOUS";
    default: return "UNKNOWN";
  }
}

Tape parseTape(const char *text) {
  if (!strcmp(text, "WHITE")) return Tape::White;
  if (!strcmp(text, "BLACK")) return Tape::Black;
  for (Tape color : colors) if (!strcmp(text, name(color))) return color;
  return Tape::Unknown;
}

TapeBand band(Tape color) {
  if (color > Tape::Yellow) return {};
  return bands[static_cast<unsigned>(color)];
}

bool setBand(Tape color, unsigned low, unsigned high) {
  if (color > Tape::Yellow || low > high || high > 4095) return false;
  bands[static_cast<unsigned>(color)] = {uint16_t(low), uint16_t(high), true};
  return true;
}

Tape classify(uint16_t raw) {
  if (raw > 4095) return Tape::Unknown;
  if (raw > blackThreshold) return Tape::Black;
  Tape result = Tape::Unknown;
  for (Tape color : colors) {
    const TapeBand b = band(color);
    if (!b.configured || raw < b.low || raw > b.high) continue;
    if (result != Tape::Unknown) return Tape::Ambiguous;
    result = color;
  }
  return result;
}

bool usable(Tape color) {
  const TapeBand b = band(color);
  if (!b.configured) return false;
  for (unsigned raw = b.low; raw <= b.high && raw <= blackThreshold; ++raw)
    if (classify(raw) == color) return true;
  return false;
}
}
