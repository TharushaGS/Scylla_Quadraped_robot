#pragma once
#include <stdint.h>

namespace IrSettings {
uint16_t threshold();
bool setThreshold(uint16_t value); // 0..4095; no movement or hardware access
void reset();                     // restore firmware default after MCU startup

enum class Tape { Red, Green, Yellow, White, Black, Unknown, Ambiguous };
struct TapeBand {
  uint16_t low, high;
  bool configured;
};
constexpr Tape colors[] = {Tape::Red, Tape::Green, Tape::Yellow};
const char *name(Tape color);
Tape parseTape(const char *text);
TapeBand band(Tape color);
bool setBand(Tape color, unsigned low, unsigned high);
void clearBands();
Tape classify(uint16_t raw);
bool usable(Tape color); // at least one unambiguous ADC value below/equal to black threshold
}
