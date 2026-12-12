#pragma once
#include <Arduino.h>

namespace ManualHome {
void reset();
void cancel();
bool editing();
bool hasSaved();
bool gaitLocked();
void status();
void activate(uint32_t interval_ms);
bool command(int count, char *words[], uint8_t source);
}
