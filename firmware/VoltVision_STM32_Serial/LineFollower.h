#pragma once
#include <Arduino.h>

// Explicitly started line and grid modes share the calibrated gait and watchdog.
namespace LineFollower {
void reset();
void startButtonSequence(unsigned firstTask);
bool command(int count, char *words[], uint8_t source);
void update();
void sampleGridDuringStep(); // record crossings during actual forward gait frames
void serviceWatchdog(); // called even while a blocking gait services commands
void cancel();          // quiet; used by STOP/OFF/fault and mode changes
bool active();
void heartbeat(uint8_t source);
}
