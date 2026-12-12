#pragma once
#include <Arduino.h>
namespace Corridor { struct Frame; }
namespace SensorChecks {
void begin();                         // local inputs only; no sensor/display I2C startup
void update();                        // called by idle main loop; skips busy motion
bool taskButtonPressed();
void clearButtonSelection();
bool prepareTaskSensors(unsigned firstTask, bool needColor);
void buttonMessage(const char *title, const char *detail);
void pauseDiagnostics();
void beginBallColor();
const char *pollBallColor();
void printBallColorReading();
void endBallColor();
bool command(int count, char *words[]); // true if this module recognized the command
void printHelp();
void readIr(uint16_t values[8]);       // fresh local ADC only, no I2C or movement
bool courseFrontRange(uint16_t &mm, uint32_t &sampleTime);
// Poll one scheduled device, then snapshot the latest readings from all three.
void corridorRanges(Corridor::Frame &frame);
void beginWaveEyes();                 // only after successful motion preflight
void waveEyes(uint8_t frame);         // render only at a completed gesture waypoint
void endWaveEyes();                   // restore selected eyes/data screen, even on STOP
}
