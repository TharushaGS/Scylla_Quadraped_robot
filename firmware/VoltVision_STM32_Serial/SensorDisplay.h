#pragma once
#include <Arduino.h>
#include <Wire.h>

// Optional 128x64 I2C OLED. The caller owns and initializes the auxiliary bus.
// SH1106's library also begins that same bus internally; initialize only while
// idle with servos off. Never pass the primary PCA9685 bus to this module.
// Controller selection is explicit: an I2C ACK cannot identify SSD1306/SH1106.
namespace SensorDisplay {
enum class Driver { SSD1306, SH1106 };
enum class EyeExpression { OPEN, BLINK, HAPPY, WINK };
bool begin(TwoWire &bus, Driver driver, uint8_t address);
void end();
bool ready();
// Up to eight rows of 21 ASCII characters, using the built-in 6x8 font.
// Extra rows/columns are clipped. No motion or servo state is modified.
bool showLines(const char *const lines[], uint8_t count);
// Draw a face on an already initialized display. Gaze is clamped to -5..5
// pixels; WINK closes the viewer-right eye. This sends one complete frame,
// so call only while idle or at a reached motion waypoint, not during a step.
bool showEyes(EyeExpression expression, int8_t gaze = 0);
const char *error();
}
