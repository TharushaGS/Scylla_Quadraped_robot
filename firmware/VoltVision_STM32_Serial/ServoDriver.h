#pragma once
#include <Arduino.h>

// The only module that talks to the PCA9685. Physical order is FL/FR/BL/BR, C/F/T.
namespace ServoDriver {
bool begin();                    // OE high; initialize and leave every channel off
bool poll();                     // periodic I2C/configuration health check
bool ready();
const char *error();
bool off();                      // OE high FIRST; clear channels where communication works
bool activatePose(const float angles[4][3]);
bool writePose(const float angles[4][3]);
bool activateSingle(int leg, int joint, float angle);
bool activateNext(int leg, int joint, float angle); // retain previously enabled legs
bool legEnabled(int leg, int joint);
bool writeGripper(float angle);
bool releaseGripper();
bool gripperEnabled();
float gripperAngle();
uint16_t legPulseUs(float angle); // preserves old integer Servo.write conversion
}
