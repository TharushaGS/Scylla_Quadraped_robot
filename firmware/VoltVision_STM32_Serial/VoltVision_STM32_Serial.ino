// VoltVision
#include <Arduino.h>
#include "RobotConfig.h"
#include "RobotState.h"
#include "ServoDriver.h"
#include "Motion.h"
#include "SerialCommands.h"
#include "SensorChecks.h"
#include "Console.h"
#include "LineFollower.h"
#include "Gripper.h"
#include "ManualHome.h"

#if !defined(ARDUINO_ARCH_STM32)
#error "Select Generic STM32F4 series / DIYMORE STM32F407VGT."
#endif

void setup() {
  // First action disables servo outputs through OE, before peripheral setup.
  digitalWrite(PCA_OE_PIN, HIGH);
  pinMode(PCA_OE_PIN, OUTPUT);
  pinMode(LED_BUILTIN, OUTPUT);
  Transport::begin();
  LineFollower::reset();
  reset_gripper_presets();
  ManualHome::reset();
  for (int leg = 0; leg < 4; ++leg)
    for (int joint = 0; joint < 3; ++joint) last_angle[leg][joint] = NAN;
  ServoDriver::begin(); // remains inactive; failures appear in STATUS
  SensorChecks::begin(); // local input setup; I2C sensors require SENSORS INIT
}

void loop() {
  service_hardware();
  read_serial();
  SensorChecks::update(); // measurement/stream/display updates while idle only
  LineFollower::update(); // explicit line or grid start; one checked gait cycle at a time
  Transport::pump();
  digitalWrite(LED_BUILTIN, ((millis() / 500) & 1) ? HIGH : LOW);
}
