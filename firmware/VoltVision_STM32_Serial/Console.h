#pragma once
#include <Arduino.h>

// The firmware uses the HC-05. Host tests capture output through a serial stub.
#if defined(VOLTVISION_HOST_TEST) || !defined(ARDUINO_ARCH_STM32)
#define Console Serial
#else
#include <Print.h>
class RobotConsole : public Print {
public:
  using Print::write;
  size_t write(uint8_t value) override;
};
extern RobotConsole Console;
#endif
namespace Transport {
void begin();
void pump();
int available();
int read();
}
