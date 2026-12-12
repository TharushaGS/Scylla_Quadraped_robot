#include "Console.h"
#include "RobotConfig.h"
#if !defined(VOLTVISION_HOST_TEST) && defined(ARDUINO_ARCH_STM32)
#include <Serial.h>
namespace {
#if defined(ENABLE_HWSERIAL1)
// DIYMORE's USART1 is PA10 RX / PA9 TX. Reuse the core's hardware port.
Uart &bluetooth = Serial1;
#else
Uart bluetooth(BT_RX_PIN, BT_TX_PIN);
#endif
struct Queue {
  uint8_t bytes[4096];
  size_t head=0, count=0;
  bool dropped=false;
  void push(uint8_t value) {
    if(count==sizeof(bytes)) { dropped=true; return; }
    bytes[(head+count)%sizeof(bytes)]=value; ++count;
  }
  template<class Port> void drain(Port &port) {
    unsigned budget=64;
    while(count && budget-- && port.availableForWrite()>0) {
      port.write(bytes[head]); head=(head+1)%sizeof(bytes); --count;
    }
    if(!count && dropped) {
      dropped=false;
      const char *notice="\n[LOG DROPPED: output exceeded link speed]\n";
      while(*notice) push(*notice++);
    }
  }
} btQueue;
}
RobotConsole Console;
size_t RobotConsole::write(uint8_t value) {
  Transport::pump();
  btQueue.push(value);
  return 1;
}
namespace Transport {
void begin() { bluetooth.begin(BT_BAUD); }
void pump() {
  btQueue.drain(bluetooth);
}
int available() { return bluetooth.available(); }
int read() { return bluetooth.read(); }
}
#endif
