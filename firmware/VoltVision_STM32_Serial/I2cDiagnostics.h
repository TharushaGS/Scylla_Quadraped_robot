#include "Console.h"
#pragma once
#include "RobotConfig.h"
#include <stdio.h>

// Snapshot only: never reconfigure the pins or clear controller error flags.
// Called between transactions, not from an interrupt or during robot movement.
namespace I2cDiagnostics {
inline void primary(const char *stage) {
  char text[160];
#if defined(STM32F407xx)
  // Read SR2 before SR1: SR1 followed by SR2 can clear the ADDR flag.
  const uint32_t sr2 = I2C1->SR2;
  const uint32_t sr1 = I2C1->SR1;
  const uint32_t cr1 = I2C1->CR1;
  snprintf(text, sizeof(text),
    "I2C1 [%s] SDA=%d SCL=%d CR1=0x%04lX SR1=0x%04lX SR2=0x%04lX BUSY=%u",
    stage, digitalRead(PCA_SDA_PIN), digitalRead(PCA_SCL_PIN),
    (unsigned long)cr1, (unsigned long)sr1, (unsigned long)sr2,
    (unsigned)((sr2 & I2C_SR2_BUSY) != 0));
#else
  snprintf(text, sizeof(text), "I2C1 [%s] SDA=%d SCL=%d", stage,
    digitalRead(PCA_SDA_PIN), digitalRead(PCA_SCL_PIN));
#endif
  Console.println(text);
}
}
