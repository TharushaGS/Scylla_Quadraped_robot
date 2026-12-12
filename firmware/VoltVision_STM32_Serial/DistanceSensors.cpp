#include "Console.h"
#include "DistanceSensors.h"
#include "RobotConfig.h"
#include "I2cDiagnostics.h"
#include <Wire.h>
#include <Adafruit_VL53L0X.h>

namespace DistanceSensors {
namespace {
constexpr uint8_t SENSOR_COUNT = 3;
constexpr uint8_t DEFAULT_ADDRESS = 0x29;
constexpr uint8_t MODEL_ID_REGISTER = 0xC0;
constexpr uint8_t MODEL_ID = 0xEE;
constexpr uint8_t ADDRESS_REGISTER = 0x8A;
constexpr uint8_t INTERRUPT_STATUS_REGISTER = 0x13;
constexpr uint8_t NEW_SAMPLE_READY = 0x04;
constexpr uint32_t POLL_INTERVAL_MS = 20;
constexpr uint32_t STALE_AFTER_MS = 1000;
constexpr uint16_t SAMPLE_PERIOD_MS = 100;
constexpr uint32_t TIMING_BUDGET_US = 33000;

Adafruit_VL53L0X sensors[SENSOR_COUNT];
Reading readings[SENSOR_COUNT] = {
  {false, false, 0, 255, 0, "NOT INITIALIZED"},
  {false, false, 0, 255, 0, "NOT INITIALIZED"},
  {false, false, 0, 255, 0, "NOT INITIALIZED"}
};
const Reading invalidIndex = {false, false, 0, 255, 0, "INVALID INDEX"};
bool running[SENSOR_COUNT] = {};
bool initialized = false;
uint8_t nextSensor = 0;
uint32_t lastPollMs = 0;
// Last time each module's result was cleared or observed not ready.
uint32_t emptySince[SENSOR_COUNT] = {};
const char *const names[SENSOR_COUNT] = {"FRONT", "LEFT", "RIGHT"};

void transferError(uint8_t address, uint8_t reg, unsigned code) {
  char text[90];
  snprintf(text, sizeof(text), "ToF I2C failure: addr=0x%02X reg=0x%02X code=%u%s",
    address, reg, code, code == 100 ? " (short read)" : " (Wire endTransmission)");
  Console.println(text);
  I2cDiagnostics::primary("transfer failed");
}

bool responds(uint8_t address) {
  Wire.beginTransmission(address);
  return Wire.endTransmission() == 0;
}

// Adafruit's VL53L0X platform layer does not propagate every Wire failure.
// These checked transactions supplement the public library Status result.
bool readByte(uint8_t address, uint8_t reg, uint8_t &value) {
  Wire.beginTransmission(address);
  Wire.write(reg);
  const uint8_t status = Wire.endTransmission(false);
  if (status != 0) { transferError(address, reg, status); return false; }
  if (Wire.requestFrom(address, (size_t)1, true) != 1) {
    transferError(address, reg, 100); return false;
  }
  value = Wire.read();
  return true;
}

bool hasExpectedIdentity(uint8_t address) {
  uint8_t value = 0;
  return readByte(address, MODEL_ID_REGISTER, value) && value == MODEL_ID;
}

void invalidate(uint8_t index, const char *state) {
  readings[index].valid = false;
  readings[index].millimeters = 0;
  readings[index].rangeStatus = 255;
  readings[index].state = state;
}

void shutDown(uint8_t index, const char *state) {
  // Isolate this failed/reset sensor from 0x29 without disturbing its peers.
  digitalWrite(TOF_XSHUT_PINS[index], LOW);
  running[index] = false;
  readings[index].present = false;
  invalidate(index, state);
}

void connectionFault(uint8_t index) {
  // With the color sensor on I2C2, a reply at 0x29 on this bus indicates an
  // unassigned/reset ToF. Recovery always requires explicit SENSOR INIT.
  const bool defaultPresent = responds(DEFAULT_ADDRESS);
  shutDown(index, defaultPresent ? "RESET / INIT REQUIRED" : "MISSING / I2C ERROR");
}

void expire(uint8_t index, uint32_t now) {
  if (running[index] && (uint32_t)(now - readings[index].updatedAtMs) > STALE_AFTER_MS)
    invalidate(index, "STALE / NO NEW SAMPLE");
}

bool checkpoint(const char *stage) {
  I2cDiagnostics::primary(stage);
  Wire.beginTransmission(PCA_ADDRESS);
  const uint8_t status = Wire.endTransmission();
  Console.print("  PCA 0x40 probe: "); Console.println(status);
  if (status == 0) return true;
  I2cDiagnostics::primary("PCA probe failed");
  // Stop here instead of running lengthy library initialization on a broken bus.
  // No implicit recovery while polling and no automatic servo re-enabling.
  for (uint8_t i = 0; i < SENSOR_COUNT; ++i)
    shutDown(i, "BUS CHECK FAILED / INIT REQUIRED");
  initialized = false;
  return false;
}
} // namespace

void begin() {
  initialized = false;
  nextSensor = 0;
  Console.println("ToF init diagnostics v2; Wire codes: 0=OK, 2=address NACK, 3=data NACK, 4=bus/timeout.");
  I2cDiagnostics::primary("before restart");
  digitalWrite(PCA_OE_PIN, HIGH); // caller has already required every output OFF

  // Hold every device down before releasing any one of them. HIGH on an
  // open-drain output releases the line; it does not apply STM32 3.3 V to XSHUT.
  for (uint8_t i = 0; i < SENSOR_COUNT; ++i) {
    digitalWrite(TOF_XSHUT_PINS[i], LOW);
    pinMode(TOF_XSHUT_PINS[i], OUTPUT_OPEN_DRAIN);
    running[i] = false;
    readings[i] = {false, false, 0, 255, millis(), "NOT FOUND"};
  }
  delay(10);

  // Explicit INIT only: reset the STM32 I2C controller with all ToFs shut down.
  // This does not reset the PCA or modify its calibrated pulse timing.
  Wire.end();
  Wire.begin(); // preserves PB9/PB8 configured by ServoDriver
  delay(1);
  Wire.setClock(I2C_CLOCK_HZ);
  delay(1);
  if (!checkpoint("after restart; all XSHUT low")) return;

  // An address still present with every XSHUT low means isolation is not
  // working (or another device occupies the reserved address). Do not risk
  // assigning several sensors the same address.
  bool collision = responds(DEFAULT_ADDRESS);
  for (uint8_t i = 0; i < SENSOR_COUNT; ++i)
    collision = responds(TOF_ADDRESSES[i]) || collision;
  if (collision) {
    for (uint8_t i = 0; i < SENSOR_COUNT; ++i)
      invalidate(i, "CHECK XSHUT / ADDRESS CONFLICT");
    return;
  }

  for (uint8_t i = 0; i < SENSOR_COUNT; ++i) {
    Console.print("ToF "); Console.print(names[i]); Console.println(": releasing XSHUT");
    digitalWrite(TOF_XSHUT_PINS[i], HIGH);
    delay(10);
    if (!responds(DEFAULT_ADDRESS) || !hasExpectedIdentity(DEFAULT_ADDRESS)) {
      shutDown(i, "NOT FOUND / CHECK XSHUT");
      Console.println("  No verified sensor at 0x29.");
      if (!checkpoint("missing sensor")) return;
      continue;
    }

    // The library internally calls Wire.begin(). We never reset the PCA or
    // replace Wire's configured pins; INIT is permitted only with servos OFF.
    const bool started = sensors[i].begin(TOF_ADDRESSES[i], false, &Wire,
                                        Adafruit_VL53L0X::VL53L0X_SENSE_DEFAULT);
    Console.print("  Library begin: "); Console.print(started ? "OK" : "FAILED");
    Console.print("; status="); Console.println((int)sensors[i].Status);
    // Leave time for the final STOP before setClock reconfigures the controller.
    delay(1);
    Wire.setClock(I2C_CLOCK_HZ);
    delay(1);
    if (!checkpoint("after library begin")) return;
    uint8_t actualAddress = 0;
    if (!started || sensors[i].Status != VL53L0X_ERROR_NONE ||
        !hasExpectedIdentity(TOF_ADDRESSES[i]) ||
        !readByte(TOF_ADDRESSES[i], ADDRESS_REGISTER, actualAddress) ||
        (actualAddress & 0x7F) != TOF_ADDRESSES[i]) {
      shutDown(i, "INITIALIZATION FAILED");
      Console.println("  Identity/address verification FAILED.");
      continue;
    }
    if (!sensors[i].setMeasurementTimingBudgetMicroSeconds(TIMING_BUDGET_US) ||
        sensors[i].Status != VL53L0X_ERROR_NONE ||
        !sensors[i].startRangeContinuous(SAMPLE_PERIOD_MS) ||
        sensors[i].Status != VL53L0X_ERROR_NONE) {
      shutDown(i, "CONTINUOUS START FAILED");
      Console.println("  Continuous ranging start FAILED.");
      continue;
    }
    running[i] = true;
    readings[i] = {true, false, 0, 255, millis(), "WAITING FOR SAMPLE"};
    emptySince[i] = millis();
    Console.print("  "); Console.print(names[i]); Console.println(" initialized; ranging started.");
    if (!checkpoint("after continuous start")) return;
  }
  if (!checkpoint("ToF init complete")) return;
  initialized = true;
  lastPollMs = millis() - POLL_INTERVAL_MS;
}

void poll(bool frontOnly) {
  if (!initialized) return;
  const uint32_t now = millis();
  for (uint8_t i = 0; i < SENSOR_COUNT; ++i) expire(i, now);
  if ((uint32_t)(now - lastPollMs) < POLL_INTERVAL_MS) return;
  lastPollMs = now;
  const uint8_t i = frontOnly ? 0 : nextSensor;
  if (!frontOnly) nextSensor = (nextSensor + 1) % SENSOR_COUNT;
  if (!running[i]) return;

  uint8_t interruptStatus = 0;
  if (!readByte(TOF_ADDRESSES[i], INTERRUPT_STATUS_REGISTER, interruptStatus)) {
    connectionFault(i);
    return;
  }
  const bool ready = sensors[i].isRangeComplete();
  // isRangeComplete() also returns true on error: checking Status is mandatory.
  if (sensors[i].Status != VL53L0X_ERROR_NONE) {
    shutDown(i, "RANGE DRIVER ERROR / INIT");
    return;
  }
  if (!ready || (interruptStatus & 0x07) != NEW_SAMPLE_READY) {
    emptySince[i] = now;
    return;
  }

  // This reads an already completed result and clears its interrupt. It does
  // not start a single shot or wait for one; no rangingTest/waitRangeComplete.
  const uint16_t distance = sensors[i].readRangeResult();
  const uint8_t rangeStatus = sensors[i].readRangeStatus();
  if (sensors[i].Status != VL53L0X_ERROR_NONE) {
    shutDown(i, "RESULT / INTERRUPT ERROR");
    return;
  }
  if (!readByte(TOF_ADDRESSES[i], INTERRUPT_STATUS_REGISTER, interruptStatus)) {
    connectionFault(i);
    return;
  }

  readings[i].present = true;
  readings[i].rangeStatus = rangeStatus;
  // After a long idle interval the first interrupt can hold an old result.
  // Use the earliest possible result time so it cannot appear newly measured.
  readings[i].updatedAtMs = emptySince[i];
  emptySince[i] = now;
  readings[i].valid = rangeStatus == 0 && distance != 0xFFFF;
  readings[i].millimeters = distance;
  readings[i].state = readings[i].valid ? "OK" : "INVALID RANGE";
}

const Reading &reading(uint8_t index) {
  if (index >= SENSOR_COUNT) return invalidIndex;
  expire(index, millis());
  return readings[index];
}
} // namespace DistanceSensors
