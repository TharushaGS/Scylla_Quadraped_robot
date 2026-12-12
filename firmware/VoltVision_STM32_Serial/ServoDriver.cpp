#include "ServoDriver.h"
#include "RobotConfig.h"
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <math.h>
#include <string.h>

namespace ServoDriver {
namespace {
Adafruit_PWMServoDriver pwm(PCA_ADDRESS, Wire);
bool driver_ready = false;
bool output_enabled = false;
bool active[16] = {};
uint16_t last_ticks[16] = {};
uint8_t prescale = 0;
uint32_t last_check_ms = 0;
float gripper_angle = NAN;
const char *last_error = "Driver not initialized.";

void disableOutputs() {
  digitalWrite(PCA_OE_PIN, HIGH);
  output_enabled = false;
}

bool fail(const char *message) {
  disableOutputs(); // independent of I2C: also works if SDA/SCL is disconnected
  driver_ready = false;
  memset(active, 0, sizeof(active));
  last_error = message;
  return false;
}

bool readRegister(uint8_t reg, uint8_t &value) {
  Wire.beginTransmission(PCA_ADDRESS);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(PCA_ADDRESS, (size_t)1, true) != 1) return false;
  value = Wire.read();
  return true;
}

bool checkRegisters() {
  uint8_t mode1, mode2, actual_prescale;
  if (!readRegister(PCA9685_MODE1, mode1) || !readRegister(PCA9685_MODE2, mode2) ||
      !readRegister(PCA9685_PRESCALE, actual_prescale))
    return fail("PCA9685 I2C read failed. Check VCC/GND/SDA/SCL/address; then HOME.");
  // Detect a powered-off/restarted PCA, incorrect frequency, sleeping oscillator,
  // changed output polarity, or disabled auto-increment.
  if ((mode1 & 0x70) != MODE1_AI || (mode2 & 0x1F) != MODE2_OUTDRV ||
      actual_prescale != prescale)
    return fail("PCA9685 configuration changed or power was interrupted. Send HOME.");
  return true;
}

bool setChannel(uint8_t channel, uint16_t ticks) {
  if (!driver_ready) return false;
  if (active[channel] && last_ticks[channel] == ticks) return true;
  // Unlike writeMicroseconds(), setPWM returns whether the I2C write succeeded.
  if (pwm.setPWM(channel, 0, ticks) != 0)
    return fail("PCA9685 I2C write failed; outputs disabled. Check wiring; then HOME.");
  last_ticks[channel] = ticks;
  active[channel] = true;
  return true;
}

bool pulseTicks(uint16_t us, uint16_t &ticks) {
  const float tick_us = (prescale + 1.0f) * 1000000.0f / PCA_OSCILLATOR_HZ;
  const long value = lroundf(us / tick_us);
  if (value < 1 || value > 4095) return fail("Invalid pulse-width configuration.");
  ticks = (uint16_t)value;
  return true;
}

bool validateLeg(int leg, int joint, float angle) {
  return leg >= 0 && leg < 4 && joint >= 0 && joint < 3 && isfinite(angle) &&
    angle >= servo_min_angle[leg][joint] && angle <= servo_max_angle[leg][joint] &&
    angle >= 0 && angle <= 180;
}

bool preparePose(const float angles[4][3], uint16_t ticks[4][3]) {
  for (int leg = 0; leg < 4; ++leg)
    for (int joint = 0; joint < 3; ++joint) {
      if (!validateLeg(leg, joint, angles[leg][joint]))
        return fail("Invalid servo angle; outputs disabled.");
      if (!pulseTicks(legPulseUs(angles[leg][joint]), ticks[leg][joint])) return false;
    }
  return true;
}

void enableOutputs() {
  digitalWrite(PCA_OE_PIN, LOW);
  output_enabled = true;
}
} // namespace

uint16_t legPulseUs(float angle) {
  // Old sketch rounded the angle, then Servo.write used integer Arduino map().
  const long degrees = lroundf(angle);
  return (uint16_t)(SERVO_MIN_US + degrees * (SERVO_MAX_US - SERVO_MIN_US) / 180L);
}

bool begin() {
  // OE MUST be connected. A board-appropriate pull-up is additionally required
  // for disabled outputs while the STM32 itself is held in reset (see README).
  digitalWrite(PCA_OE_PIN, HIGH);
  pinMode(PCA_OE_PIN, OUTPUT);
  disableOutputs();
  driver_ready = false;
  memset(active, 0, sizeof(active));
  memset(last_ticks, 0, sizeof(last_ticks));
  gripper_angle = NAN;

  bool occupied[16] = {};
  for (int i = 0; i < 4; ++i)
    for (int j = 0; j < 3; ++j) {
      uint8_t channel = servo_channel[i][j];
      if (channel >= 16 || occupied[channel]) return fail("Duplicate/invalid servo channel in RobotConfig.h.");
      occupied[channel] = true;
    }
  if (GRIPPER_CHANNEL >= 16 || occupied[GRIPPER_CHANNEL])
    return fail("Invalid gripper channel in RobotConfig.h.");
  if (PCA_OSCILLATOR_HZ < 20000000UL || PCA_OSCILLATOR_HZ > 30000000UL ||
      SERVO_FREQUENCY_HZ < 40 || SERVO_FREQUENCY_HZ > 60 ||
      SERVO_MIN_US < 400 || SERVO_MAX_US > 2600 || SERVO_MIN_US >= SERVO_MAX_US)
    return fail("Invalid frequency/pulse calibration in RobotConfig.h.");

  Wire.setSDA(PCA_SDA_PIN);
  Wire.setSCL(PCA_SCL_PIN);
  Wire.begin();
  Wire.setClock(I2C_CLOCK_HZ);
  if (!pwm.begin()) return fail("PCA9685 not found. Check 3.3V VCC, GND, PB9 SDA, PB8 SCL, address.");
  pwm.setOscillatorFrequency(PCA_OSCILLATOR_HZ);
  pwm.setPWMFreq(SERVO_FREQUENCY_HZ);
  // Explicit MODE2: non-inverted, totem pole, change on STOP, OE high => low.
  Wire.beginTransmission(PCA_ADDRESS);
  Wire.write(PCA9685_MODE2);
  Wire.write((uint8_t)MODE2_OUTDRV);
  if (Wire.endTransmission() != 0) return fail("PCA9685 output-mode initialization failed.");
  prescale = (uint8_t)(lroundf((float)PCA_OSCILLATOR_HZ / (4096.0f * SERVO_FREQUENCY_HZ)) - 1);
  if (!checkRegisters()) return false;
  driver_ready = true;
  if (!off()) return false;
  last_check_ms = millis();
  last_error = "None";
  return true;
}

bool ready() { return driver_ready; }
const char *error() { return last_error; }

bool poll() {
  if (!driver_ready) return false;
  if ((uint32_t)(millis() - last_check_ms) < DRIVER_CHECK_INTERVAL_MS) return true;
  last_check_ms = millis();
  return checkRegisters();
}

bool off() {
  disableOutputs(); // do this before any transaction that could time out
  memset(active, 0, sizeof(active));
  if (!driver_ready) return false;
  for (uint8_t ch = 0; ch < 16; ++ch)
    if (pwm.setPWM(ch, 0, 4096) != 0) return fail("PCA9685 channel-off write failed; OE remains disabled.");
  return true;
}

bool activatePose(const float angles[4][3]) {
  uint16_t ticks[4][3];
  if (!driver_ready || !preparePose(angles, ticks) || !checkRegisters() || !off()) return false;
  for (int leg = 0; leg < 4; ++leg)
    for (int joint = 0; joint < 3; ++joint)
      if (!setChannel(servo_channel[leg][joint], ticks[leg][joint])) return false;
  enableOutputs(); // all initial pulses loaded; no transient default positions
  return true;
}

bool writePose(const float angles[4][3]) {
  uint16_t ticks[4][3];
  if (!driver_ready || !output_enabled || !preparePose(angles, ticks)) return false;
  for (int leg = 0; leg < 4; ++leg)
    for (int joint = 0; joint < 3; ++joint) {
      if (!active[servo_channel[leg][joint]]) return fail("Leg output inactive. Send HOME.");
      if (!setChannel(servo_channel[leg][joint], ticks[leg][joint])) return false;
    }
  return true;
}

bool activateSingle(int leg, int joint, float angle) {
  if (!driver_ready || !validateLeg(leg, joint, angle)) return false;
  uint16_t ticks;
  if (!pulseTicks(legPulseUs(angle), ticks) || !checkRegisters() || !off()) return false;
  if (!setChannel(servo_channel[leg][joint], ticks)) return false;
  enableOutputs();
  return true;
}

bool legEnabled(int leg, int joint) {
  return driver_ready && output_enabled && active[servo_channel[leg][joint]];
}

bool activateNext(int leg, int joint, float angle) {
  if (!driver_ready || !validateLeg(leg, joint, angle)) return false;
  uint16_t ticks;
  if (!pulseTicks(legPulseUs(angle), ticks) || !checkRegisters()) return false;
  if (!setChannel(servo_channel[leg][joint], ticks)) return false;
  enableOutputs();
  return true;
}

bool writeGripper(float angle) {
  if (!driver_ready || !isfinite(angle) || angle < GRIPPER_MIN_ANGLE || angle > GRIPPER_MAX_ANGLE)
    return false;
  uint16_t ticks;
  const uint16_t us = (uint16_t)lroundf(GRIPPER_MIN_US + angle / 180.0f * (GRIPPER_MAX_US - GRIPPER_MIN_US));
  if (!pulseTicks(us, ticks) || !checkRegisters() || !setChannel(GRIPPER_CHANNEL, ticks)) return false;
  gripper_angle = angle;
  enableOutputs();
  return true;
}

bool releaseGripper() {
  if (!driver_ready) return false;
  if (pwm.setPWM(GRIPPER_CHANNEL, 0, 4096) != 0) return fail("Gripper-off write failed; all outputs disabled.");
  active[GRIPPER_CHANNEL] = false;
  bool any = false;
  for (bool enabled : active) any |= enabled;
  if (!any) disableOutputs();
  return true;
}
bool gripperEnabled() { return driver_ready && output_enabled && active[GRIPPER_CHANNEL]; }
float gripperAngle() { return gripper_angle; }
} // namespace ServoDriver
