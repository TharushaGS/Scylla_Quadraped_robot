#include "Console.h"
#include "Gripper.h"
#include "RobotConfig.h"
#include "ServoDriver.h"
#include "Motion.h"
#include <math.h>

namespace {
float openAngle=GRIPPER_DEFAULT_OPEN_ANGLE, closeAngle=GRIPPER_DEFAULT_CLOSE_ANGLE;
}
void reset_gripper_presets() {
  openAngle=GRIPPER_DEFAULT_OPEN_ANGLE;
  closeAngle=GRIPPER_DEFAULT_CLOSE_ANGLE;
}
bool set_gripper_preset(bool open, float angle) {
  if(!isfinite(angle) || angle<GRIPPER_MIN_ANGLE || angle>GRIPPER_MAX_ANGLE) {
    Console.println("Preset must be a tested angle in 5..175."); return false;
  }
  (open ? openAngle : closeAngle)=angle;
  Console.println("Gripper preset saved in RAM; no movement. Reset restores firmware defaults.");
  return true;
}
bool use_gripper_preset(bool open) {
  const float angle=open ? openAngle : closeAngle;
  if(!isfinite(angle)) {
    Console.println("Gripper preset not calibrated. Test GRIP <angle>, then GRIP SET OPEN/CLOSE <angle>.");
    return false;
  }
  return set_gripper_angle(angle);
}
void print_gripper_presets() {
  Console.print("Gripper presets (RAM): OPEN=");
  if(isfinite(openAngle)) Console.print(openAngle,1); else Console.print("UNSET");
  Console.print(" CLOSE=");
  if(isfinite(closeAngle)) Console.println(closeAngle,1); else Console.println("UNSET");
}

bool set_gripper_angle(float angle) {
  if (!isfinite(angle) || angle < GRIPPER_MIN_ANGLE || angle > GRIPPER_MAX_ANGLE) {
    Console.print("Gripper angle must be "); Console.print(GRIPPER_MIN_ANGLE, 0);
    Console.print(".."); Console.println(GRIPPER_MAX_ANGLE, 0);
    return false;
  }
  if (!ServoDriver::writeGripper(angle)) {
    service_hardware();
    Console.print("Gripper command failed: "); Console.println(ServoDriver::error());
    return false;
  }
  Console.print("Gripper commanded to "); Console.println(angle, 1);
  return true;
}
bool release_gripper() {
  if (!ServoDriver::releaseGripper()) {
    service_hardware();
    Console.print("Gripper release failed: "); Console.println(ServoDriver::error());
    return false;
  }
  Console.println("Gripper pulses off; power still connected.");
  return true;
}
