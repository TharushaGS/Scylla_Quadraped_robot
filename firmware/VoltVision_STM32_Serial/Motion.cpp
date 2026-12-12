#include "Console.h"
// VoltVision: adapted from the Robot Lk sketch supplied by the user.
// Original: https://www.youtube.com/@RobotLk ; https://robotlk.com/
// Original gesture functions credit RegisHsu. STM32/PCA9685 modular conversion.
#include "Motion.h"
#include "RobotConfig.h"
#include "Kinematics.h"
#include "Gaits.h"
#include "ServoDriver.h"
#include "SerialCommands.h"
#include "LineFollower.h"
#include "ManualHome.h"
#include <string.h>

namespace {
// Forward motion starts by setting all four targets and interpolation speeds.
// Its path depends on the starting sites, speed and steering. Geometry, HOME
// reference and joint limits are fixed for the life of this firmware image.
struct CheckedForwardStep {
  float sites[4][3];
  float speed;
  float steering;
};
CheckedForwardStep checkedSteps[8] = {};
unsigned nextCheckedStep = 0;
}

void detach_all() { ServoDriver::off(); }

bool service_hardware() {
  if (ServoDriver::poll()) return true;
  if (!abort_motion || robot_initialized) {
    Console.print("Driver fault: "); Console.println(ServoDriver::error());
  }
  // This is a REAL hardware failure, even during a numerical preview.
  LineFollower::cancel();
  ManualHome::cancel();
  abort_motion = true;
  robot_initialized = false;
  return false;
}

bool write_angles(const float angles[4][3]) {
  if (!ServoDriver::writePose(angles)) {
    motion_fault(ServoDriver::error());
    return false;
  }
  memcpy(last_angle, angles, sizeof(last_angle));
  return true;
}

void stop_motion(bool release) {
  LineFollower::cancel();
  ManualHome::cancel();
  discard_pending_commands();
  abort_motion = true;
  robot_initialized = false;
  for (int i = 0; i < 4; ++i) {
    for (int j = 0; j < 3; ++j) {
      site_expect[i][j] = site_now[i][j];
      temp_speed[i][j] = 0;
    }
  }
  if (release) detach_all();
  Console.println(release ? "OFF: pulses stopped; servo power is still on."
                         : "STOP: holding last commanded angles. HOME required before gait.");
}

void motion_fault(const char *message) {
  if (!abort_motion && !preview_failed) {
    Console.print(preview ? "Command rejected before movement: " : "Motion stopped: ");
    Console.println(message);
  }
  if (preview) preview_failed = true;
  else {
    LineFollower::cancel();
    ManualHome::cancel();
    abort_motion = true;
    robot_initialized = false;
  }
}

void servo_service() {
  if (abort_motion || preview_failed) return;
  float next[4][3], angles[4][3];
  for (int i = 0; i < 4; ++i) {
    for (int j = 0; j < 3; ++j) {
      float remaining = site_expect[i][j] - site_now[i][j];
      float step = temp_speed[i][j];
      if (fabsf(remaining) <= fabsf(step) || fabsf(remaining) < 0.0001f)
        next[i][j] = site_expect[i][j];
      else if (fabsf(step) < 0.000001f) {
        motion_fault("zero motion speed for a nonzero move.");
        return;
      } else next[i][j] = site_now[i][j] + step;
    }
  }
  // Validate the ENTIRE next pose before writing any of its servos.
  if (!pose_angles(next, angles)) return;
  if (!preview && !write_angles(angles)) return;
  memcpy(site_now, next, sizeof(site_now));
  if (!preview) LineFollower::sampleGridDuringStep();
}

void set_site(int leg, float x, float y, float z) {
  if (abort_motion || preview_failed) return;
  const float request[3] = {x, y, z};
  float target[3], delta[3];
  float squared = 0;
  for (int j = 0; j < 3; ++j) {
    target[j] = request[j] == KEEP ? site_now[leg][j] : request[j];
    delta[j] = target[j] - site_now[leg][j];
    squared += delta[j] * delta[j];
  }
  float checked[3];
  if (!angles_for_site(leg, target, checked)) return;
  const float distance = sqrtf(squared);
  for (int j = 0; j < 3; ++j) {
    site_expect[leg][j] = target[j];
    // The original divided by zero for unchanged targets.
    temp_speed[leg][j] = distance < 0.0001f ? 0 :
      delta[j] / distance * move_speed * speed_multiple;
  }
}

bool wait_all_reach() {
  const uint32_t started = millis();
  unsigned int iterations = 0;
  while (!abort_motion && !preview_failed) {
    bool reached = true;
    for (int i = 0; i < 4; ++i)
      for (int j = 0; j < 3; ++j)
        if (site_now[i][j] != site_expect[i][j]) reached = false;
    if (reached) return true;
    if (!service_hardware()) return false;
    read_serial(); // STOP/OFF work during every gait phase and during preview.
    if (abort_motion || preview_failed) return false;
    if (preview) {
      servo_service();
      if (++iterations > PHASE_TIMEOUT_MS / MOTION_INTERVAL_MS) {
        motion_fault("phase exceeds time limit; increase SPEED within 0.1..2.");
      }
    } else {
      if ((uint32_t)(millis() - last_motion_ms) >= MOTION_INTERVAL_MS) {
        last_motion_ms = millis();
        servo_service();
      }
      if ((uint32_t)(millis() - started) > PHASE_TIMEOUT_MS)
        motion_fault("movement phase timed out.");
      delay(1);
    }
  }
  return false;
}

bool adopt_calibrated_home(const float angles[4][3]) {
  if (abort_motion || !matches_calibrated_home(angles)) return false;
  for (int l = 0; l < 4; ++l) for (int j = 0; j < 3; ++j)
    if (!ServoDriver::legEnabled(l, j)) return false;
  home_sites(site_now);
  memcpy(site_expect, site_now, sizeof(site_expect));
  memset(temp_speed, 0, sizeof(temp_speed));
  last_motion_ms = millis();
  robot_initialized = true;
  return true;
}

static void initialize_robot_impl(uint32_t interval_ms) {
  if (ManualHome::hasSaved()) {
    ManualHome::activate(interval_ms ? interval_ms : 500);
    return;
  }
  if (ManualHome::gaitLocked()) {
    Console.println("Calibration unfinished. CAL SAVE or CAL DEFAULT before HOME.");
    return;
  }
  abort_motion = false;
  preview_failed = false;
  robot_initialized = false;
  float initial[4][3], angles[4][3];
  home_sites(initial);
  if (!pose_angles(initial, angles)) return;
  Console.println(interval_ms ? "HOMESEQ: support body with feet unloaded; enabling one servo at a time. Gripper releases."
                             : "HOME: enabling calibrated standing pose. Support robot; gripper releases.");
  // Explicit HOME also recovers from a disconnected or restarted driver.
  if (!ServoDriver::begin()) {
    motion_fault(ServoDriver::error());
    return;
  }
  if (interval_ms) {
    // Complete pose was validated above. Begin cleared all outputs once;
    // each following channel stays enabled while the next one is added.
    for (int leg = 0; leg < 4; ++leg) {
      for (int joint = 0; joint < 3; ++joint) {
        read_serial();
        if (abort_motion || !service_hardware()) return;
        if (!ServoDriver::activateNext(leg, joint, angles[leg][joint])) {
          motion_fault(ServoDriver::error());
          return;
        }
        last_angle[leg][joint] = angles[leg][joint];
        Console.print("HOMESEQ: "); Console.print(leg_name[leg]);
        Console.print(' '); Console.print(joint_name[joint]);
        Console.print(" -> "); Console.println(angles[leg][joint], 2);
        const uint32_t started = millis();
        // Also wait after the last joint before declaring the pose ready.
        do {
          read_serial();
          if (abort_motion || !service_hardware()) return;
          delay(1);
        } while ((uint32_t)(millis() - started) < interval_ms);
      }
    }
  } else if (!ServoDriver::activatePose(angles)) {
    motion_fault(ServoDriver::error());
    return;
  }
  memcpy(site_now, initial, sizeof(site_now));
  memcpy(site_expect, initial, sizeof(site_expect));
  memcpy(last_angle, angles, sizeof(last_angle));
  memset(temp_speed, 0, sizeof(temp_speed));
  last_motion_ms = millis();
  robot_initialized = true;
  Console.println("HOME commanded at calibrated standing height. Gaits ready; inspect clearance before movement.");
}

void initialize_robot() { initialize_robot_impl(0); }
void initialize_robot_sequential(uint32_t interval_ms) {
  if (interval_ms < 100 || interval_ms > 2000) return;
  initialize_robot_impl(interval_ms);
}

void perform_motion(Motion motion, int count, float steerPercent) {
  if (!isfinite(steerPercent) || fabsf(steerPercent) > 100 ||
      (motion != M_FORWARD && steerPercent != 0)) {
    motion_fault("Steering requires a forward gait and a percentage from -100 to 100.");
    return;
  }
  if (motion == M_HEIGHT) {
    if (count < 0 || count > MAX_PICK_HEIGHT_MM) {
      motion_fault("Picking height outside range.");
      return;
    }
    for (int leg = 0; leg < 4; ++leg) {
      if (site_now[leg][2] != site_now[0][2] || site_now[leg][2] > z_default) {
        motion_fault("Send STAND before adjusting picking height.");
        return;
      }
    }
  } else if (motion == M_SCAN_SHIFT) {
    if (count < -16 || count > 16) { motion_fault("Scan shift outside range."); return; }
    for (const auto &foot : site_now) {
      if (foot[2] != z_default) { motion_fault("Scan requires four feet at standing height."); return; }
    }
  } else if (motion != M_STAND && motion != M_SIT) {
    const float floorZ = site_now[0][2];
    if (motion == M_PICK_FORWARD && (count < 1 || count > y_step || floorZ != z_default - PICK_APPROACH_HEIGHT_MM)) {
      motion_fault("Raised forward gait requires HEIGHT 20 and a 1..40 mm push.");
      return;
    }
    const bool raisedPickup = ((motion == M_APPROACH || motion == M_PICK_FORWARD) &&
                               floorZ == z_default - PICK_APPROACH_HEIGHT_MM) ||
                              (motion == M_BACK && floorZ == z_default - PICK_RETREAT_HEIGHT_MM);
    if (raisedPickup) {
      for (const auto &foot : site_now) {
        if (foot[2] != floorZ) { motion_fault("Raised gait needs all four feet down."); return; }
      }
    } else if (floorZ < z_default) {
      motion_fault("Send HEIGHT 0 or STAND before using gaits at picking height.");
      return;
    }
    if (!raisedPickup) {
      stand();
      if (abort_motion || preview_failed) return;
    }
  }
  if ((motion == M_BACK || motion == M_LEFT || motion == M_RIGHT) &&
      !change_forward_stance(false)) return;
  switch (motion) {
    case M_SCAN_SHIFT:
      move_speed = body_move_speed;
      body_right(count);
      break;
    case M_HEIGHT: set_body_z(z_default - count); break;
    case M_STAND: stand(); break;
    case M_SIT: sit(); break;
    case M_FORWARD: step_forward(count, steerPercent); break;
    case M_PICK_FORWARD: step_pick_forward(count); break;
    case M_APPROACH: step_approach(count); break;
    case M_BACK: step_back(count); break;
    case M_LEFT: turn_left(count); break;
    case M_RIGHT: turn_right(count); break;
    case M_WAVE: hand_wave(count); break;
    case M_SHAKE: hand_shake(count); break;
    case M_DANCE: body_dance(count); break;
    case M_LIFT_FL: case M_LIFT_FR: case M_LIFT_BL: case M_LIFT_BR:
      leg_test(static_cast<int>(motion) - static_cast<int>(M_LIFT_FL)); break;
  }
}

bool preflight_motion(Motion motion, int count, float steerPercent) {
  const bool rememberStep = motion == M_FORWARD && count == 1 && robot_initialized &&
    !abort_motion && !preview_failed && LineFollower::active() && speed_multiple > 0 &&
    memcmp(site_expect, site_now, sizeof(site_now)) == 0;
  if (rememberStep) {
    for (const auto &step : checkedSteps) {
      if (step.speed != speed_multiple || step.steering != steerPercent ||
          memcmp(step.sites, site_now, sizeof(site_now)) != 0) continue;
      // A matching path has already passed every frame of the dry run. Check
      // live interrupts and driver state before starting the next real step.
      read_serial();
      return !abort_motion && robot_initialized && LineFollower::active() && service_hardware();
    }
  }
  float saved_now[4][3], saved_expect[4][3], saved_speed[4][3];
  memcpy(saved_now, site_now, sizeof(site_now));
  memcpy(saved_expect, site_expect, sizeof(site_expect));
  memcpy(saved_speed, temp_speed, sizeof(temp_speed));
  const float saved_move_speed = move_speed;
  preview = true;
  preview_failed = false;
  perform_motion(motion, count, steerPercent);
  bool valid = !preview_failed && !abort_motion;
  preview = false;
  // Restore software coordinates even if STOP/OFF interrupted the simulation.
  memcpy(site_now, saved_now, sizeof(site_now));
  memcpy(site_expect, saved_expect, sizeof(site_expect));
  memcpy(temp_speed, saved_speed, sizeof(temp_speed));
  move_speed = saved_move_speed;
  preview_failed = false;
  if (abort_motion) {
    memcpy(site_expect, site_now, sizeof(site_expect));
    memset(temp_speed, 0, sizeof(temp_speed));
  }
  if (valid && rememberStep) {
    auto &step = checkedSteps[nextCheckedStep];
    memcpy(step.sites, saved_now, sizeof(step.sites));
    step.speed = speed_multiple;
    step.steering = steerPercent;
    nextCheckedStep = (nextCheckedStep + 1) % (sizeof(checkedSteps) / sizeof(checkedSteps[0]));
  }
  return valid;
}
