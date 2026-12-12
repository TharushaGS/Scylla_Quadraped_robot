// VoltVision: adapted from the Robot Lk sketch supplied by the user.
// Original: https://www.youtube.com/@RobotLk ; https://robotlk.com/
// Original gesture functions credit RegisHsu. STM32/PCA9685 modular conversion.
#include "Kinematics.h"
#include "Console.h"
#include "RobotConfig.h"
#include "RobotState.h"
#include "Motion.h"

void home_sites(float sites[4][3]) {
  for (int i = 0; i < 4; ++i) {
    sites[i][0] = x_default + (i < 2 ? -x_offset : x_offset);
    sites[i][1] = i < 2 ? y_start + y_step : y_start;
    sites[i][2] = z_default;
  }
}

bool matches_calibrated_home(const float angles[4][3]) {
  for (int l = 0; l < 4; ++l) for (int j = 0; j < 3; ++j)
    if (!isfinite(angles[l][j]) ||
        fabsf(angles[l][j] - calibrated_home[l][j]) > HOME_MATCH_TOLERANCE_DEG) return false;
  return true;
}

static bool geometric_angles(int model_leg, const float xyz[3], float result[3]) {
  const float x = xyz[0], y = xyz[1], z = xyz[2];
  if (!isfinite(x) || !isfinite(y) || !isfinite(z)) {
    motion_fault("non-finite foot coordinate.");
    return false;
  }
  const float w = (x >= 0 ? 1.0f : -1.0f) * sqrtf(x*x + y*y);
  const float v = w - length_c;
  const float distance = sqrtf(v*v + z*z);
  if (distance < 0.001f || distance > length_a + length_b + 0.001f ||
      distance < fabsf(length_a - length_b) - 0.001f) {
    motion_fault("foot target is outside the leg's reachable range.");
    return false;
  }
  float ca = (length_a*length_a - length_b*length_b + distance*distance) /
             (2.0f * length_a * distance);
  float cb = (length_a*length_a + length_b*length_b - distance*distance) /
             (2.0f * length_a * length_b);
  if (ca < -1.0001f || ca > 1.0001f || cb < -1.0001f || cb > 1.0001f) {
    motion_fault("invalid inverse-kinematics geometry.");
    return false;
  }
  ca = fmaxf(-1.0f, fminf(1.0f, ca));
  cb = fmaxf(-1.0f, fminf(1.0f, cb));
  float alpha = (atan2f(z, v) + acosf(ca)) * 180.0f / pi;  // femur
  float beta = acosf(cb) * 180.0f / pi;                    // tibia
  float gamma = (w >= 0 ? atan2f(y, x) : atan2f(-y, -x)) * 180.0f / pi; // coxa

  // Retain the original model's mounting/mirroring convention.
  if (model_leg == 0 || model_leg == 3) {
    alpha = 90 - alpha;
    gamma += 90;
  } else {
    alpha += 90;
    beta = 180 - beta;
    gamma = 90 - gamma;
  }
  result[0] = gamma; result[1] = alpha; result[2] = beta;
  return true;
}

bool angles_for_site(int model_leg, const float xyz[3], float result[3]) {
  if (model_leg < 0 || model_leg >= 4) { motion_fault("Invalid leg."); return false; }
  // The geometric HOME reference is constant for this firmware. The live
  // target still goes through reach, finite-value and angle checks each time.
  static float reference[4][3];
  static bool haveReference[4] = {};
  if (!haveReference[model_leg]) {
    float reference_sites[4][3];
    home_sites(reference_sites);
    if (!geometric_angles(model_leg, reference_sites[model_leg], reference[model_leg])) return false;
    haveReference[model_leg] = true;
  }
  float nominal[3];
  if (!geometric_angles(model_leg, xyz, nominal)) return false;
  const int leg = model_to_physical[model_leg];
  for (int joint = 0; joint < 3; ++joint) {
    const float delta = nominal[joint] - reference[model_leg][joint];
    const float angle = calibrated_home[leg][joint] +
                        (servo_reverse[leg][joint] ? -delta : delta);
    if (!isfinite(angle) || angle < servo_min_angle[leg][joint] ||
        angle > servo_max_angle[leg][joint]) {
      if (!abort_motion && !preview_failed) {
        Console.print("Angle limit: "); Console.print(leg_name[leg]);
        Console.print(' '); Console.print(joint_name[joint]);
        Console.print(" would command "); Console.println(angle, 1);
      }
      motion_fault("joint angle exceeds configured limits; check geometry/calibration.");
      return false;
    }
    result[joint] = angle;
  }
  return true;
}

bool pose_angles(const float pose[4][3], float angles[4][3]) {
  for (int i = 0; i < 4; ++i)
    if (!angles_for_site(i, pose[i], angles[model_to_physical[i]])) return false;
  return true;
}
