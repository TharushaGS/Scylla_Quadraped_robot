// VoltVision: adapted from the Robot Lk sketch supplied by the user.
// Original: https://www.youtube.com/@RobotLk ; https://robotlk.com/
// Original gesture functions credit RegisHsu. STM32/PCA9685 modular conversion.
#include "Gaits.h"
#include "RobotConfig.h"
#include "RobotState.h"
#include "Motion.h"
#include "SensorChecks.h"
#include "SerialCommands.h"

void set_body_z(float z)
{
  if (abort_motion || preview_failed) return;
  move_speed = stand_seat_speed;
  for (int leg = 0; leg < 4; leg++)
  {
    set_site(leg, KEEP, KEEP, z);
  }
  if (!wait_all_reach()) return;
}

void sit(void) { set_body_z(z_boot); }
void stand(void) { set_body_z(z_default); }

void turn_left(unsigned int step)
{
  if (abort_motion || preview_failed) return;
  move_speed = spot_turn_speed;
  while (step-- > 0 && !abort_motion && !preview_failed)
  {
    if (site_now[3][1] == y_start)
    {
      //leg 3&1 move
      set_site(3, x_default + x_offset, y_start, z_up);
      if (!wait_all_reach()) return;

      set_site(0, turn_x1 - x_offset, turn_y1, z_default);
      set_site(1, turn_x0 - x_offset, turn_y0, z_default);
      set_site(2, turn_x1 + x_offset, turn_y1, z_default);
      set_site(3, turn_x0 + x_offset, turn_y0, z_up);
      if (!wait_all_reach()) return;

      set_site(3, turn_x0 + x_offset, turn_y0, z_default);
      if (!wait_all_reach()) return;

      set_site(0, turn_x1 + x_offset, turn_y1, z_default);
      set_site(1, turn_x0 + x_offset, turn_y0, z_default);
      set_site(2, turn_x1 - x_offset, turn_y1, z_default);
      set_site(3, turn_x0 - x_offset, turn_y0, z_default);
      if (!wait_all_reach()) return;

      set_site(1, turn_x0 + x_offset, turn_y0, z_up);
      if (!wait_all_reach()) return;

      set_site(0, x_default + x_offset, y_start, z_default);
      set_site(1, x_default + x_offset, y_start, z_up);
      set_site(2, x_default - x_offset, y_start + y_step, z_default);
      set_site(3, x_default - x_offset, y_start + y_step, z_default);
      if (!wait_all_reach()) return;

      set_site(1, x_default + x_offset, y_start, z_default);
      if (!wait_all_reach()) return;
    }
    else
    {
      //leg 0&2 move
      set_site(0, x_default + x_offset, y_start, z_up);
      if (!wait_all_reach()) return;

      set_site(0, turn_x0 + x_offset, turn_y0, z_up);
      set_site(1, turn_x1 + x_offset, turn_y1, z_default);
      set_site(2, turn_x0 - x_offset, turn_y0, z_default);
      set_site(3, turn_x1 - x_offset, turn_y1, z_default);
      if (!wait_all_reach()) return;

      set_site(0, turn_x0 + x_offset, turn_y0, z_default);
      if (!wait_all_reach()) return;

      set_site(0, turn_x0 - x_offset, turn_y0, z_default);
      set_site(1, turn_x1 - x_offset, turn_y1, z_default);
      set_site(2, turn_x0 + x_offset, turn_y0, z_default);
      set_site(3, turn_x1 + x_offset, turn_y1, z_default);
      if (!wait_all_reach()) return;

      set_site(2, turn_x0 + x_offset, turn_y0, z_up);
      if (!wait_all_reach()) return;

      set_site(0, x_default - x_offset, y_start + y_step, z_default);
      set_site(1, x_default - x_offset, y_start + y_step, z_default);
      set_site(2, x_default + x_offset, y_start, z_up);
      set_site(3, x_default + x_offset, y_start, z_default);
      if (!wait_all_reach()) return;

      set_site(2, x_default + x_offset, y_start, z_default);
      if (!wait_all_reach()) return;
    }
  }
}

void turn_right(unsigned int step)
{
  if (abort_motion || preview_failed) return;
  move_speed = spot_turn_speed;
  while (step-- > 0 && !abort_motion && !preview_failed)
  {
    if (site_now[2][1] == y_start)
    {
      //leg 2&0 move
      set_site(2, x_default + x_offset, y_start, z_up);
      if (!wait_all_reach()) return;

      set_site(0, turn_x0 - x_offset, turn_y0, z_default);
      set_site(1, turn_x1 - x_offset, turn_y1, z_default);
      set_site(2, turn_x0 + x_offset, turn_y0, z_up);
      set_site(3, turn_x1 + x_offset, turn_y1, z_default);
      if (!wait_all_reach()) return;

      set_site(2, turn_x0 + x_offset, turn_y0, z_default);
      if (!wait_all_reach()) return;

      set_site(0, turn_x0 + x_offset, turn_y0, z_default);
      set_site(1, turn_x1 + x_offset, turn_y1, z_default);
      set_site(2, turn_x0 - x_offset, turn_y0, z_default);
      set_site(3, turn_x1 - x_offset, turn_y1, z_default);
      if (!wait_all_reach()) return;

      set_site(0, turn_x0 + x_offset, turn_y0, z_up);
      if (!wait_all_reach()) return;

      set_site(0, x_default + x_offset, y_start, z_up);
      set_site(1, x_default + x_offset, y_start, z_default);
      set_site(2, x_default - x_offset, y_start + y_step, z_default);
      set_site(3, x_default - x_offset, y_start + y_step, z_default);
      if (!wait_all_reach()) return;

      set_site(0, x_default + x_offset, y_start, z_default);
      if (!wait_all_reach()) return;
    }
    else
    {
      //leg 1&3 move
      set_site(1, x_default + x_offset, y_start, z_up);
      if (!wait_all_reach()) return;

      set_site(0, turn_x1 + x_offset, turn_y1, z_default);
      set_site(1, turn_x0 + x_offset, turn_y0, z_up);
      set_site(2, turn_x1 - x_offset, turn_y1, z_default);
      set_site(3, turn_x0 - x_offset, turn_y0, z_default);
      if (!wait_all_reach()) return;

      set_site(1, turn_x0 + x_offset, turn_y0, z_default);
      if (!wait_all_reach()) return;

      set_site(0, turn_x1 - x_offset, turn_y1, z_default);
      set_site(1, turn_x0 - x_offset, turn_y0, z_default);
      set_site(2, turn_x1 + x_offset, turn_y1, z_default);
      set_site(3, turn_x0 + x_offset, turn_y0, z_default);
      if (!wait_all_reach()) return;

      set_site(3, turn_x0 + x_offset, turn_y0, z_up);
      if (!wait_all_reach()) return;

      set_site(0, x_default - x_offset, y_start + y_step, z_default);
      set_site(1, x_default - x_offset, y_start + y_step, z_default);
      set_site(2, x_default + x_offset, y_start, z_default);
      set_site(3, x_default + x_offset, y_start, z_up);
      if (!wait_all_reach()) return;

      set_site(3, x_default + x_offset, y_start, z_default);
      if (!wait_all_reach()) return;
    }
  }
}

namespace {
// Return with the foot down before another foot is unloaded.
bool forwardSwing(int leg, float x, float y, float floorZ) {
  set_site(leg, x, KEEP, floorZ + (z_up - z_default));
  if (!wait_all_reach()) return false;
  set_site(leg, x, y, floorZ + (z_up - z_default));
  if (!wait_all_reach()) return false;
  set_site(leg, x, y, floorZ);
  return wait_all_reach();
}
}

// Both walking phases have one pair at the middle and the other pair low.
static bool set_walking_span(float span) {
  const float floorZ = site_now[0][2];
  const float middle = y_start + y_step;
  const float low = middle - span;
  for (int leg = 0; leg < 4; ++leg) {
    const float y = site_now[leg][1];
    if (y >= y_start && y < middle && y != low) {
      move_speed = leg_move_speed;
      if (!forwardSwing(leg, KEEP, low, floorZ)) return false;
    }
  }
  return true;
}

bool change_forward_stance(bool entering) {
  return set_walking_span(entering ? forward_push_mm : y_step);
}

static void walk_forward(unsigned int step, float steerPercent, float basePush, float stride, bool keepLateralPosition)
{
  if (abort_motion || preview_failed) return;
  if (!isfinite(steerPercent) || fabsf(steerPercent) > 100.0f) {
    motion_fault("Forward steering must be in -100..100 percent.");
    return;
  }
  const float floorZ = site_now[0][2];
  const float middle = y_start + y_step;
  const float low = middle - stride;
  if (!set_walking_span(stride)) return;
  const bool insideLeft = steerPercent < 0;
  const float maxReduction = insideLeft ? 0.75f : 0.5f;
  const float insideScale = 1.0f - maxReduction * fabsf(steerPercent) / 100.0f;
  while (step-- > 0 && !abort_motion && !preview_failed)
  {
    // Model order FR, BR, FL, BL. Front legs use opposite local y from rears.
    const int firstFront = site_now[2][1] == low ? 2 : 0;
    const int firstRear = firstFront + 1;
    const int otherFront = 2 - firstFront;
    const int lastRear = otherFront + 1;
    const bool firstSideInside = (firstFront == 2) == insideLeft;
    const float firstPush = basePush * (firstSideInside ? insideScale : 1.0f);
    const float otherPush = basePush * (firstSideInside ? 1.0f : insideScale);

    move_speed = leg_move_speed;
    if (!forwardSwing(firstFront, keepLateralPosition ? KEEP : x_default + x_offset, middle + firstPush, floorZ)) return;

    // The inside stance foot would otherwise have to skid to return to the
    // usual phase boundary. Move it while unloaded, with the other three down.
    if (firstPush < stride &&
        !forwardSwing(firstRear, site_now[firstRear][0], middle - firstPush, floorZ)) return;
    if (otherPush < stride &&
        !forwardSwing(otherFront, site_now[otherFront][0], low + otherPush, floorZ)) return;

    // All four feet push together. Give the shorter path a proportionally
    // lower speed so both sides finish their support stroke on the same tick.
    for (int leg = 0; leg < 4; ++leg) {
      const bool firstSide = leg == firstFront || leg == firstRear;
      const float push = firstSide ? firstPush : otherPush;
      move_speed = body_move_speed * (push / basePush);
      const float y = firstSide ? middle : (leg == lastRear ? middle + otherPush : low);
      const float x = keepLateralPosition ? KEEP : x_default + (firstSide ? -x_offset : x_offset);
      set_site(leg, x, y, floorZ);
    }
    if (!wait_all_reach()) return;

    move_speed = leg_move_speed;
    if (!forwardSwing(lastRear, keepLateralPosition ? KEEP : x_default + x_offset, low, floorZ)) return;
  }
}

void step_forward(unsigned int step, float steerPercent) {
  walk_forward(step, steerPercent, forward_push_mm, forward_push_mm, false);
}

void step_pick_forward(unsigned int pushMm) {
  // Reverse step_back: swing the front foot, push with all four
  // feet down, then recover the diagonal rear foot. Retain scan alignment.
  walk_forward(1, 0, float(pushMm), float(pushMm), true);
}

void step_approach(unsigned int pushMm) {
  if (pushMm < 1 || pushMm > 5 || pushMm > forward_push_mm) {
    motion_fault("Invalid close-approach stroke.");
    return;
  }
  // Keep the gripper's lateral alignment if the stand was found off center.
  walk_forward(1, 0, float(pushMm), forward_push_mm, true);
}

void step_back(unsigned int step)
{
  if (abort_motion || preview_failed) return;
  const float floorZ = site_now[0][2];
  const float liftZ = floorZ + (z_up - z_default);
  move_speed = leg_move_speed;
  while (step-- > 0 && !abort_motion && !preview_failed)
  {
    if (site_now[3][1] == y_start)
    {
      //leg 3&0 move
      set_site(3, x_default + x_offset, y_start, liftZ);
      if (!wait_all_reach()) return;
      set_site(3, x_default + x_offset, y_start + 2 * y_step, liftZ);
      if (!wait_all_reach()) return;
      set_site(3, x_default + x_offset, y_start + 2 * y_step, floorZ);
      if (!wait_all_reach()) return;

      move_speed = body_move_speed;

      set_site(0, x_default + x_offset, y_start + 2 * y_step, floorZ);
      set_site(1, x_default + x_offset, y_start, floorZ);
      set_site(2, x_default - x_offset, y_start + y_step, floorZ);
      set_site(3, x_default - x_offset, y_start + y_step, floorZ);
      if (!wait_all_reach()) return;

      move_speed = leg_move_speed;

      set_site(0, x_default + x_offset, y_start + 2 * y_step, liftZ);
      if (!wait_all_reach()) return;
      set_site(0, x_default + x_offset, y_start, liftZ);
      if (!wait_all_reach()) return;
      set_site(0, x_default + x_offset, y_start, floorZ);
      if (!wait_all_reach()) return;
    }
    else
    {
      //leg 1&2 move
      set_site(1, x_default + x_offset, y_start, liftZ);
      if (!wait_all_reach()) return;
      set_site(1, x_default + x_offset, y_start + 2 * y_step, liftZ);
      if (!wait_all_reach()) return;
      set_site(1, x_default + x_offset, y_start + 2 * y_step, floorZ);
      if (!wait_all_reach()) return;

      move_speed = body_move_speed;

      set_site(0, x_default - x_offset, y_start + y_step, floorZ);
      set_site(1, x_default - x_offset, y_start + y_step, floorZ);
      set_site(2, x_default + x_offset, y_start + 2 * y_step, floorZ);
      set_site(3, x_default + x_offset, y_start, floorZ);
      if (!wait_all_reach()) return;

      move_speed = leg_move_speed;

      set_site(2, x_default + x_offset, y_start + 2 * y_step, liftZ);
      if (!wait_all_reach()) return;
      set_site(2, x_default + x_offset, y_start, liftZ);
      if (!wait_all_reach()) return;
      set_site(2, x_default + x_offset, y_start, floorZ);
      if (!wait_all_reach()) return;
    }
  }
}

void body_left(int i)
{
  if (abort_motion || preview_failed) return;
  set_site(0, site_now[0][0] + i, KEEP, KEEP);
  set_site(1, site_now[1][0] + i, KEEP, KEEP);
  set_site(2, site_now[2][0] - i, KEEP, KEEP);
  set_site(3, site_now[3][0] - i, KEEP, KEEP);
  if (!wait_all_reach()) return;
}

void body_right(int i)
{
  if (abort_motion || preview_failed) return;
  set_site(0, site_now[0][0] - i, KEEP, KEEP);
  set_site(1, site_now[1][0] - i, KEEP, KEEP);
  set_site(2, site_now[2][0] + i, KEEP, KEEP);
  set_site(3, site_now[3][0] + i, KEEP, KEEP);
  if (!wait_all_reach()) return;
}

void hand_wave(int i)
{
  if (abort_motion || preview_failed) return;
  // Keep the established gait phase and support-side body shift, but lift the
  // toe just 12 mm instead of requesting a foot above the hip at z=+50.
  const bool left_front = site_now[3][1] < site_now[1][1];
  const int leg = left_front ? 2 : 0;
  float saved[4][3];
  for (int l = 0; l < 4; ++l)
    for (int axis = 0; axis < 3; ++axis) saved[l][axis] = site_now[l][axis];
  move_speed = 1;
  if (left_front) body_right(WAVE_BODY_SHIFT_MM);
  else body_left(WAVE_BODY_SHIFT_MM);
  if (abort_motion || preview_failed) return;
  const float x = site_now[leg][0], y = site_now[leg][1];
  const float lifted_z = z_default + WAVE_LIFT_MM;
  auto expression = [](uint8_t frame) {
    if (!preview && !abort_motion) {
      read_serial();
      if (!abort_motion) SensorChecks::waveEyes(frame);
      read_serial();
    }
    return !abort_motion && !preview_failed;
  };
  set_site(leg, x, y, lifted_z);
  if (!wait_all_reach() || !expression(1)) return;
  for (int j = 0; j < i; ++j) {
    set_site(leg, x, y + WAVE_SWEEP_MM, lifted_z);
    if (!wait_all_reach() || !expression(2)) return;
    set_site(leg, x, y - WAVE_SWEEP_MM, lifted_z);
    if (!wait_all_reach() || !expression(3)) return;
  }
  set_site(leg, x, y, lifted_z);
  if (!wait_all_reach()) return;
  set_site(leg, x, y, z_default);
  if (!wait_all_reach()) return;
  // Restore the complete standing pose exactly, including the original phase.
  for (int l = 0; l < 4; ++l)
    set_site(l, saved[l][0], saved[l][1], saved[l][2]);
  if (!wait_all_reach()) return;
}

void hand_shake(int i)
{
  if (abort_motion || preview_failed) return;
  const bool left_front = site_now[3][1] < site_now[1][1];
  const int leg = left_front ? 2 : 0;
  float saved[4][3];
  for (int l = 0; l < 4; ++l)
    for (int a = 0; a < 3; ++a) saved[l][a] = site_now[l][a];
  move_speed = 1;
  if (left_front) body_right(WAVE_BODY_SHIFT_MM);
  else body_left(WAVE_BODY_SHIFT_MM);
  if (abort_motion || preview_failed) return;
  // A modest vertical paw bob, never a foot above the hip.
  for (int j = 0; j < i; ++j) {
    set_site(leg, KEEP, KEEP, z_default + SHAKE_LIFT_MM + SHAKE_BOB_MM);
    if (!wait_all_reach()) return;
    set_site(leg, KEEP, KEEP, z_default + SHAKE_LIFT_MM);
    if (!wait_all_reach()) return;
  }
  set_site(leg, KEEP, KEEP, z_default);
  if (!wait_all_reach()) return;
  for (int l = 0; l < 4; ++l) set_site(l, saved[l][0], saved[l][1], saved[l][2]);
  wait_all_reach();
}

void body_dance(int i)
{
  if (abort_motion || preview_failed) return;
  float saved[4][3];
  for (int l = 0; l < 4; ++l)
    for (int a = 0; a < 3; ++a) saved[l][a] = site_now[l][a];
  move_speed = 1;
  // Keep all feet down: sideways sway and a small rise, with no low crouch.
  for (int j = 0; j < i; ++j) for (int side = -1; side <= 1; side += 2) {
    for (int l = 0; l < 4; ++l)
      set_site(l, saved[l][0] + (l < 2 ? side : -side) * DANCE_SWAY_MM,
               saved[l][1], saved[l][2] - DANCE_RISE_MM);
    if (!wait_all_reach()) return;
  }
  for (int l = 0; l < 4; ++l) set_site(l, saved[l][0], saved[l][1], saved[l][2]);
  wait_all_reach();
}

void leg_test(int physical_leg)
{
  if (abort_motion || preview_failed) return;
  int model_leg = -1;
  for (int l = 0; l < 4; ++l) if (model_to_physical[l] == physical_leg) model_leg = l;
  if (model_leg < 0) { motion_fault("Invalid leg test."); return; }
  // Commission with the body supported: only this foot moves, then returns.
  const float original_z = site_now[model_leg][2];
  move_speed = 1;
  set_site(model_leg, KEEP, KEEP, original_z + LEG_TEST_LIFT_MM);
  if (!wait_all_reach()) return;
  set_site(model_leg, KEEP, KEEP, original_z);
  wait_all_reach();
}
