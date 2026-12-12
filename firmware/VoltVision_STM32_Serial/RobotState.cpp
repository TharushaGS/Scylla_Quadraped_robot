#include "RobotState.h"
#include "RobotConfig.h"
bool robot_initialized = false, busy = false, abort_motion = false;
bool preview = false, preview_failed = false;
float site_now[4][3] = {}, site_expect[4][3] = {}, temp_speed[4][3] = {};
float last_angle[4][3] = {};
float move_speed = 1, speed_multiple = DEFAULT_SPEED_MULTIPLIER;
uint32_t last_motion_ms = 0;
