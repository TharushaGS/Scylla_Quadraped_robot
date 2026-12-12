#pragma once
#include <Arduino.h>
enum Motion { M_STAND, M_SIT, M_FORWARD, M_BACK, M_LEFT, M_RIGHT,
              M_WAVE, M_SHAKE, M_DANCE, M_LIFT_FL, M_LIFT_FR, M_LIFT_BL, M_LIFT_BR, M_HEIGHT, M_APPROACH, M_SCAN_SHIFT, M_PICK_FORWARD };
extern bool robot_initialized, busy, abort_motion, preview, preview_failed;
extern float site_now[4][3], site_expect[4][3], temp_speed[4][3];
extern float last_angle[4][3], move_speed, speed_multiple;
extern uint32_t last_motion_ms;
