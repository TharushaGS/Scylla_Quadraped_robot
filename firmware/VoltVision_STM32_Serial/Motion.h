#pragma once
#include "RobotState.h"
void detach_all();
void stop_motion(bool release);
void motion_fault(const char *message);
bool service_hardware();
bool write_angles(const float angles[4][3]);
void servo_service();
void set_site(int leg, float x, float y, float z);
bool wait_all_reach();
void initialize_robot();
void initialize_robot_sequential(uint32_t interval_ms);
bool adopt_calibrated_home(const float angles[4][3]);
void perform_motion(Motion motion, int count, float steerPercent = 0);
bool preflight_motion(Motion motion, int count, float steerPercent = 0);
