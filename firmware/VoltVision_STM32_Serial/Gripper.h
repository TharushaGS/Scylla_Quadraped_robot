#pragma once
bool set_gripper_angle(float angle);
bool release_gripper();
void reset_gripper_presets();
bool set_gripper_preset(bool open, float angle);
bool use_gripper_preset(bool open);
void print_gripper_presets();
