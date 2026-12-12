#pragma once
void sit(void);
void stand(void);
void set_body_z(float z);
void turn_left(unsigned int step);
void turn_right(unsigned int step);
void step_forward(unsigned int step, float steerPercent = 0);
void step_pick_forward(unsigned int pushMm);
void step_approach(unsigned int pushMm);
bool change_forward_stance(bool entering);
void step_back(unsigned int step);
void body_left(int i);
void body_right(int i);
void hand_wave(int i);
void hand_shake(int i);
void body_dance(int i);
void leg_test(int physical_leg);
