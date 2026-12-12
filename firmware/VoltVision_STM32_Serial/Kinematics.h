#pragma once
void home_sites(float sites[4][3]);
bool matches_calibrated_home(const float angles[4][3]);
bool angles_for_site(int model_leg, const float xyz[3], float result[3]);
bool pose_angles(const float pose[4][3], float angles[4][3]);
