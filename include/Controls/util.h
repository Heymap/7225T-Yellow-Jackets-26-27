#pragma once

float to_sec(float millis);

float to_millis(float sec);

float from_0_to_360(float angle);

float from_neg_180_to_180(float angle);

float from_neg_90_to_90(float angle);

float clamp(float value, float min, float max);

float clamp_min_volt(float value, float min);

float left_volt_scaling(float drive_output, float theta_output);

float right_volt_scaling(float drive_output, float theta_output);

float deadband(float value, float width);

float to_volt(float pct);

float to_rad(float angle_deg);

float to_deg(float angle_rad);

bool is_line_settled(float des_X, float des_Y, float des_angle_deg, float cur_X,float cur_Y);

