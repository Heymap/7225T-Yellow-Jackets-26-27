#pragma once
#include "vex.h"


class PID{
  public:

  double error = 0;

  float kp = 0;
  float ki = 0;
  float kd = 0;
  float starti = 0;

  float little_settle_error = 0;
  float little_settle_time = 0;
  float large_settle_error = 0;
  float large_settle_time = 0;
  float timeout = 0;
  double accumulated_error = 0;
  double prev_err = 0;
  double output = 0;
  float time_spent_settled_little = 0;
  float time_spent_settled_large = 0;
  float time_spent_running = 0; 
  double now = 0;
  double prev_now = 0;

  PID(double error, float kp, float ki, float kd, float starti);

  PID(double error, float kp, float ki, float kd, float starti, float little_settle_error, float little_settle_time, float large_settle_error, float large_settle_time, float timeout);

  double compute(double error);

  bool is_settled();
};