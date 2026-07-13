#include "vex.h"

PID::PID(double error, float kp, float ki, float kd, float starti) :
  error(error),
  kp(kp),
  ki(ki),
  kd(kd),
  starti(starti)
  {};


PID::PID(double error, float kp, float ki, float kd, float starti, float little_settle_error, 
float little_settle_time, float large_settle_error, float large_settle_time, float timeout) :
  error(error),
  kp(kp),
  ki(ki),
  kd(kd),
  starti(starti),
  little_settle_error(little_settle_error),
  little_settle_time(little_settle_time),
  large_settle_error(large_settle_error),
  large_settle_time(large_settle_time),
  timeout(timeout)
  {};


double PID::compute(double error){
  double now = Brain.timer(msec);
  double dt_now = (prev_now <= 0) ? 0 : (now - prev_now);
  prev_now = now;

  double derivative = (dt_now != 0) ? (error - prev_err) / to_sec(dt_now) : 0;

  accumulated_error += error * to_sec(dt_now);

  if ((error < 0 && prev_err > 0) || 
      (error > 0 && prev_err < 0)) accumulated_error = 0;

  if (fabs(error) > starti) accumulated_error = 0;

  prev_err = error;

  output = kp * error  +  ki * accumulated_error  +  kd * derivative;
  
  if(fabs(error) <  large_settle_error) time_spent_settled_large  += dt_now;
  else time_spent_settled_large = 0;
  
  if(fabs(error) < little_settle_error) time_spent_settled_little += dt_now;
  else time_spent_settled_little = 0;

  time_spent_running += dt_now;

  

  return output;

}

bool PID::is_settled(){
  if(time_spent_running > timeout && timeout != 0)
    return true;

  if(time_spent_settled_little > little_settle_time)
    return true;

  if(time_spent_settled_large > large_settle_time)
    return true;
  
  return false;
}