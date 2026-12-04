#include "vex.h"

float to_sec(float millis){
    return(millis/1000);
}

float to_millis(float sec){
  return(sec*1000);
}

float from_0_to_360(float angle){
    while(!(angle >= 0 && angle < 360)){
      if(angle < 0) angle +=360;
      if(angle >= 360) angle -=360;
    }
    return(angle);
}

float from_neg_180_to_180(float angle){
    while(!(angle >= -180 && angle < 180)){
      if(angle < -180)  angle +=360;
      if(angle >= 180)  angle -=360;
    } 
    return(angle);
}

float from_neg_90_to_90(float angle){
    while(!(angle >= -90 && angle < 90)){
      if(angle < -90) angle += 180;
      if(angle >= 90) angle -= 180;
    }
    return(angle);
}

float clamp(float value, float min, float max){
    if(value > max) return max;
    if(value < min) return min;
    return(value);
}

float clamp_min_volt(float value, float min){
  if(value < 0 && value > -min){
      return -min;
  }
  if(value > 0 && value < min){
    return min;
  }
  return value;
}

float left_volt_scaling(float drive_output, float theta_output){
  float ratio = fmax(fabs(drive_output+theta_output), fabs(drive_output-theta_output))/12.0;
  if (ratio > 1) {
    return (drive_output+theta_output)/ratio;
  }
  return drive_output+theta_output;
}

float right_volt_scaling(float drive_output, float theta_output){
  float ratio = fmax(fabs(drive_output+theta_output), fabs(drive_output-theta_output))/12.0;
  if (ratio > 1) {
    return (drive_output-theta_output)/ratio;
  }
  return drive_output-theta_output;
}

float deadband(float value, float width){
  if(fabs(value) < width) return(0);
    return(value);
}

float to_volt(float pct){
  return(pct * 12 / 100);
}

float to_rad(float angle_deg){
  return(angle_deg/(180.0/M_PI));
}

float to_deg(float angle_rad){
  return(angle_rad*(180/M_PI));
}

bool is_line_settled(float des_X, float des_Y, float des_angle_deg, float cur_X, float cur_Y){
  return( (des_Y-cur_Y) * cos(to_rad(des_angle_deg)) <= -(des_X-cur_X) * sin(to_rad(des_angle_deg)) );
}