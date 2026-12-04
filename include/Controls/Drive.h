#pragma once
#include "vex.h"


class Drive{

  public:

    float wheel_diameter;
    float wheel_ratio;
    float imu_scale;
    float in_to_deg;
    float Vert_Tracker_Offset;
    float Vert_Tracker_Diameter;
    float Vert_Tracker_in_to_deg;
    float turn_importance;

  
    motor_group DriveL;
    motor_group DriveR;
    inertial Gyro;
    rotation Rot_Vert_Tracker;


    float turn_max_volt;
    float turn_min_volt;

    float turn_kp;
    float turn_ki;
    float turn_kd;
    float turn_starti;

    float turn_little_settle_error;
    float turn_little_settle_time;
    float turn_large_settle_error;
    float turn_large_settle_time;
    float turn_timeout;
    

    float drive_max_volt;
    float drive_min_volt;

    float drive_kp;
    float drive_ki;
    float drive_kd;
    float drive_starti;

    float drive_little_settle_error;
    float drive_little_settle_time;
    float drive_large_settle_error;
    float drive_large_settle_time;
    float drive_timeout;

    float theta_max_volt;
    float theta_kp;
    float theta_ki;
    float theta_kd;
    float theta_starti;

    float cascade_max_volt;
    float cascade_min_volt;

    float cascade_kp;
    float cascade_ki;
    float cascade_kd;
    float cascade_starti;
    float cascade_settle_error;
   

    float toggle_kp;
    float toggle_ki;
    float toggle_kd;
    float toggle_starti;
    float toggle_settle_error;

    float boomerang_lead;
    float boomerang_setback;

    // Used to configure to robot
    Drive(motor_group DriveL, motor_group DriveR, int imu_port, float wheel_diameter, float wheel_ratio, float imu_scale,
           int ForwardTracker_port, float Vert_Tracker_Diameter, float Vert_Tracker_Offset);

     
    void drive_with_volt(float leftvolt, float rightvolt);
    
    float get_absolute_theta();
    float get_left_pos_in();
    float get_right_pos_in();

    void set_turn_constants(float turn_max_volt, float turn_kp, float turn_ki, float turn_kd, float turn_starti); 
    void set_drive_constants(float drive_max_volt, float drive_kp, float drive_ki, float drive_kd, float drive_starti);
    void set_theta_constants(float theta_max_volt, float theta_kp, float theta_ki, float theta_kd, float theta_starti);
    void set_cascade_constants(float cascade_kp, float cascade_ki, float cascade_kd, float cascade_starti, float cascade_settle_error);
    void set_toggle_constants(float toggle_kp, float toggle_ki, float toggle_kd, float toggle_starti, float toggle_settle_error);

    void set_turn_exit_conditions(float turn_little_settle_error, float turn_little_settle_time, float turn_large_settle_error, float turn_large_settle_time, float turn_timeout);
    void set_drive_exit_conditions(float drive_little_settle_error, float drive_little_settle_time, float drive_large_settle_error, float drive_large_settle_time, float drive_timeout);
    
    void turn(float theta);
    void turn(float theta, float turn_max_volt);
    void turn(float theta, float turn_max_volt, float turn_little_settle_error, float turn_little_settle_time, float turn_large_settle_error, float turn_large_settle_time, float turn_timeout, float turn_kp, float turn_ki, float turn_kd, float turn_starti);


    void drive_dist(float distance);
    void drive_dist(float distance, float theta);
    void drive_dist(float distance, float theta, float drive_max_volt, float theta_max_volt);
    void drive_dist(float distance, float theta, float drive_max_volt, float theta_max_volt, float drive_little_settle_error, float drive_little_settle_time, float drive_large_settle_error, float drive_large_settle_time, float drive_timeout, 
                        float drive_kp, float drive_ki, float drive_kd, float drive_starti, float theta_kp, float theta_ki, float theta_kd, float theta_starti);


    void cascade_pos(float position);
    void cascade_pos(float position, float cascade_kp, float cascade_ki, float cascade_kd, float cascade_starti, float cascade_settle_error);

    void toggle_pos(float target);
    void toggle_pos(float target, float toggle_kp, float toggle_ki, float toggle_kd, float toggle_starti, float toggle_settle_error);
   


class Odom odom;
  float get_ForwardTracker_position();
  float get_SidewaysTracker_position();
  void set_coordinates(float X_position, float Y_position, float orientation_deg);
  void set_theta(float orientation_deg);
  void position_track();
  static int position_track_task();
  vex::task odom_task;
  float get_X_position();
  float get_Y_position();

  void drive_stop(vex::brakeType mode);

  void drive_to_point(float X_position, float Y_position);
  void drive_to_point(float X_position, float Y_position, float drive_min_volt, float drive_max_volt, float heading_max_volt, float drive_little_settle_error, float drive_little_settle_time, float drive_large_settle_error, float drive_large_settle_time, float drive_timeout, float drive_kp, float drive_ki, float drive_kd, float drive_starti, float heading_kp, float heading_ki, float heading_kd, float heading_starti);
  
  void drive_to_pose(float X_position, float Y_position, float theta);
  void drive_to_pose(float X_position, float Y_position, float theta, float lead, float setback, float drive_min_volt);
  void drive_to_pose(float X_position, float Y_position, float theta, float lead, float setback, float drive_min_volt, float drive_max_volt, float heading_max_volt, float drive_little_settle_error, float drive_little_settle_time, float drive_large_settle_error, float drive_large_settle_time,  float drive_timeout, float drive_kp, float drive_ki, float drive_kd, float drive_starti, float heading_kp, float heading_ki, float heading_kd, float heading_starti);
  
  void turn_to_point(float X_position, float Y_position);
  void turn_to_point(float X_position, float Y_position, float extra_theta_deg);
  void turn_to_point(float X_position, float Y_position, float extra_theta_deg, float turn_max_volt, float turn_little_settle_error, float turn_little_settle_time, float turn_large_settle_error, float turn_large_settle_time, float turn_timeout, float turn_kp, float turn_ki, float turn_kd, float turn_starti);
  
  void follow_path(float X_postion, float Y_position, float theta);


    void arcade_split();
    void arcade_single();

    
};