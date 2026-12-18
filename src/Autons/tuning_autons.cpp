#include "vex.h"

void default_constants(){
  // Each constant set, is in the form of: (maxVoltage, kP, kI, kD, startI).
  chassis.set_drive_constants(12, 1.4, 0, 0, 0);
  chassis.set_theta_constants(12, 0.12, 0, 0.001, 0);
  chassis.set_turn_constants(12, 0.14, 0.5, 0.001, 15);
  chassis.set_cascade_constants(0.7, 0.01, 0, 0, 2);
  chassis.set_toggle_constants(0.085, 0.03, 0, 30, 2);
  // 0.18, 0.001, 0.02
  // Each exit condition set, is in the form of: 
  // (little_settle_error, little_settle_time, large_settle_error, large_settle_time, timeout).
  chassis.set_drive_exit_conditions(1, 300, 2, 550, 3000);
  chassis.set_turn_exit_conditions(0.5, 250, 1.5, 350, 1000);
}

void motion_chain_constants(){
  chassis.drive_little_settle_time = 0;
  chassis.drive_min_volt = 3;
  chassis.turn_little_settle_time = 0;
  chassis.drive_max_volt = 10;
  chassis.turn_max_volt = 10;
  chassis.theta_max_volt = 10;
}

void odom_constants(){
  default_constants();
  //chassis.drive_kd = 0;
  chassis.theta_max_volt = 12;
  chassis.drive_max_volt = 6;
  chassis.drive_little_settle_error = 0.5;
  chassis.drive_large_settle_error = 2;
  chassis.boomerang_lead = .5;
  //chassis.boomerang_setback = 0;
  chassis.drive_min_volt = 0;
}

void cascade_test(){
  default_constants();
  Lift_Rot.setPosition(0, deg);
  chassis.cascade_pos(0);
  chassis.cascade_pos(500);
  chassis.cascade_pos(50);
  chassis.cascade_pos(2000);
  chassis.cascade_pos(0);
  chassis.drive_stop(coast);
}

void toggle_test(){
  default_constants();
  Toggle_Rot.setPosition(0, deg);
  chassis.toggle_pos(225);
  chassis.toggle_pos(135);
  chassis.toggle_pos(225);
  chassis.toggle_pos(135);
  chassis.toggle_pos(180);
  chassis.toggle_pos(90);
  chassis.toggle_pos(90);
  chassis.toggle_pos(360);
  chassis.drive_stop(coast);
}

void turn_test(){
  default_constants();
  //chassis.drive_stop(coast);
  while(IMU.isCalibrating() == true) wait(5, msec);
  chassis.set_theta(0);
  chassis.turn(180);
  chassis.turn(-45);
  chassis.turn(10);
  chassis.turn(0);
  chassis.turn(135);
  chassis.turn(0);
  
}

void drive_test(){
  chassis.drive_dist(5);
  //chassis.drive_dist(-10);
  //chassis.drive_dist(10);
  //chassis.drive_dist(-15);
  //chassis.drive_dist(10);
  //chassis.drive_dist(-15);
  chassis.drive_stop(brake);
}

void theta_test(){
  
}

void odom_test_point(){
  odom_constants();
  //chassis.drive_max_volt = 6;
  while(IMU.isCalibrating() == true) wait(10, msec);
  chassis.set_coordinates(0, 0, 0);

  chassis.drive_to_point(0, 5);
  chassis.drive_to_point(5, 10);
  chassis.drive_to_pose(0, 0, 0);
  //chassis.drive_to_pose(10, 10, -45);
  //chassis.drive_to_pose(0, 0, 0);
  //chassis.drive_to_point(0, 20);
  //chassis.drive_to_point(0, 0);
  chassis.drive_stop(brake);
}

void odom_test_pose(){
  
}

void motion_chaining_test(){
  
}