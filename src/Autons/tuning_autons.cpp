#include "vex.h"

void default_constants(){
  // Each constant set, is in the form of: (maxVoltage, kP, kI, kD, startI).
  chassis.set_drive_constants(12, 1, 0, 10, 0);
  chassis.set_theta_constants(12, 0.2, 0, 1, 0);
  chassis.set_turn_constants(12, 0.2, 0.03, 1.4, 15);
  // 0.18, 0.001, 0.02
  // Each exit condition set, is in the form of: 
  // (little_settle_error, little_settle_time, large_settle_error, large_settle_time, timeout).
  chassis.set_drive_exit_conditions(0.5, 180, 1, 300, 3000);
  chassis.set_turn_exit_conditions(1, 200, 2.5, 350, 1000);
}



void turn_test(){
  default_constants();
  //chassis.drive_stop(coast);
  while(IMU.isCalibrating() == true);
  chassis.set_theta(0);
  chassis.turn(180);
  chassis.turn(-45);
  chassis.turn(10);
  chassis.turn(0);
  chassis.turn(135);
  chassis.turn(0);
  
}

void drive_test(){
  chassis.drive_dist(20);
  chassis.drive_dist(-10);
  chassis.drive_dist(10);
  chassis.drive_dist(-15);
  chassis.drive_dist(10);
  chassis.drive_dist(-15);
}

void theta_test(){
  
}

void odom_test_point(){

}

void odom_test_pose(){
  
}

void motion_chaining_test(){
  
}