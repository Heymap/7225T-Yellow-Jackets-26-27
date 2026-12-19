#include "vex.h"



void Alt_Corner_Near(){
 
  ////INITIALIZING CODE////
  while(IMU.isCalibrating() == true) wait(10, msec);
  chassis.set_coordinates(0, 0, 135);
  Holder.stop(coast);
  Cascade.stop(hold);
  Toggle_Rot.setPosition(0, deg);
  Cascade.setVelocity(100, pct);
  Cascade.setMaxTorque(100, pct);
  Cascade.resetPosition();
  Cascade.setPosition(0, deg);
  chassis.drive_stop(hold);

  

  ////PRELOAD////

  Cascade.setVelocity(100, velocityUnits::pct);
  Cascade.spinFor(fwd, 275, deg, false);
  wait(100, msec);
  chassis.drive_little_settle_time = 0;
  chassis.drive_dist(-9.4, 135, 10, 12);
  default_constants();
  wait(200, msec);
  Cascade.stop();
  Cascade.spinFor(fwd, -125, deg, false);
  Holder.spin(fwd, -12, volt);
  wait(150, msec);
  chassis.drive_timeout = 1100;
  chassis.drive_dist(10, 180, 10, 12);
  default_constants();

  

  ////PIN & CUP////

  Cascade.spinFor(fwd, -100, deg, false);
  motion_chain_constants();
  Holder.spin(fwd, -12, volt);
  chassis.drive_dist(-10, -125, 5.25, 12);
  Cascade.spinToPosition(0, deg, false);
  Holder.spin(fwd, 12, volt);
  wait(150, msec);
  chassis.drive_dist(-2, -145);
  Cascade.spinFor(fwd, 480, deg, false);
  chassis.drive_stop(hold);
  chassis.turn_little_settle_time = 200;
  chassis.turn_large_settle_time = 500;
  chassis.turn_kp = 0.13;
  chassis.turn_kd = 0.003;
  chassis.turn(100);
  chassis.drive_stop(coast);
  chassis.drive_dist(-14, 100);
  chassis.drive_stop(hold);
  chassis.drive_dist(-2, 100);
  wait(100, msec);
  Cascade.spinFor(fwd, -480, deg, false);
  wait(150, msec);
  chassis.drive_dist(1, 100);
  Holder.spin(fwd, -12, volt);
  wait(200, msec);



  ////PIN & CUP - WALL////
  chassis.drive_dist(16, 100);
  chassis.turn(65);
  chassis.drive_dist(-20, 80, 6, 8);
  Holder.spin(fwd, 12, volt);
  chassis.drive_dist(-10, 90);
  wait(250, msec);
  Cascade.spinFor(fwd, 800, deg, false);
  chassis.drive_dist(-15, 90);

  chassis.turn(180);
  chassis.drive_timeout = 0;
  chassis.drive_dist(5);
  chassis.toggle_pos(240);

  chassis.drive_dist(-15, -125, 6, 9);
  Cascade.spinFor(fwd, -800, deg, false);

}

void Alt_Corner_Side(){
    
  ////INITIALIZING CODE////
  while(IMU.isCalibrating() == true) wait(10, msec);
  chassis.set_coordinates(0, 0, -135);
  Holder.stop(coast);
  Cascade.stop(hold);
  Toggle_Rot.setPosition(0, deg);
  Cascade.setVelocity(100, pct);
  Cascade.setMaxTorque(100, pct);
  Cascade.resetPosition();
  Cascade.setPosition(0, deg);
  chassis.drive_stop(hold);

  

  ////PRELOAD////

  Cascade.setVelocity(100, velocityUnits::pct);
  Cascade.spinFor(fwd, 320, deg, false);
  wait(250, msec);
  chassis.drive_dist(-9.75, -135, 9, 12);
  default_constants();
  wait(200, msec);
  Cascade.stop();
  Cascade.spinFor(fwd, -320, deg, false);
  wait(200, msec);
  Holder.spin(fwd, -12, volt);
  wait(150, msec);
  chassis.drive_timeout = 1100;
  chassis.drive_dist(10, -135, 10, 12);
  default_constants();

  


  
  ////PIN & CUP - WALL////
  chassis.turn(-50);

  Holder.spin(fwd, 12, volt);
  chassis.drive_dist(-20, -80, 2, 3);
  wait(250, msec);
  Cascade.spinFor(fwd, 700, deg, false);
  chassis.drive_dist(-25, -90);
  chassis.drive_dist(5, -90);

  chassis.turn(180);
  chassis.drive_timeout = 600;
  chassis.drive_dist(5);
  chassis.drive_dist(-0.5);

  chassis.toggle_settle_error = 5;
  chassis.toggle_pos(240);
  chassis.turn(-117);
  default_constants();
  chassis.drive_dist(-20, -117, 6, 6);
  Cascade.setVelocity(70, pct);
  Cascade.spinFor(fwd, -700, deg, false);
  wait(150, msec);
  Cascade.setVelocity(100, pct);
  Holder.spin(fwd, -12, volt);
  wait(100, msec);
  chassis.drive_stop(hold);
  chassis.drive_dist(5);

}