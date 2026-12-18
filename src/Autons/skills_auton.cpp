#include "vex.h"

void motion_chain_constants(){
  chassis.drive_little_settle_time = 0;
  chassis.drive_min_volt = 3;
  chassis.turn_little_settle_time = 0;
  chassis.drive_max_volt = 10;
  chassis.turn_max_volt = 10;
  chassis.theta_max_volt = 10;
}

/**
 * This autonomous route has to potential score 88 points
 * 
 * 80 Points from stacking:
 *  - 1 Preload
 *  - 2 Starting Pins & Cups
 *  - 5 Total Matchloads
 * 
 * 8 Points from Park
 * 
 * Both Toggles are flipped at the end of the autonomous
 *  - Reason: To minimize driving errors, due to the all omni wheel drivetrain
 */

void Skills(){

  ////INITIALIZING CODE////
  while(IMU.isCalibrating() == true) wait(5, msec);
  chassis.set_coordinates(0, 0, 135);
  Cascade.setVelocity(100, velocityUnits::pct);
  Cascade.setMaxTorque(100, pct);
  Holder.stop(coast);
  Cascade.stop(hold);
  Cascade.resetPosition();
  Cascade.setPosition(0, deg);
  chassis.drive_stop(hold);
  


  ////PRELOAD////

  Cascade.setVelocity(100, velocityUnits::pct);
  Cascade.spinFor(fwd, 275, deg, false);
  wait(100, msec);
  chassis.drive_little_settle_time = 100;
  chassis.drive_dist(-9.75, 135, 9, 12);
  default_constants();
  wait(200, msec);
  Cascade.stop();
  Cascade.spinFor(fwd, -125, deg, false);
  Holder.spin(fwd, -12, volt);
  wait(150, msec);
  chassis.drive_timeout = 1100;
  chassis.drive_dist(10.1, 180, 10, 12);
  default_constants();

  

  ////PIN & CUP////

  Cascade.spinFor(fwd, -100, deg, false);
  motion_chain_constants();
  Holder.spin(fwd, -12, volt);
  chassis.drive_dist(-11, -125, 5.4, 12);
  Cascade.spinToPosition(0, deg, false);
  Holder.spin(fwd, 12, volt);
  wait(150, msec);
  chassis.drive_dist(-2, -145);
  Cascade.spinFor(fwd, 480, deg, false);
  chassis.drive_stop(hold);
  chassis.turn_little_settle_time = 200;
  chassis.turn_large_settle_time = 500;
  chassis.turn_kd = 0.001;
  chassis.turn(100);
  chassis.drive_stop(coast);
  chassis.drive_min_volt = 3;
  chassis.drive_dist(-14, 100, 10, 10);
  chassis.drive_stop(hold);
  chassis.drive_dist(-2, 100, 3, 3);
  wait(200, msec);
  Cascade.spinFor(fwd, -480, deg, false);
  wait(175, msec);
  chassis.drive_dist(1, 100);
  Holder.spin(fwd, -12, volt);
  wait(200, msec);



  ////FIRST MATCHLOAD////

  chassis.drive_kd = 0.01;
  chassis.drive_timeout = 3500;
  chassis.drive_dist(33, 90, 8, 12);
  chassis.drive_dist(-2, 90);
  chassis.turn(1);
  Holder.spin(fwd, 12, volt);
  motion_chain_constants();
  chassis.drive_timeout = 1450;
  chassis.drive_stop(coast);
  chassis.drive_dist(-11.5, 1);
  chassis.drive_stop(hold);
  chassis.drive_dist(0.75, 1);
  default_constants();
  wait(250, msec);
  chassis.drive_stop(hold);
  Cascade.setMaxTorque(1000, pct);
  Cascade.setVelocity(200, pct);
  Cascade.spinFor(fwd, 830, deg, false);
  chassis.drive_dist(14.9, 0, 6, 8);
  chassis.turn(90);
  chassis.drive_min_volt = 2;
  chassis.drive_dist(-27, 90, 8, 12);
  chassis.drive_min_volt = 0;
  chassis.drive_dist(-1.5, 90, 3, 6);
  Cascade.setVelocity(70, pct);
  Cascade.spinFor(fwd, -830, deg, false);
  wait(150, msec);
  Holder.spin(fwd, -12, volt);
  wait(200, msec);
  Cascade.setVelocity(100, pct);



  ////SECOND MATCHLOAD////

  chassis.drive_kd = 0.01;
  chassis.drive_dist(31.8, 91);
  chassis.drive_dist(-2.8, 91);
  chassis.turn(2);
  Holder.spin(fwd, 12, volt);
  motion_chain_constants();
  chassis.drive_timeout = 1500;
  chassis.drive_stop(coast);
  chassis.drive_dist(-15, 2);
  chassis.drive_stop(hold);
  chassis.drive_dist(0.75, 2);
  default_constants();
  wait(250, msec);
  chassis.drive_stop(hold);
  Cascade.setMaxTorque(1000, pct);
  Cascade.setVelocity(200, pct);
  Cascade.spinFor(fwd, 920, deg, false);
  chassis.drive_dist(14.9, 0, 6, 8);
  chassis.turn(90);
  chassis.drive_min_volt = 2;
  chassis.drive_dist(-27, 90, 8, 12);
  chassis.drive_min_volt = 0;
  chassis.drive_dist(-1.5, 90, 3, 6);
  Cascade.setVelocity(70, pct);
  Cascade.spinFor(fwd, -920, deg, false);
  wait(150, msec);
  Holder.spin(fwd, -12, volt);
  wait(200, msec);
  Cascade.setVelocity(100, pct);



  ////THIRD MATCHLOAD////

  chassis.drive_kd = 0.01;
  chassis.drive_dist(31.8, 91);
  chassis.drive_dist(-2.8, 91);
  chassis.turn(3);
  Holder.spin(fwd, 12, volt);
  motion_chain_constants();
  chassis.drive_timeout = 1500;
  chassis.drive_stop(coast);
  chassis.drive_dist(-14, 3);
  chassis.drive_stop(hold);
  chassis.drive_dist(0.75, 3);
  default_constants();
  wait(250, msec);
  chassis.drive_stop(hold);
  Cascade.spinFor(fwd, 1150, deg, false);
  chassis.drive_dist(14.9, 0, 6, 8);
  chassis.turn(90);
  chassis.drive_min_volt = 2;
  chassis.drive_dist(-27, 90, 8, 12);
  chassis.drive_min_volt = 0;
  chassis.drive_dist(-2.5, 90, 3, 6);
  Cascade.setVelocity(70, pct);
  Cascade.spinFor(fwd, -1150, deg, false);
  chassis.drive_dist(0.5, 90);
  Holder.spin(fwd, -12, volt);
  wait(200, msec);
  Cascade.setVelocity(100, pct);



  ////FIRST MATCHLOAD - SECOND GOAL////

  chassis.drive_kd = 0.01;
  chassis.drive_dist(31.8, 91);
  Cascade.spinToPosition(0, deg, false);
  //chassis.set_theta(90);                    ///////////////
  chassis.drive_dist(-3, 90);
  chassis.turn(2);
  Holder.spin(fwd, 12, volt);
  motion_chain_constants();
  chassis.drive_timeout = 1500;
  chassis.drive_stop(coast);
  chassis.drive_dist(-13, 2);
  chassis.drive_stop(hold);
  chassis.drive_dist(0.25, 0);
  default_constants();
  wait(250, msec);
  chassis.drive_stop(hold);
  Cascade.spinFor(fwd, 320, deg, false);
  chassis.drive_dist(48, 0, 10, 10);
  Holder.stop();
  chassis.turn(50);
  chassis.drive_dist(-10, 50);
  Cascade.spinFor(fwd, -320, deg, false);
  wait(150, msec);
  Holder.spin(fwd, -12, volt);



  ////SECOND MATCHLOAD - SECOND GOAL////

  wait(200, msec);
  chassis.drive_dist(10, 50);
  Holder.stop();
  chassis.turn(1);
  chassis.drive_dist(-50, 1, 8, 10);
  //chassis.set_theta(0);                   /////////////////
  Holder.spin(fwd, 12, volt);
  chassis.drive_timeout = 700;
  chassis.drive_dist(-5, 0);
  wait(250, msec);
  chassis.drive_timeout = 3500;
  Cascade.spinFor(fwd, 500, deg, false);
  chassis.drive_dist(53, 0, 8, 8);
  chassis.turn(40);
  chassis.drive_dist(-11, 40);
  Cascade.spinFor(fwd, -500, deg, false);
  wait(150, msec);
  Holder.spin(fwd, -12, volt);
  wait(200, msec);



  ////SIDE TOGGLE////

  chassis.drive_dist(15, 30);
  chassis.turn(90);
  chassis.drive_stop(brake);
  chassis.drive_dist(3.5);
  chassis.drive_dist(-0.5);
  chassis.toggle_settle_error = 4;
  chassis.toggle_pos(240);



  ////PIN & CUP - SECOND////

  chassis.drive_dist(-38.8, 90, 10, 12);
  
  chassis.turn(0);
  Holder.spin(fwd, -12, volt);
  chassis.drive_min_volt = 4;
  chassis.drive_dist(-9, 0, 10, 10);
  Holder.spin(fwd, 12, volt);
  chassis.drive_dist(-3, 0, 3, 3);
  wait(100, msec);
  Cascade.spinFor(fwd, 850, deg, false);
  chassis.turn(-73);
  chassis.drive_dist(-18, -73, 10, 10);
  chassis.drive_dist(-2, -73, 3, 3);
  Cascade.setVelocity(70, pct);
  Cascade.spinFor(fwd, -850, deg, false);
  wait(200, msec);
  Holder.spin(fwd, -12, volt);
  wait(150, msec);



  ////NEAR TOGGLE & PARK////

  chassis.drive_dist(40, -130, 10, 12);
  Cascade.setVelocity(100, pct);
  chassis.drive_timeout = 3000;
  chassis.drive_dist(37, 180, 6, 12);
  chassis.toggle_pos(240);
  chassis.drive_stop(coast);
  chassis.drive_dist(-50, 180);

}