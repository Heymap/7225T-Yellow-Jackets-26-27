#include "vex.h"

void motion_chain_constants(){
  chassis.drive_little_settle_time = 0;
  chassis.drive_min_volt = 3;
  chassis.turn_little_settle_time = 0;
  chassis.drive_max_volt = 10;
  chassis.turn_max_volt = 10;
  chassis.theta_max_volt = 10;
}

void Skills(){

  ////INITIALIZING CODE////
  while(IMU.isCalibrating() == true) wait(10, msec);
  chassis.set_coordinates(0, 0, 135);
  Holder.stop(coast);
  Cascade.stop(hold);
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
  chassis.drive_dist(-10, -120, 5.25, 12);
  Cascade.spinToPosition(0, deg, false);
  Cascade.setPosition(0, deg);
  Holder.spin(fwd, 12, volt);
  wait(150, msec);
  chassis.drive_dist(-2, -145);
  Cascade.spinFor(fwd, 500, deg, false);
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
  wait(50, msec);
  Cascade.spinFor(fwd, -460, deg, false);
  wait(150, msec);
  chassis.drive_dist(1, 100);
  Holder.spin(fwd, -12, volt);
  wait(200, msec);


  ////FIRST MATCHLOAD////

  chassis.drive_kd = 0.01;
  chassis.drive_dist(31.8, 90, 8, 12);
  chassis.drive_dist(-2, 90);
  chassis.turn(0);
  Holder.spin(fwd, 12, volt);
  motion_chain_constants();
  chassis.drive_timeout = 1700;
  chassis.drive_stop(coast);
  chassis.drive_dist(-12, 0);
  chassis.drive_stop(hold);
  chassis.drive_dist(0.5, 0);
  default_constants();
  wait(250, msec);
  chassis.drive_stop(hold);
  Cascade.spinFor(fwd, 700, deg, false);
  chassis.drive_dist(14.8, 0, 6, 8);
  chassis.turn(90);
  chassis.drive_dist(-27, 90, 8, 12);
  chassis.drive_dist(-1.5, 90, 3, 6);
  Cascade.setVelocity(70, pct);
  Cascade.spinFor(fwd, -700, deg, false);
  wait(150, msec);
  Holder.spin(fwd, -12, volt);
  wait(200, msec);
  Cascade.setVelocity(100, pct);


  ////SECOND MATCHLOAD

  chassis.drive_kd = 0.01;
  chassis.drive_dist(31.8, 91);
  chassis.drive_dist(-3, 91);
  chassis.turn(1.5);
  Holder.spin(fwd, 12, volt);
  motion_chain_constants();
  chassis.drive_timeout = 1700;
  chassis.drive_stop(coast);
  chassis.drive_dist(-15.25, 1.5);
  chassis.drive_stop(hold);
  chassis.drive_dist(0.5, 1.5);
  default_constants();
  wait(250, msec);
  chassis.drive_stop(hold);
  Cascade.spinFor(fwd, 830, deg, false);
  chassis.drive_dist(14.8, 0, 6, 8);
  chassis.turn(90);
  chassis.drive_dist(-27, 90, 8, 12);
  chassis.drive_dist(-1.5, 90, 3, 6);
  Cascade.setVelocity(70, pct);
  Cascade.spinFor(fwd, -830, deg, false);
  wait(150, msec);
  Holder.spin(fwd, -12, volt);
  wait(200, msec);
  Cascade.setVelocity(100, pct);


  ////THIRD MATCHLOAD////

  chassis.drive_kd = 0.01;
  chassis.drive_dist(31.8, 91);
  chassis.drive_dist(-3, 91);
  chassis.turn(1.5);
  Holder.spin(fwd, 12, volt);
  motion_chain_constants();
  chassis.drive_timeout = 1700;
  chassis.drive_stop(coast);
  chassis.drive_dist(-15.5, 1.5);
  chassis.drive_stop(hold);
  chassis.drive_dist(0.5, 1.5);
  default_constants();
  wait(250, msec);
  chassis.drive_stop(hold);
  Cascade.spinFor(fwd, 980, deg, false);
  chassis.drive_dist(14.8, 0, 6, 8);
  chassis.turn(90);
  chassis.drive_dist(-27, 90, 8, 12);
  chassis.drive_dist(-1.5, 90, 3, 6);
  Cascade.setVelocity(70, pct);
  Cascade.spinFor(fwd, -980, deg, false);
  wait(150, msec);
  Holder.spin(fwd, -12, volt);
  wait(200, msec);
  Cascade.setVelocity(100, pct);


  ////FIRST MATCHLOAD - SECOND GOAL////

  chassis.drive_kd = 0.01;
  chassis.drive_dist(31.8, 91);
  chassis.drive_dist(-3, 91);
  chassis.turn(2);
  Holder.spin(fwd, 12, volt);
  motion_chain_constants();
  chassis.drive_timeout = 1700;
  chassis.drive_stop(coast);
  chassis.drive_dist(-15, 2);
  chassis.drive_stop(hold);
  chassis.drive_dist(0.5, 2);
  default_constants();
  wait(250, msec);
  chassis.drive_stop(hold);


  ////SECOND MATCHLOAD - SECOND GOAL////

  Cascade.spinFor(fwd, 400, deg, false);
  chassis.drive_dist(51, 2);
  chassis.turn(45);
  chassis.drive_dist(-12, 45);
  Cascade.spinFor(fwd, -400, deg, false);
  wait(150, msec);
  Holder.spin(fwd, -12, volt);
  wait(200, msec);
  chassis.drive_dist(11, 45);
  Holder.stop();
  chassis.turn(3);
  chassis.drive_dist(-50, 2.75, 8, 10);
  Holder.spin(fwd, 12, volt);
  chassis.drive_dist(-2.5, 0);

  
  ////THIRD MATCHLOAD - SECOND GOAL////

  wait(250, msec);
  Cascade.spinFor(fwd, 850, deg, false);
  chassis.drive_dist(51, 2.5, 8, 8);
  chassis.turn(45);
  chassis.drive_dist(-12, 45);
  Cascade.spinFor(fwd, -850, deg, false);
  wait(150, msec);
  Holder.spin(fwd, -12, volt);
  wait(200, msec);
  chassis.drive_dist(11, 45);
  chassis.turn(90);
  chassis.drive_dist(2);
  chassis.toggle_pos(240);




  wait(10, sec);


  chassis.drive_timeout = 3000;
  chassis.drive_dist(5, 60, 6, 12);
  Holder.stop();
  chassis.turn(0);
  chassis.drive_dist(26.5, 0, 8, 12);
  default_constants();
  chassis.turn_little_settle_time = 0;
  chassis.turn_kd = 0;
  chassis.turn_kp = 0.13;
  chassis.turn(45);
  Holder.spin(fwd, 12, volt);
  chassis.drive_min_volt = 3;
  chassis.drive_little_settle_time = 0;
  chassis.drive_dist(-7, 45);
  Holder.spin(fwd, 12, volt);
  chassis.drive_dist(-3.75, 45);
  wait(200, msec);
  Cascade.spinFor(fwd, 800, deg, false);
  chassis.turn_little_settle_time = 0;
  chassis.turn_kd = 0;
  chassis.turn_kp = 0.13;
  chassis.turn(12.5);
  default_constants();
  chassis.drive_timeout = 3500;
  chassis.drive_little_settle_time = 0;
  chassis.drive_min_volt = 3;
  chassis.drive_dist(-20, 12.5);
  chassis.drive_timeout = 850;
  chassis.drive_dist(-4, 12.5, 1, 1);
  Cascade.spinFor(fwd, -700, deg, false);
  wait(150, msec);
  Holder.spin(fwd, -12, volt);
  wait(50, msec);

  motion_chain_constants();
  chassis.drive_dist(5, -45, 6, 12);
  Holder.stop();
  chassis.drive_dist(25, -90, 6, 12);
  chassis.turn(180);
  chassis.drive_dist(32, 180);
  chassis.drive_timeout = 600;
  chassis.drive_dist(5, 180);
  chassis.toggle_pos(240);
  chassis.drive_dist(-5);


  
  chassis.drive_stop(coast);
}

void Five_Pin_Side(){
  odom_constants();
  while(IMU.isCalibrating() == true) wait(2, msec);
  chassis.set_coordinates(0, 0, -135);
  Holder.stop(coast);
  Cascade.stop(hold);
  Cascade.setPosition(0, deg);
  


  Cascade.setVelocity(100, velocityUnits::pct);
  Cascade.spinFor(fwd, 275, deg, false);
  wait(10, msec);
  chassis.drive_little_settle_time = 0;
  chassis.drive_dist(-9.4, -135, 10, 12);
  default_constants();
  wait(200, msec);
  Cascade.stop();
  Cascade.spinFor(fwd, -125, deg, false);
  Holder.spin(fwd, -12, volt);
  wait(150, msec);


  chassis.drive_timeout = 1100;
  chassis.drive_dist(10, 180, 10, 12);
  chassis.drive_stop(hold);
  default_constants();



  Cascade.spinFor(fwd, -100, deg, false);
  motion_chain_constants();
  Holder.spin(fwd, -12, volt);
  chassis.drive_dist(-10, 120, 5.25, 12);
  Cascade.spinToPosition(0, deg, false);
  Holder.spin(fwd, 12, volt);
  wait(150, msec);
  //Cascade.spinFor(fwd, 10, deg, false);
  chassis.drive_dist(-2, 145);
  Cascade.spinFor(fwd, 480, deg, false);
  chassis.turn_large_settle_time = 0;
  chassis.turn(-165);
  chassis.drive_stop(coast);
  chassis.drive_dist(-16.5, -60, 8.1, 12);
  chassis.drive_timeout = 500;
  chassis.drive_stop(hold);
  chassis.drive_dist(-0.5, -60, 3, 3);
  wait(150, msec);
  Cascade.spinFor(fwd, -480, deg, false);
  Holder.spin(fwd, -12, volt);
  wait(200, msec);


  chassis.drive_timeout = 3000;
  chassis.drive_dist(5, -60, 6, 12);
  Holder.stop();
  //Cascade.spinFor(fwd, -430, deg, false);
  chassis.turn(0);
  chassis.drive_dist(26.5, 0, 8, 12);
  default_constants();
  chassis.turn_little_settle_time = 0;
  chassis.turn_kd = 0;
  chassis.turn_kp = 0.13;
  chassis.turn(-45);
  Holder.spin(fwd, 12, volt);
  chassis.drive_min_volt = 3;
  chassis.drive_little_settle_time = 0;
  chassis.drive_dist(-7, -45);
  Holder.spin(fwd, 12, volt);
  chassis.drive_dist(-3.75, -45);
  wait(200, msec);
  Cascade.spinFor(fwd, 700, deg, false);
  chassis.turn_little_settle_time = 0;
  chassis.turn_kd = 0;
  chassis.turn_kp = 0.13;
  chassis.turn(-12.5);
  default_constants();
  chassis.drive_timeout = 3500;
  chassis.drive_little_settle_time = 0;
  chassis.drive_min_volt = 3;
  chassis.drive_dist(-20, -12.5);
  chassis.drive_timeout = 850;
  chassis.drive_dist(-4, -12.5, 1, 1);
  Cascade.spinFor(fwd, -700, deg, false);
  wait(150, msec);
  Holder.spin(fwd, -12, volt);
  wait(50, msec);

  motion_chain_constants();
  chassis.drive_dist(5, 45, 6, 12);
  Holder.stop();
  chassis.drive_dist(25, 90, 6, 12);
  chassis.turn(180);
  chassis.drive_dist(32, 180);
  chassis.drive_timeout = 600;
  chassis.drive_dist(5, 180);
  chassis.toggle_pos(240);
  chassis.drive_dist(-5);


  
  chassis.drive_stop(coast);
}

void Five_Pin_Near(){
  ////INITIALIZING CODE////
  while(IMU.isCalibrating() == true) wait(10, msec);
  chassis.set_coordinates(0, 0, 135);
  Holder.stop(coast);
  Cascade.stop(hold);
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


  Cascade.spinFor(fwd, -100, deg, false);
  motion_chain_constants();
  Holder.spin(fwd, -12, volt);
  chassis.drive_dist(-10, -125, 5.25, 12);
  Cascade.spinToPosition(0, deg, false);
  Holder.spin(fwd, 12, volt);
  wait(150, msec);
  //Cascade.spinFor(fwd, 10, deg, false);
  chassis.drive_dist(-2, -145);
  Cascade.spinFor(fwd, 480, deg, false);
  chassis.turn_large_settle_time = 0;
  chassis.turn(165);
  chassis.drive_stop(coast);
  chassis.drive_dist(-16.75, 60, 9, 12);
  chassis.drive_timeout = 500;
  chassis.drive_stop(hold);
  chassis.drive_dist(-0.5, 60, 3, 3);
  wait(150, msec);
  Cascade.setVelocity(70, pct);
  Cascade.spinFor(fwd, -480, deg, false);
  wait(150, msec);
  Cascade.setVelocity(100, pct);
  Holder.spin(fwd, -12, volt);
  wait(200, msec);


  chassis.drive_timeout = 3000;
  chassis.drive_dist(5, 60, 6, 12);
  Holder.stop();
  chassis.turn(0);
  chassis.drive_dist(27, 0, 8, 12);
  default_constants();
  chassis.turn_kd = 0.001;
  chassis.turn_kp = 0.13;
  Holder.spin(fwd, -12, volt);
  chassis.turn(45);
  chassis.drive_min_volt = 3;
  chassis.drive_little_settle_time = 0;
  chassis.drive_dist(-7, 45);
  Holder.spin(fwd, 12, volt);
  chassis.drive_dist(-2.75, 45);
  wait(200, msec);
  Cascade.spinFor(fwd, 700, deg, false);
  chassis.turn_little_settle_time = 0;
  chassis.turn_kd = 0.001;
  chassis.turn_kp = 0.13;
  chassis.turn(12.5);
  default_constants();
  chassis.drive_timeout = 3500;
  chassis.drive_little_settle_time = 0;
  chassis.drive_min_volt = 3;
  chassis.drive_dist(-20, 12.5);
  chassis.drive_timeout = 850;
  chassis.drive_dist(-4, 12.5, 1, 1);
  Cascade.setVelocity(70, pct);
  Cascade.spinFor(fwd, -700, deg, false);
  wait(150, msec);
  Cascade.setVelocity(100, pct);
  Holder.spin(fwd, -12, volt);
  wait(200, msec);

  motion_chain_constants();
  chassis.drive_dist(5, -45, 6, 12);
  Holder.stop();
  chassis.drive_dist(25, -90, 6, 12);
  chassis.turn(185);
  chassis.drive_stop(coast);
  chassis.drive_dist(31.5, 185, 10, 12);
  chassis.drive_timeout = 600;
  chassis.drive_dist(5, 180);
  chassis.toggle_pos(240);
  chassis.drive_dist(-10);


  
  chassis.drive_stop(coast);
}

void Solo_Near_Forked(){
  odom_constants();
  while(IMU.isCalibrating() == true); //wait(10, msec);
  chassis.set_coordinates(0, 0, 135);
  Holder.stop(coast);
  Cascade.stop(hold);
  Cascade.setPosition(0, deg);
  


  Cascade.setVelocity(100, velocityUnits::pct);
  Cascade.spinFor(fwd, 225, deg, false);
  chassis.drive_little_settle_time = 0;
  chassis.drive_dist(-9.5, 135);
  default_constants();
  wait(200, msec);
  Cascade.stop();
  Cascade.spinFor(fwd, -150, deg, false);
  Holder.spin(fwd, -12, volt);
  wait(150, msec);


  chassis.drive_timeout = 1100;
  chassis.drive_dist(10, 180, 10, 12);
  chassis.drive_stop(hold);
  default_constants();


  //Cascade.spinFor(fwd, -150, deg, false);
  Cascade.spinToPosition(0, deg, false);
  motion_chain_constants();
  Holder.spin(fwd, -12, volt);
  chassis.drive_dist(-10, -120, 5.25, 12);
  Holder.spin(fwd, 12, volt);
  wait(150, msec);
  Cascade.spinFor(fwd, 10, deg, false);
  chassis.drive_dist(-2, -145);
  Cascade.spinFor(fwd, 490, deg, false);
  chassis.turn_large_settle_time = 0;
  chassis.turn(165);
  chassis.drive_dist(-17.75, 60, 8.125, 12);
  chassis.drive_timeout = 500;
  chassis.drive_dist(-1.5, 60, 6, 6);
  wait(50, msec);
  Cascade.setVelocity(50, pct);
  Cascade.spinFor(fwd, -50, deg, false);
  //wait(125, msec);
  Holder.spin(fwd, -13, volt);
  wait(200, msec);


  chassis.drive_timeout = 3000;
  chassis.drive_dist(5, 0, 6, 12);
  Holder.stop();
  Cascade.spinFor(fwd, -400, deg, false);
  chassis.drive_dist(25);
  default_constants();
  chassis.turn_little_settle_time = 0;
  chassis.turn_kd = 0;
  chassis.turn_kp = 0.13;
  chassis.turn(54.5);
  Holder.spin(fwd, 12, volt);
  chassis.drive_min_volt = 3;
  chassis.drive_little_settle_time = 0;
  chassis.drive_dist(-9);
  Holder.spin(fwd, 12, volt);
  chassis.drive_dist(-2.5);
  wait(200, msec);
  Cascade.spinFor(fwd, 645, deg, false);
  chassis.turn_little_settle_time = 0;
  chassis.turn_kd = 0;
  chassis.turn_kp = 0.13;
  chassis.turn(13.75);
  default_constants();
  chassis.drive_timeout = 3500;
  chassis.drive_little_settle_time = 0;
  chassis.drive_min_volt = 3;
  chassis.drive_dist(-20.5);
  chassis.drive_timeout = 850;
  chassis.drive_dist(-4, 13.75, 1, 1);
  Cascade.spinFor(fwd, -650, deg, false);
  wait(100, msec);
  Holder.spin(fwd, -12, volt);
  wait(50, msec);

  //Cascade.spinFor(fwd, -600, deg, false);
  default_constants();
  chassis.drive_min_volt = 12;
  chassis.drive_little_settle_time = 0;
  chassis.drive_little_settle_error = 3;
  chassis.drive_timeout = 3000;
  chassis.drive_dist(15, 14);
  chassis.drive_dist(44, 90, 10, 12);
  chassis.drive_timeout = 1100;
  chassis.drive_dist(9);
  chassis.toggle_kp = 0.082;
  chassis.toggle_settle_error = 3;
  chassis.toggle_pos(240);
  waitUntil(Toggle.isDone());


  chassis.drive_timeout = 5000;
  chassis.drive_min_volt = 12;
  chassis.turn_little_settle_time = 0;
  chassis.drive_little_settle_time = 0;
  chassis.drive_dist(-65, 45, 11, 11);
  chassis.turn(180);
  chassis.drive_timeout = 2850;
  chassis.drive_dist(31, 180);
  chassis.toggle_pos(240);
  chassis.drive_dist(-15);
  
  chassis.drive_stop(coast);
}

void Solo_Near(){
  odom_constants();
  while(IMU.isCalibrating() == true) wait(10, msec);
  chassis.set_coordinates(0, 0, 135);
  Holder.stop(coast);
  Cascade.stop(hold);
  


  Cascade.setVelocity(100, velocityUnits::pct);
  Cascade.spinFor(fwd, 250, deg, false);
  chassis.drive_little_settle_time = 0;
  chassis.drive_dist(-9.5, 135);
  default_constants();
  wait(200, msec);
  Cascade.stop();
  Cascade.spinFor(fwd, -100, deg, false);
  Holder.spin(fwd, -12, volt);
  wait(150, msec);
  chassis.drive_timeout = 1100;
  chassis.drive_dist(10, 180, 10, 12);
  chassis.drive_stop(hold);
  default_constants();
  Cascade.spinFor(fwd, -150, deg, false);
  chassis.drive_min_volt = 3;
  chassis.drive_little_settle_time = 0;
  Holder.spin(fwd, 13, volt);
  chassis.drive_dist(-12, -120, 5, 12);
  Cascade.spinFor(fwd, 10, deg, false);
  chassis.drive_dist(-2.5, -140);
  Holder.stop();
  Cascade.spinFor(fwd, 500, deg, false);
  chassis.turn_large_settle_time = 0;
  chassis.turn(165);
  chassis.drive_dist(-18, 60, 8.5, 12);
  chassis.drive_timeout = 300;
  chassis.drive_dist(-2);
  wait(50, msec);
  Cascade.setVelocity(50, pct);
  Cascade.spinFor(fwd, -50, deg, false);
  wait(100, msec);
  Holder.spin(fwd, -13, volt);

  wait(250, msec);
  default_constants();
  chassis.drive_kp = 1;
  chassis.drive_little_settle_time = 0;
  chassis.drive_dist(5, 0, 6, 12);
  Holder.stop();
  Cascade.spinFor(fwd, -450, deg, false);
  chassis.drive_dist(34.5, 0);
  chassis.turn(-82);
  Holder.spin(fwd, 12, volt);
  chassis.drive_timeout = 1400;
  chassis.drive_stop(coast);
  chassis.drive_dist(-33);
  chassis.drive_stop(hold);
  chassis.set_theta(-90);
  chassis.drive_timeout = 600;
  chassis.drive_min_volt = 8;
  chassis.drive_dist(5);
  chassis.drive_dist(-5.5);
  default_constants();
  chassis.drive_dist(16.5, -90);
  Cascade.spinFor(fwd, 220, deg, false);
  chassis.turn(0);
  chassis.drive_dist(-25, 0);
  Cascade.spinFor(fwd, -50, deg, false);
  Holder.spin(fwd, -12, volt);
  chassis.drive_dist(20, 0);
  chassis.turn(45);
  default_constants();
  Holder.spin(fwd, 12, volt);
  
  
  
  
  chassis.drive_stop(coast);
}
