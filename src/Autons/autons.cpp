#include "vex.h"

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


void Left_Optimized(){
  //INITIAL CODE//
  
  //Runs the following code only if the IMU has finished calibrating
  while(IMU.isCalibrating() == true);
  //Sets the angle it is facing to 180
  //chassis.set_theta(180);
  chassis.set_theta(-135);
  //Resets the position of the lift rotation sensor
  Lift_Rot.resetPosition();
  //Sets the position of the lift rotation sensor to 0
  Lift_Rot.setPosition(0, deg);
  //Sets the motor speeds
  Cascade.setVelocity(100, velocityUnits::pct);

  //Sets the brake mode for the wrist motor

  //Releases the toggle mechanism
  Cascade.spinFor(fwd, -10, deg, false);
  //Spins the wrist outwards


  //Scoring the Preload Pin
  chassis.drive_little_settle_time = 100;
  //Backs off from the perimeter
  chassis.drive_dist(-10);
  //Spins the cascade mechanism to a specific position
  Cascade.spinFor(fwd, 50, deg, false);
  //Resets the PID constants
  default_constants();
  //Sets the drive timeout for the chassis
  chassis.drive_timeout = 1050;
  //Drives into the goal
  //chassis.drive_dist(-15, -105, 8, 12);
  //Resets the PID constants
  default_constants();
  //Reverse the holder motor, to drop the pin
  Holder.spin(fwd, -12, volt);
  //Waits a little bit, to ensure the pin is dropped
  wait(50, msec);

  //Rotates the wrist all the way up

  //Raises the cascade mechanism, to avoid the pin
  Cascade.spinFor(fwd, 50, deg, false);
  //chassis.drive_timeout = 450;
  //Drives away from the goal
  chassis.drive_dist(15, -45, 6, 12);
  //Resets the PID constants
  default_constants();
  //Sets the little settle time
  chassis.turn_little_settle_time = 10;
  //Turns to face the rear to the pin cup stack
  chassis.turn(-147.5);
  //Resets the PID constants
  default_constants();
  //Lowers the cascade mechanism, to prepare for the pin cup stack
  Cascade.spinFor(fwd, -100, deg, false);
  //Spins the holder motor to intake
  Holder.spin(fwd, 12, volt);
  chassis.drive_dist(-21.5);
  chassis.drive_timeout = 50;
  chassis.drive_dist(-0.5);
  default_constants();

  Cascade.spinFor(fwd, 500, deg, false);
  wait(150, msec);



  
  chassis.turn_kp = 0.15;
  chassis.turn_little_settle_time = 20;
  chassis.turn(-25);
  Holder.spin(fwd, 0, volt);
  chassis.drive_timeout = 910;
  chassis.drive_dist(-10);
  default_constants();

  chassis.drive_dist(-0.5);
  Cascade.spinFor(fwd, -150, deg);
  Holder.spin(fwd, -12, volt);
  wait(150, msec);
  Cascade.spinFor(fwd, 110, deg, false);
  wait(100, msec);


  chassis.drive_dist(8, 45);
  Cascade.spinFor(fwd, -500, deg, false);
  chassis.turn_little_settle_time = 10;
  chassis.turn_kp = 0.15;
  chassis.turn(-50);
  default_constants();
  chassis.drive_dist(-17.5);
  chassis.drive_dist(-0.5);
  Holder.spin(fwd, 12, volt);

  wait(50, msec);

  Cascade.spinFor(fwd, 1000, deg, false);
  default_constants();
  chassis.turn(64.75);
  chassis.drive_timeout = 1800;
  chassis.drive_max_volt = 2.3;
  chassis.drive_dist(-12.5);
  default_constants();
  Cascade.spinFor(fwd, -20, deg, false);

  Holder.spin(fwd, -12, volt);
  wait(50, msec);


  chassis.drive_little_settle_time = 0;
  chassis.drive_min_volt = 8;
  chassis.drive_dist(10, 45);
  chassis.turn_little_settle_time = 0;
  chassis.turn(90);
  Cascade.spinFor(fwd, -360, deg, false);
  Holder.spin(fwd, -12, volt);
  default_constants();
  chassis.drive_min_volt = 12;
  chassis.drive_max_volt = 13;
  chassis.drive_little_settle_time = 0;
  chassis.drive_timeout = 3000;
  chassis.drive_dist(-20); 
  default_constants();
  chassis.drive_little_settle_time = 100;
  chassis.drive_dist(-42, 0);

  chassis.drive_dist(20);
  chassis.drive_stop(coast);
}
void Left_Solo(){
  //INITIAL CODE//
  
  //Runs the following code only if the IMU has finished calibrating
  while(IMU.isCalibrating() == true);
  //Sets the angle it is facing to 180
  chassis.set_theta(180);
  //Resets the position of the lift rotation sensor
  Lift_Rot.resetPosition();
  //Sets the position of the lift rotation sensor to 0
  Lift_Rot.setPosition(0, deg);
  //Sets the motor speeds
  Cascade.setVelocity(100, velocityUnits::pct);


  //Releases the toggle mechanism
  Cascade.spinFor(fwd, -10, deg, false);


  //Scoring the Preload Pin
  chassis.drive_little_settle_time = 100;
  //Backs off from the perimeter
  chassis.drive_dist(-5);
  //Spins the cascade mechanism to a specific position
  Cascade.spinFor(fwd, 50, deg, false);
  //Resets the PID constants
  default_constants();
  //Sets the drive timeout for the chassis
  chassis.drive_timeout = 1050;
  //Drives into the goal
  chassis.drive_dist(-15, -105, 8, 12);
  //Resets the PID constants
  default_constants();
  //Reverse the holder motor, to drop the pin
  Holder.spin(fwd, -12, volt);
  //Waits a little bit, to ensure the pin is dropped
  wait(50, msec);

  //Raises the cascade mechanism, to avoid the pin
  Cascade.spinFor(fwd, 50, deg, false);
  chassis.drive_timeout = 450;
  //Drives away from the goal
  chassis.drive_dist(8, -60, 12, 6);
  //Resets the PID constants
  default_constants();
  //Sets the little settle time
  chassis.turn_little_settle_time = 10;
  //Turns to face the rear to the pin cup stack
  chassis.turn(-148);
  //Resets the PID constants
  default_constants();
  //Lowers the cascade mechanism, to prepare for the pin cup stack
  Cascade.spinFor(fwd, -100, deg, false);
  //Spins the holder motor to intake
  Holder.spin(fwd, 12, volt);
  chassis.drive_dist(-21.5);
  chassis.drive_timeout = 50;
  chassis.drive_dist(-0.5);
  default_constants();

  Cascade.spinFor(fwd, 500, deg, false);
  wait(150, msec);


  chassis.turn_kp = 0.15;
  chassis.turn_little_settle_time = 20;
  chassis.turn(-25);
  Holder.spin(fwd, 0, volt);
  chassis.drive_timeout = 910;
  chassis.drive_dist(-10);
  default_constants();
  chassis.drive_dist(-0.5);
  Cascade.spinFor(fwd, -150, deg);
  Holder.spin(fwd, -12, volt);
  wait(150, msec);

  Cascade.spinFor(fwd, 110, deg, false);
  wait(100, msec);


  chassis.drive_dist(8, 45);
  Cascade.spinFor(fwd, -500, deg, false);
  chassis.turn_little_settle_time = 10;
  chassis.turn_kp = 0.15;
  chassis.turn(-50);
  default_constants();
  chassis.drive_dist(-17.5);
  chassis.drive_dist(-0.5);
  Holder.spin(fwd, 12, volt);

  wait(50, msec);

  Cascade.spinFor(fwd, 1000, deg, false);
  default_constants();
  chassis.turn(64.75);
  chassis.drive_timeout = 1800;
  chassis.drive_max_volt = 2.3;
  chassis.drive_dist(-12.5);
  default_constants();
  Cascade.spinFor(fwd, -20, deg, false);

  Holder.spin(fwd, -12, volt);
  wait(50, msec);


  
  chassis.drive_little_settle_time = 0;
  chassis.drive_min_volt = 8;
  chassis.drive_dist(10, 45);
  chassis.turn_little_settle_time = 0;
  chassis.turn(90);
  Cascade.spinFor(fwd, -360, deg, false);
  Holder.spin(fwd, -12, volt);
  default_constants();
  chassis.drive_min_volt = 12;
  chassis.drive_max_volt = 13;
  chassis.drive_little_settle_time = 0;
  chassis.drive_timeout = 3000;
  chassis.drive_dist(-20); 
  default_constants();
  chassis.drive_little_settle_time = 100;
  chassis.drive_dist(-42, 0);
  Holder.spin(fwd, -12, volt);

  chassis.drive_dist(20);
  chassis.drive_stop(coast);
}
void Skills(){
  //INITIAL CODE//
  
  //Runs the following code only if the IMU has finished calibrating
  while(IMU.isCalibrating() == true);
  //Sets the angle it is facing to 180
  chassis.set_theta(180);
  //Resets the position of the lift rotation sensor
  Lift_Rot.resetPosition();
  //Sets the position of the lift rotation sensor to 0
  Lift_Rot.setPosition(0, deg);
  //Sets the motor speeds
  Cascade.setVelocity(100, velocityUnits::pct);

  //Releases the toggle mechanism
  Cascade.spinFor(fwd, -10, deg, false);


  //Scoring the Preload Pin
  chassis.drive_little_settle_time = 100;
  //Backs off from the perimeter
  chassis.drive_dist(-5);
  //Spins the cascade mechanism to a specific position
  Cascade.spinFor(fwd, 50, deg, false);
  //Resets the PID constants
  default_constants();
  //Sets the drive timeout for the chassis
  chassis.drive_timeout = 1050;
  //Drives into the goal
  chassis.drive_dist(-15, -105, 8, 12);
  //Resets the PID constants
  default_constants();
  //Reverse the holder motor, to drop the pin
  Holder.spin(fwd, -12, volt);
  //Waits a little bit, to ensure the pin is dropped
  wait(50, msec);


  //Raises the cascade mechanism, to avoid the pin
  Cascade.spinFor(fwd, 50, deg, false);
  chassis.drive_timeout = 450;
  //Drives away from the goal
  chassis.drive_dist(8, -60, 12, 6);
  //Resets the PID constants
  default_constants();
  //Sets the little settle time
  chassis.turn_little_settle_time = 10;
  //Turns to face the rear to the pin cup stack
  chassis.turn(-147.5);
  //Resets the PID constants
  default_constants();
  //Lowers the cascade mechanism, to prepare for the pin cup stack
  Cascade.spinFor(fwd, -100, deg, false);
  //Spins the holder motor to intake
  Holder.spin(fwd, 12, volt);
  chassis.drive_dist(-21.5);
  chassis.drive_timeout = 50;
  chassis.drive_dist(-0.5);

  Cascade.spinFor(fwd, 500, deg, false);
  wait(150, msec);


  chassis.turn_kp = 0.15;
  chassis.turn_little_settle_time = 20;
  chassis.turn(-25);
  Holder.spin(fwd, 0, volt);
  chassis.drive_timeout = 910;
  chassis.drive_dist(-10);
  default_constants();
  
  chassis.drive_dist(-0.5);
  Cascade.spinFor(fwd, -150, deg);
  Holder.spin(fwd, -12, volt);
  wait(150, msec);

  Cascade.spinFor(fwd, 110, deg, false);
  wait(100, msec);


  chassis.drive_dist(8, 45);
  Cascade.spinFor(fwd, -500, deg, false);
  chassis.turn_little_settle_time = 10;
  chassis.turn_kp = 0.15;
  chassis.turn(-50);
  default_constants();
  chassis.drive_dist(-17.5);
  chassis.drive_dist(-0.5);
  Holder.spin(fwd, 12, volt);

  wait(50, msec);

  Cascade.spinFor(fwd, 1000, deg, false);
  default_constants();
  chassis.turn(64.75);
  chassis.drive_timeout = 1800;
  chassis.drive_max_volt = 2.3;
  chassis.drive_dist(-12.5);
  default_constants();
  Cascade.spinFor(fwd, -20, deg, false);

  Holder.spin(fwd, -12, volt);
  wait(50, msec);



  chassis.drive_little_settle_time = 0;
  chassis.drive_min_volt = 8;
  chassis.drive_dist(10, 45);
  chassis.turn_little_settle_time = 0;
  chassis.turn(90);
  Cascade.spinFor(fwd, -360, deg, false);
  Holder.spin(fwd, -12, volt);
  default_constants();
  chassis.drive_min_volt = 12;
  chassis.drive_max_volt = 13;
  chassis.drive_little_settle_time = 0;
  chassis.drive_timeout = 3000;
  chassis.drive_dist(-20); 
  chassis.turn(180);
  default_constants();
  chassis.drive_little_settle_time = 100;
  chassis.drive_dist(-42, 0);

  chassis.drive_dist(20);
  chassis.drive_stop(coast);
}

void Right(){
  //Initial Code
  while(IMU.isCalibrating() == true);
  chassis.set_theta(180);
 
  Cascade.setVelocity(100, velocityUnits::pct);

  Cascade.spinFor(fwd, 10, deg, false);

  chassis.drive_dist(-5);
  Cascade.spinFor(fwd, -125, deg, false);
  chassis.drive_timeout = 750;
  chassis.drive_dist(10);
  default_constants();
  chassis.drive_dist(-2);
  chassis.drive_timeout = 1300;
  chassis.drive_dist(-13, 117, 5, 12);
  default_constants();
  Holder.spin(fwd, -12, volt);
  wait(500, msec);

  Cascade.spinFor(fwd, -50, deg, false);
  chassis.drive_dist(10, 110, 12, 6);
  chassis.turn(150);
  Cascade.spinFor(fwd, 155, deg, false);
  Holder.spin(fwd, 12, volt);
  chassis.drive_dist(-24.5, 152, 8, 4);
  chassis.drive_dist(-0.5);

  wait(700, msec);

  Cascade.spinFor(fwd, -450, deg);
  waitUntil(Cascade.isDone());
  Holder.spin(fwd, 0, volt);
  chassis.drive_dist(7, 105);
  chassis.turn(45);
  chassis.drive_timeout = 950;
  chassis.drive_dist(-8);
  chassis.drive_dist(-0.5);
  Cascade.spinFor(fwd, 250, deg, false);

  Holder.spin(fwd, -12, volt);
  wait(500, msec);

  Cascade.spinFor(fwd, -500, deg);
  chassis.drive_dist(10, 90, 4, 12);
  Cascade.spinFor(fwd, 400, deg, false);
  chassis.drive_dist(23, 180, 8, 12);
  default_constants();
  chassis.drive_timeout = 750;
  chassis.drive_dist(8);
  chassis.drive_dist(-5);
  chassis.drive_stop(brake);
}
void Left(){
  //INITIAL CODE//
  
  //Runs the following code only if the IMU has finished calibrating
  while(IMU.isCalibrating() == true);
  //Sets the angle it is facing to 180
  chassis.set_theta(180);
  //Sets the motor speeds
  Cascade.setVelocity(100, velocityUnits::pct);

  //Releases the toggle mechanism
  Cascade.spinFor(fwd, -10, deg, false);


  //Scoring the Preload Pin
  chassis.drive_little_settle_time = 100;
  //Backs off from the perimeter
  chassis.drive_dist(-5);
  //Spins the cascade mechanism to a specific position
  Cascade.spinFor(fwd, 50, deg, false);
  //Resets the PID constants
  default_constants();
  //Sets the drive timeout for the chassis
  chassis.drive_timeout = 1100;
  //Drives into the goal
  chassis.drive_dist(-15, -105, 8, 12);
  //Resets the PID constants
  default_constants();
  //Reverse the holder motor, to drop the pin
  Holder.spin(fwd, -12, volt);
  //Waits a little bit, to ensure the pin is dropped
  wait(50, msec);


  //Raises the cascade mechanism, to avoid the pin
  Cascade.spinFor(fwd, 50, deg, false);
  chassis.drive_timeout = 480;
  //Drives away from the goal
  chassis.drive_dist(8, -60, 12, 6);
  //Resets the PID constants
  default_constants();
  //Sets the little settle time
  chassis.turn_little_settle_time = 10;
  //Turns to face the rear to the pin cup stack
  chassis.turn(-145);
  //Resets the PID constants
  default_constants();
  //Lowers the cascade mechanism, to prepare for the pin cup stack
  Cascade.spinFor(fwd, -100, deg, false);
  //Spins the holder motor to intake
  Holder.spin(fwd, 12, volt);
  chassis.drive_dist(-21.5);
  chassis.drive_timeout = 50;
  chassis.drive_dist(-0.5);
  default_constants();

  Cascade.spinFor(fwd, 500, deg, false);
  wait(150, msec);



  
  chassis.turn_kp = 0.15;
  chassis.turn_little_settle_time = 20;
  chassis.turn(-25);
  Holder.spin(fwd, 0, volt);
  chassis.drive_timeout = 910;
  chassis.drive_dist(-10);
  default_constants();

  chassis.drive_dist(-0.5);
  Cascade.spinFor(fwd, -150, deg);
  Holder.spin(fwd, -12, volt);

  Cascade.spinFor(fwd, 110, deg, false);
  wait(100, msec);
  

  chassis.drive_dist(15, 45);
  chassis.drive_dist(-20);
  chassis.turn(180);
  chassis.drive_dist(21);
  chassis.drive_dist(-5);
  chassis.drive_timeout = 800;
  chassis.drive_dist(8);
  chassis.drive_dist(-15);
  chassis.drive_stop(coast);
}