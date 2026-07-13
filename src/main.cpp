#include "vex.h"

// ---- START VEXCODE CONFIGURED DEVICES ----
// Robot Configuration:
// [Name]               [Type]        [Port(s)]
// Controller1          controller                    
// FL                   motor         15              
// BL                   motor         11              
// FR                   motor         16              
// BR                   motor         20              
// IMU                  inertial      19              
// Odom                 rotation      13              
// Left_Lift            motor         4               
// Right_Lift           motor         7               
// MR                   motor         5               
// ML                   motor         2               
// ---- END VEXCODE CONFIGURED DEVICES ----

using namespace vex;

// A global instance of competition
competition Competition;

// define your global instances of motors and other devices here
Drive chassis(

//Left Motors:
motor_group(FL,ML, BL),

//Right Motors:
motor_group(FR,MR, BR),

//IMU Port
PORT15,

//DT Wheel Diameter
3.25,

//DT Gear Ratio
0.75,

//IMU Scale; Tracks the heading more accurate
//Spin CW, then input the heading below
360,

//Vertical Odom Pod Port
PORT2,

//Vert. Odom Wheel Diameter
2.75,

//Vert.'s Horizontal Offset 
0
);

//Used to determine which autonomous routine to run
//extern int current_auton;
int current_auton = 0;

//Used to initialize and terminate the autonomous selector
//extern bool auton_started;
bool auton_started = false;

//Declares the autonomous selector screen task
extern int auton_menu();

void pre_auton(void) {
  // Initializing Robot Configuration. DO NOT REMOVE!
  vexcodeInit();
  while(IMU.isCalibrating() == true);
  default_constants();
  auton_menu();
}

void autonomous(void) {
  auton_started = true;
    switch(current_auton){
      case 0:

        turn_test();
        //drive_test();
        break;
      case 1:
        
        break;
    }
}


void usercontrol(void) {
  // User control code here, inside the loop
  while (1) {

    if(Controller1.ButtonL1.pressing()) Left_Lift.spin(fwd, 12, volt), Right_Lift.spin(fwd, 11.5, volt);
    else if(Controller1.ButtonL2.pressing()) Left_Lift.spin(fwd, -8, volt), Right_Lift.spin(fwd, -8.5, volt);
    else Left_Lift.stop(hold), Right_Lift.stop(hold);
    chassis.turn_importance = 1.25;
    chassis.arcade_split();
    wait(20, msec); // Sleep the task for a short amount of time to
                    // prevent wasted resources.
  }
}


int main() {
  // Set up callbacks for autonomous and driver control periods.
  Competition.autonomous(autonomous);
  Competition.drivercontrol(usercontrol);

  // Run the pre-autonomous function.
  pre_auton();

  // Prevent main from exiting with an infinite loop.
  while (true) {
    wait(100, msec);
  }
}
