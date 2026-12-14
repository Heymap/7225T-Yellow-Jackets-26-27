#include "vex.h"

using namespace vex;

// A global instance of competition
competition Competition;

//Define your global instances of motors and other devices here
Drive chassis(

//Left Motors:
motor_group(LTop, LBottom),

//Right Motors:
motor_group(RTop, RBottom),

//IMU Port
PORT1,

//DT Wheel Diameter
2.75,

//DT Gear Ratio
0.60,

//IMU Scale; Tracks the heading more accurate
//Spin CW, then input the heading below
363,

//Vertical Odom Pod Port
PORT16,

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
  default_constants();
  auton_menu();
}

void autonomous(void) {
  auton_started = true;
    switch(current_auton){
      case 0:
      Skills();
      //Five_Pin_Near_Forked();
      //Solo_Near_Forked();
        break;
      case 1:
      Solo_Near_Forked();
        break;
      case 2:
     
        break;
      case 3:
      //Right();
        break;
      case 4:
      //Right();
        break;
      case 5:
      //Right();
        break;
      case 6:
      //Right();
        break;
      case 7:
      turn_test();
      //drive_test();
      //odom_test_point();
      //cascade_test();
      //toggle_test();
        break;  
    }
}




int Matchloading_Macro() {

  bool prev_left_state = false;
  bool prev_down_state = false;
  int height_index = 0;
  const double stack_height[] = {100, 250, 400};
  const double stack_count = sizeof(stack_height) / sizeof(stack_height[0]);

  while (1) {

      if (Controller1.ButtonLeft.pressing() && !prev_left_state) {
        Holder.spin(fwd, 12, volt);
        waitUntil(Holder.efficiency() >= 20);
        Holder.stop();
        chassis.cascade_pos(stack_height[height_index]);

        if (height_index < stack_count - 1) height_index++;
      }

      else if (Controller1.ButtonDown.pressing() && !prev_down_state) {
        Holder.spin(reverse, 12, volt);
        wait(200, msec);
        Holder.stop();
        chassis.cascade_pos(0);
      }

      prev_left_state = Controller1.ButtonLeft.pressing();
      prev_down_state = Controller1.ButtonDown.pressing();
      wait(50, msec);
  }

    return 0;
}


bool wrist_toggle;
bool cascade_loading;
vex::color allianceColor = vex::red;
vex::color opponentColor = vex::blue;
//int current_color = ToggleSensor.color();


///YELLOW RESULTS IN NO MOVEMEBNT, BLUE RESULTS IN MOVEMENT///////////////////////////////
//////////////////////////////////////////////////////////////////////
////////////////////////////////////////////////////////
////////////////////////////////////////////////////////
int Toggle_Macro(){
  while(1){
     ToggleSensor.setLightPower(100, pct);
    while(Controller1.ButtonY.pressing() && ToggleSensor.isNearObject() == true){
      if(ToggleSensor.color() == vex::yellow)  chassis.toggle_pos(240); //Toggle.spinFor(fwd, 250, deg);
      else if(ToggleSensor.color() == vex::blue) chassis.toggle_pos(120); //Toggle.spinFor(fwd, 125, deg);
    }
    while(Controller1.ButtonB.pressing() && ToggleSensor.isNearObject() == true){
      if(ToggleSensor.color() == vex::yellow) chassis.toggle_pos(120); //Toggle.spinFor(fwd, 125, deg); 
      else if(ToggleSensor.color() == vex::blue) chassis.toggle_pos(240); //Toggle.spinFor(fwd, 250, deg); 
    }
    Toggle.stop(brake);
  }
  return 0;
}

void usercontrol(void) {
  task task1(Toggle_Macro);
  task task2(Matchloading_Macro);
  
  while (1) {

    if (Controller1.ButtonR1.pressing()) Holder.spin(fwd, 12, volt);
    else if (Controller1.ButtonR2.pressing()) Holder.spin(fwd, -12, volt);
    else Holder.stop(coast);

    if(Controller1.ButtonL1.pressing()) Cascade.spin(fwd, 12, volt);
    else if(Controller1.ButtonL2.pressing()) Cascade.spin(fwd, -6, volt);
    else Cascade.stop(hold);
   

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
