#include "vex.h"

using namespace vex;
using signature = vision::signature;
using code = vision::code;

// A global instance of brain used for printing to the V5 Brain screen
brain  Brain;

// VEXcode device constructors
controller Controller1 = controller(primary);
motor FL = motor(PORT15, ratio6_1, true);
motor BL = motor(PORT11, ratio6_1, true);
motor FR = motor(PORT16, ratio6_1, false);
motor BR = motor(PORT20, ratio6_1, false);
inertial IMU = inertial(PORT19);
rotation Odom = rotation(PORT13, false);
motor Left_Lift = motor(PORT4, ratio36_1, true);
motor Right_Lift = motor(PORT7, ratio36_1, false);
motor MR = motor(PORT5, ratio18_1, true);
motor ML = motor(PORT2, ratio18_1, false);

// VEXcode generated functions
// define variable for remote controller enable/disable
bool RemoteControlCodeEnabled = true;

/**
 * Used to initialize code/tasks/devices added using tools in VEXcode Pro.
 * 
 * This should be called at the start of your int main function.
 */
void vexcodeInit( void ) {
  // nothing to initialize
}