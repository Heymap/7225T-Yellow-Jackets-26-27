#include "vex.h"

using namespace vex;
using signature = vision::signature;
using code = vision::code;

// A global instance of brain used for printing to the V5 Brain screen
brain  Brain;

// VEXcode device constructors
controller Controller1 = controller(primary);
//DT Motors
motor LTop = motor(PORT20, ratio6_1, false);
motor LBottom = motor(PORT19, ratio6_1, true);
motor RTop = motor(PORT10, ratio6_1, true);
motor RBottom = motor(PORT9, ratio6_1, false); 

//Sensors
inertial IMU = inertial(PORT1);
rotation Odom = rotation(PORT16, false);
rotation Lift_Rot = rotation(PORT6, false);
rotation Toggle_Rot = rotation(PORT11, false);
optical ToggleSensor = optical(PORT12);

//Lift Mech Motors
motor Left_Lift = motor(PORT4, ratio18_1, true);
motor Left_Lift_Half = motor(PORT5, ratio18_1, true);
motor Right_Lift = motor(PORT14, ratio36_1, false);
motor Right_Lift_Half = motor(PORT15, ratio18_1, false);
motor_group Cascade = motor_group(Left_Lift, Left_Lift_Half, Right_Lift, Right_Lift_Half);

//Other Mechanisms
motor Toggle = motor(PORT17, ratio18_1, false);
motor Holder = motor(PORT7, ratio18_1, false);
 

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