using namespace vex;

extern brain Brain;

// VEXcode devices
extern controller Controller1;
//DT Motors
extern motor LTop;
extern motor LBottom;
extern motor RTop;
extern motor RBottom;

//Sensors
extern inertial IMU;
extern rotation Odom;
extern rotation Lift_Rot;
extern rotation Toggle_Rot;
extern optical ToggleSensor;

//Lift Mech Motors
extern motor Left_Lift;
extern motor Left_Lift_Half;
extern motor Right_Lift;
extern motor Right_Lift_Half;
extern motor_group Cascade;

//Other Mechanisms
extern motor Toggle;
extern motor Holder;


/**
 * Used to initialize code/tasks/devices added using tools in VEXcode Pro.
 * 
 * This should be called at the start of your int main function.
 */
void  vexcodeInit( void );