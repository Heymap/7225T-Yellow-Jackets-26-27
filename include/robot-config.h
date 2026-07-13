using namespace vex;

extern brain Brain;

// VEXcode devices
extern controller Controller1;
extern motor FL;
extern motor BL;
extern motor FR;
extern motor BR;
extern inertial IMU;
extern rotation Odom;
extern motor Left_Lift;
extern motor Right_Lift;
extern motor MR;
extern motor ML;

/**
 * Used to initialize code/tasks/devices added using tools in VEXcode Pro.
 * 
 * This should be called at the start of your int main function.
 */
void  vexcodeInit( void );