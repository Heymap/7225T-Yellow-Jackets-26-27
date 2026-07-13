#include "vex.h"


void QR_Left(){
  while(IMU.isCalibrating() == true);
  chassis.drive_dist(15);
}

void Left(){
  while(IMU.isCalibrating() == true);
  FL.spinFor(fwd, 100, degrees);
}