#include "vex.h"

/**
 * Setter method for tracker center distances.
 * The forward tracker center distance is the horizontal distance from the 
 * center of the robot to the center of the wheel the sensor is measuring.
 * The sideways tracker center distance is the vertical distance from the 
 * center of the robot to the center of the sideways wheel being measured.
 * If there's really no sideways wheel we set the center distance to 0 and
 * pretend the wheel never spins, which is equivalent to a no-drift robot.
 * 
 * @param ForwardTracker_center_distance A horizontal distance to the wheel center in inches.
 * @param SidewaysTracker_center_distance A vertical distance to the wheel center in inches.
 */

void Odom::set_physical_distances(float ForwardTracker_center_distance, float SidewaysTracker_center_distance){
  this->ForwardTracker_center_distance = ForwardTracker_center_distance;
  this->SidewaysTracker_center_distance = SidewaysTracker_center_distance;
}

/**
 * Resets the position, including tracking wheels.
 * Position is field-centric, and orientation is such that 0 degrees
 * is in the positive Y direction. Orientation can be provided with 
 * some flexibility, including less than 0 and greater than 360.
 * 
 * @param X_position Field-centric x position of the robot.
 * @param Y_position Field-centric y position of the robot.
 * @param orientation_deg Field-centered, clockwise-positive, orientation.
 * @param ForwardTracker_position Current position of the sensor in inches.
 * @param side_tracking_pos Current position of the sensor in inches.
 */

void Odom::set_position(float X_position, float Y_position, float orientation_deg, float fwd_tracking_pos, float side_tracking_pos){
  this->fwd_tracking_pos = fwd_tracking_pos;
  this->side_tracking_pos = side_tracking_pos;
  this->X_position = X_position;
  this->Y_position = Y_position;
  this->orientation_deg = orientation_deg;
}

/**
 * Does the odometry math to update position
 * Uses the Pilons arc method outline here: https://wiki.purduesigbots.com/software/odometry
 * All the deltas are done by getting member variables and comparing them to 
 * the input. Ultimately this all works to update the public member variable
 * X_position. This function needs to be run at 200Hz or so for best results.
 * 
 * @param fwd_tracking_pos Current position of the sensor in inches.
 * @param side_tracking_pos Current position of the sensor in inches.
 * @param orientation_deg Field-centered, clockwise-positive, orientation.
 */

void Odom::update_position(float fwd_tracking_pos, float side_tracking_pos, float orientation_deg){

  // this-> always refers to the old version of the variable, so subtracting this->x from x gives delta x.
  float delta_fwd = fwd_tracking_pos - this->fwd_tracking_pos;
  float delta_side = side_tracking_pos - this->side_tracking_pos;

  this->fwd_tracking_pos = fwd_tracking_pos;
  this->side_tracking_pos = side_tracking_pos;
  //float orientation_rad = to_rad(orientation_deg);
  float prev_orientation_rad = to_rad(this->orientation_deg);
  float dtheta = to_rad(from_neg_180_to_180(orientation_deg - this->orientation_deg));
  this->orientation_deg=orientation_deg;

  float local_dx;
  float local_dy;

  if (fabs(dtheta) < imu_tolerance) { local_dx = delta_side; local_dy = delta_fwd; }
  else {
    float sine_term = 2 * sin(dtheta / 2);
    local_dx = sine_term * ((delta_side/dtheta) + SidewaysTracker_center_distance); 
    local_dy = sine_term * ((delta_fwd/dtheta) + ForwardTracker_center_distance);
  }

  float local_polar_angle;
  float local_polar_length;

  if (local_dx == 0 && local_dy == 0){ local_polar_angle = 0; local_polar_length = 0; } 
  else {
    local_polar_angle = atan2(local_dy, local_dx); 
    local_polar_length = sqrt(pow(local_dx, 2) + pow(local_dy, 2)); 
  }

  float global_polar_angle = local_polar_angle - prev_orientation_rad - (dtheta/2);

  float dx_position = local_polar_length*cos(global_polar_angle); 
  float dy_position = local_polar_length*sin(global_polar_angle);

  X_position+=dx_position;
  Y_position+=dy_position;
}