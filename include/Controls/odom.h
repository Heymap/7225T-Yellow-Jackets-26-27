#pragma once
class Odom
{
private:
  float ForwardTracker_center_distance;
  float SidewaysTracker_center_distance;
  
public:
  float imu_tolerance = 0.05;
  float X_position;
  float Y_position;
  float fwd_tracking_pos;
  float side_tracking_pos;
  float orientation_deg;
  void set_position(float X_position, float Y_position, float orientation_deg, float fwd_tracking_pos, float side_tracking_pos);
  void update_position(float fwd_tracking_pos, float side_tracking_pos, float orientation_deg);
  void set_physical_distances(float ForwardTracker_center_distance, float SidewaysTracker_center_distance);
};