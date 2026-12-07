#include "vex.h"

Drive::Drive(motor_group DriveL, motor_group DriveR, int imu_port, float wheel_diameter, float wheel_ratio, 
             float imu_scale, int ForwardTracker_port, float Vert_Tracker_Diameter, float Vert_Tracker_Offset) :
  wheel_diameter(wheel_diameter),
  wheel_ratio(wheel_ratio),
  imu_scale(imu_scale),
  in_to_deg(wheel_ratio / 360 * M_PI * wheel_diameter),
  Vert_Tracker_Offset(Vert_Tracker_Offset),
  Vert_Tracker_Diameter(Vert_Tracker_Diameter),
  Vert_Tracker_in_to_deg(M_PI*Vert_Tracker_Diameter/360),
  DriveL(DriveL),
  DriveR(DriveR),
  Gyro(inertial(imu_port)),
  Rot_Vert_Tracker(ForwardTracker_port)
  {};


void Drive::drive_with_volt(float leftvolt, float rightvolt){
  DriveL.spin(fwd, leftvolt, volt);
  DriveR.spin(fwd, rightvolt, volt);
}

void Drive::drive_stop(vex::brakeType mode){
  DriveL.stop(mode);
  DriveR.stop(mode);
}

float Drive::get_absolute_theta(){
  return(from_0_to_360(Gyro.rotation(deg) * 360 / imu_scale));
}

float Drive::get_left_pos_in(){
  return(DriveL.position(deg)*in_to_deg);
  
}

float Drive::get_right_pos_in(){
  return(DriveR.position(deg)*in_to_deg);
}

void Drive::set_turn_constants(float turn_max_volt, float turn_kp, float turn_ki, float turn_kd, float turn_starti){
  this->turn_max_volt = turn_max_volt;
  this->turn_kp = turn_kp;
  this->turn_ki = turn_ki;
  this->turn_kd = turn_kd;
  this->turn_starti = turn_starti;  
}

void Drive::set_drive_constants(float drive_max_volt, float drive_kp, float drive_ki, float drive_kd, float drive_starti){
  this->drive_max_volt = drive_max_volt;
  this->drive_kp = drive_kp;
  this->drive_ki = drive_ki;
  this->drive_kd = drive_kd;
  this->drive_starti = drive_starti;
}

void Drive::set_theta_constants(float theta_max_volt, float theta_kp, float theta_ki, float theta_kd, float theta_starti){
  this->theta_max_volt = theta_max_volt;
  this->theta_kp = theta_kp;
  this->theta_ki = theta_ki;
  this->theta_kd = theta_kd;
  this->theta_starti = theta_starti;
}

void Drive::set_cascade_constants(float cascade_kp, float cascade_ki, float cascade_kd, float cascade_starti, float cascade_settle_error){
  this->cascade_kp = cascade_kp;
  this->cascade_ki = cascade_ki;
  this->cascade_kd = cascade_kd;
  this->cascade_starti = cascade_starti;
  this->cascade_settle_error = cascade_settle_error;
}

void Drive::set_toggle_constants(float toggle_kp, float toggle_ki, float toggle_kd, float toggle_starti, float toggle_settle_error){
  this->toggle_kp = toggle_kp;
  this->toggle_ki = toggle_ki;
  this->toggle_kd = toggle_kd;
  this->toggle_starti = toggle_starti;
  this->toggle_settle_error = toggle_settle_error;
}

void Drive::set_turn_exit_conditions(float turn_little_settle_error, float turn_little_settle_time, float turn_large_settle_error, float turn_large_settle_time, float turn_timeout){
  this->turn_little_settle_error = turn_little_settle_error;
  this->turn_little_settle_time = turn_little_settle_time;
  this->turn_large_settle_error = turn_large_settle_error;
  this->turn_large_settle_time = turn_large_settle_time;
  this->turn_timeout = turn_timeout;
}

void Drive::set_drive_exit_conditions(float drive_little_settle_error, float drive_little_settle_time, float drive_large_settle_error, float drive_large_settle_time, float drive_timeout){
  this->drive_little_settle_error = drive_little_settle_error;
  this->drive_little_settle_time = drive_little_settle_time;
  this->drive_large_settle_error = drive_large_settle_error;
  this->drive_large_settle_time = drive_large_settle_time;
  this->drive_timeout = drive_timeout;
}


void Drive::turn(float theta){
  turn(theta, turn_max_volt, turn_little_settle_error, turn_little_settle_time, turn_large_settle_error, turn_large_settle_time, turn_timeout, turn_kp, turn_ki, turn_kd, turn_starti);
}

void Drive::turn(float theta, float turn_max_volt){
  turn(theta, turn_max_volt, turn_little_settle_error, turn_little_settle_time, turn_large_settle_error, turn_large_settle_time, turn_timeout, turn_kp, turn_ki, turn_kd, turn_starti);
}

void Drive::turn(float theta, float turn_max_volt, float turn_little_settle_error, float turn_little_settle_time, float turn_large_settle_error, float turn_large_settle_time, float turn_timeout, float turn_kp, float turn_ki, float turn_kd, float turn_starti){
  PID turnPID(from_neg_180_to_180(theta - get_absolute_theta()), turn_kp, turn_ki, turn_kd, turn_starti, turn_little_settle_error, turn_little_settle_time, turn_large_settle_error, turn_large_settle_time, turn_timeout);
  while( !turnPID.is_settled() ){
    double error = from_neg_180_to_180(theta - get_absolute_theta());
    double output = turnPID.compute(error);
    output = clamp(output, -turn_max_volt, turn_max_volt);
    drive_with_volt(output, -output);
    wait(5, msec);
  }
  drive_with_volt(0, 0);
}


void Drive::drive_dist(float distance){
  drive_dist(distance, get_absolute_theta(), drive_max_volt, theta_max_volt, drive_little_settle_error, drive_little_settle_time, drive_large_settle_error, drive_large_settle_time, drive_timeout, drive_kp, drive_ki, drive_kd, drive_starti, theta_kp, theta_ki, theta_kd, theta_starti);
}
void Drive::drive_dist(float distance, float theta){
  drive_dist(distance, theta, drive_max_volt, theta_max_volt, drive_little_settle_error, drive_little_settle_time, drive_large_settle_error, drive_large_settle_time, drive_timeout, drive_kp, drive_ki, drive_kd, drive_starti, theta_kp, theta_ki, theta_kd, theta_starti);
}
void Drive::drive_dist(float distance, float theta, float drive_max_volt, float theta_max_volt){
  drive_dist(distance, theta, drive_max_volt, theta_max_volt, drive_little_settle_error, drive_little_settle_time, drive_large_settle_error, drive_large_settle_time, drive_timeout, drive_kp, drive_ki, drive_kd, drive_starti, theta_kp, theta_ki, theta_kd, theta_starti);
}

void Drive::drive_dist(float distance, float theta, float drive_max_volt, float theta_max_volt, float drive_little_settle_error, float drive_little_settle_time, float drive_large_settle_error, float drive_large_settle_time, float drive_timeout, 
                       float drive_kp, float drive_ki, float drive_kd, float drive_starti, float theta_kp, float theta_ki, float theta_kd, float theta_starti){
  
  PID drivePID(distance, drive_kp, drive_ki, drive_kd, drive_starti, drive_little_settle_error, drive_little_settle_time, drive_large_settle_error, drive_large_settle_time, drive_timeout);
  PID thetaPID(from_neg_180_to_180(theta - get_absolute_theta()),  theta_kp, theta_ki, theta_kd, theta_starti);
  float start_avg_pos = (get_left_pos_in() + get_right_pos_in()) / 2;
  float avg_pos = start_avg_pos;
  while(!drivePID.is_settled()){
    avg_pos = (get_left_pos_in() + get_right_pos_in()) / 2;

    float drive_error = distance + start_avg_pos - avg_pos;
    float drive_output = drivePID.compute(drive_error);

    float theta_error = from_neg_180_to_180(theta - get_absolute_theta());
    float theta_output = thetaPID.compute(theta_error);

    drive_output = clamp(drive_output, -drive_max_volt, drive_max_volt);
    theta_output = clamp(theta_output, -theta_max_volt, theta_max_volt);
      drive_with_volt(drive_output + theta_output, drive_output - theta_output);
      wait(5, msec);
  }
  drive_with_volt(0, 0);
}

void Drive::cascade_pos(float position){
  cascade_pos(position, cascade_kp, cascade_ki, cascade_kd, cascade_starti, cascade_settle_error);
}

void Drive::cascade_pos(float position, float cascade_kp, float cascade_ki, float cascade_kd, float cascade_starti, float cascade_settle_error){
  PID cascadePID(position, cascade_kp, cascade_ki, cascade_kd, cascade_starti);
  while(1){
    float error = position - Lift_Rot.position(deg);
    if(fabs(error) < cascade_settle_error) break;
    float output = cascadePID.compute(error);
    output = clamp(output, -cascade_max_volt, cascade_max_volt);
    Cascade.spin(fwd, output, volt);
    wait(10, msec);
  }
  Cascade.stop(hold);
}



void Drive::toggle_pos(float target){
  toggle_pos(target, toggle_kp, toggle_ki, toggle_kd, toggle_starti, toggle_settle_error);
}


void Drive::toggle_pos(float target, float toggle_kp, float toggle_ki, float toggle_kd, float toggle_starti, float toggle_settle_error){
    target = target + Toggle_Rot.position(deg);
    PID togglePID(target, toggle_kp, toggle_ki, toggle_kd, toggle_starti);

    while(1){
        float error = target - Toggle_Rot.position(deg);
        if (fabs(error) < toggle_settle_error) break;
        float output = togglePID.compute(error);
        output = clamp(output, -12, 12);
        Toggle.spin(fwd, output, volt);
        wait(10, msec);
    }
    Toggle.stop(hold);
}



/**
 * Background task for updating the odometry.
 */

void Drive::position_track(){
  while(1){
    odom.update_position(get_ForwardTracker_position(), get_SidewaysTracker_position(), get_absolute_theta());
    task::sleep(5);
  }
}

/**
 * Resets the robot's theta.
 * For example, at the beginning of auton, if your robot starts at
 * 45 degrees, so set_theta(45) and the robot will know which way 
 * it's facing.
 * 
 * @param orientation_deg Desired theta in degrees.
 */

void Drive::set_theta(float orientation_deg){
  Gyro.setRotation(orientation_deg*imu_scale/360.0, deg);
}

float Drive::get_ForwardTracker_position(){
return(Rot_Vert_Tracker.position(deg)*Vert_Tracker_in_to_deg);
}

float Drive::get_SidewaysTracker_position(){
return(0);
}

/**
 * Resets the robot's coordinates and theta.
 * This is for odom-using robots to specify where the bot is at the beginning
 * of the match.
 * 
 * @param X_position Robot's x in inches.
 * @param Y_position Robot's y in inches.
 * @param orientation_deg Desired theta in degrees.
 */

void Drive::set_coordinates(float X_position, float Y_position, float orientation_deg){
  odom.set_position(X_position, Y_position, orientation_deg, get_ForwardTracker_position(), get_SidewaysTracker_position());
  set_theta(orientation_deg);
  odom_task = task(position_track_task);
}

/**
 * Gets the robot's x.
 * 
 * @return The robot's x position in inches.
 */

float Drive::get_X_position(){
  return(odom.X_position);
}

/**
 * Gets the robot's y.
 * 
 * @return The robot's y position in inches.
 */

float Drive::get_Y_position(){
  return(odom.Y_position);
  Odom.setPosition(90, deg);
}

/**
 * Drives to a specified point on the field.
 * Uses the double-PID method, with one for driving and one for theta correction.
 * The drive error is the euclidean distance to the desired point, and the theta error
 * is the turn correction from the current theta to the desired point. Uses optimizations
 * like driving backwards whenever possible and scaling the drive output with the cosine
 * of the angle to the point.
 * 
 * @param X_position Desired x position in inches.
 * @param Y_position Desired y position in inches.
 */

void Drive::drive_to_point(float X_position, float Y_position){
  drive_to_point(X_position, Y_position, drive_min_volt, drive_max_volt, theta_max_volt, drive_little_settle_error, drive_little_settle_time, drive_large_settle_error, drive_large_settle_time, drive_timeout, drive_kp, drive_ki, drive_kd, drive_starti, theta_kp, theta_ki, theta_kd, theta_starti);
}

void Drive::drive_to_point(float X_position, float Y_position, float drive_min_volt, float drive_max_volt, float theta_max_volt, float drive_little_settle_error, float drive_little_settle_time, float drive_large_settle_error, float drive_large_settle_time, float drive_timeout, float drive_kp, float drive_ki, float drive_kd, float drive_starti, float theta_kp, float theta_ki, float theta_kd, float theta_starti){
  PID drivePID(hypot(X_position-get_X_position(),Y_position-get_Y_position()), drive_kp, drive_ki, drive_kd, drive_starti, drive_little_settle_error, drive_little_settle_time, drive_large_settle_error, drive_large_settle_time, drive_timeout);
  float start_angle_deg = to_deg(atan2(X_position-get_X_position(),Y_position-get_Y_position()));
  PID thetaPID(start_angle_deg-get_absolute_theta(), theta_kp, theta_ki, theta_kd, theta_starti);
  bool line_settled = false;
  bool prev_line_settled = is_line_settled(X_position, Y_position, start_angle_deg, get_X_position(), get_Y_position());
  while(!drivePID.is_settled()){
    line_settled = is_line_settled(X_position, Y_position, start_angle_deg, get_X_position(), get_Y_position());
    if(line_settled && !prev_line_settled){ break; }
    prev_line_settled = line_settled;

    float drive_error = hypot(X_position-get_X_position(),Y_position-get_Y_position());
    float theta_error = from_neg_180_to_180(to_deg(atan2(X_position-get_X_position(),Y_position-get_Y_position()))-get_absolute_theta());
    float drive_output = drivePID.compute(drive_error);

    float theta_scale_factor = cos(to_rad(theta_error));
    drive_output*=theta_scale_factor;
    theta_error = from_neg_90_to_90(theta_error);
    float theta_output = thetaPID.compute(theta_error);
    
    if (drive_error < drive_little_settle_error) {theta_output = 0;}

    drive_output = clamp(drive_output, -fabs(theta_scale_factor)*drive_max_volt, fabs(theta_scale_factor)*drive_max_volt);
    theta_output = clamp(theta_output, -theta_max_volt, theta_max_volt);

    drive_output = clamp_min_volt(drive_output, drive_min_volt);

    drive_with_volt(left_volt_scaling(drive_output, theta_output), right_volt_scaling(drive_output, theta_output));
    task::sleep(10);
  }
  drive_with_volt(0, 0);
}

/**
 * Drives to a specified point and orientation on the field.
 * Uses a boomerang controller. The carrot point is back from the target
 * by the same distance as the robot's distance to the target, times the lead. The
 * robot always tries to go to the carrot, which is constantly moving, and the
 * robot eventually gets into position. The theta correction is optimized to only
 * try to reach the correct angle when drive error is low, and the robot will drive 
 * backwards to reach a pose if it's faster. .5 is a reasonable value for the lead. 
 * The setback parameter is used to glide into position more effectively. It is
 * the distance back from the target that the robot tries to drive to first.
 * 
 * @param X_position Desired x position in inches.
 * @param Y_position Desired y position in inches.
 * @param angle Desired orientation in degrees.
 * @param lead Constant scale factor that determines how far away the carrot point is. 
 * @param setback Distance in inches from target by which the carrot is always pushed back.
 * @param drive_min_volt Minimum volt on the drive, used for chaining movements.
 */

void Drive::drive_to_pose(float X_position, float Y_position, float angle){
  drive_to_pose(X_position, Y_position, angle, boomerang_lead, boomerang_setback, drive_min_volt, drive_max_volt, theta_max_volt, drive_little_settle_error, drive_little_settle_time, drive_large_settle_error, drive_large_settle_time, drive_timeout, drive_kp, drive_ki, drive_kd, drive_starti, theta_kp, theta_ki, theta_kd, theta_starti);
}

void Drive::drive_to_pose(float X_position, float Y_position, float angle, float lead, float setback, float drive_min_volt){
  drive_to_pose(X_position, Y_position, angle, lead, setback, drive_min_volt, drive_max_volt, theta_max_volt, drive_little_settle_error, drive_little_settle_time, drive_large_settle_error, drive_large_settle_time, drive_timeout, drive_kp, drive_ki, drive_kd, drive_starti, theta_kp, theta_ki, theta_kd, theta_starti);
}


void Drive::drive_to_pose(
    float X_position,
    float Y_position,
    float angle,
    float lead,
    float setback,
    float drive_min_volt,
    float drive_max_volt,
    float theta_max_volt,
    float drive_little_settle_error,
    float drive_little_settle_time,
    float drive_large_settle_error,
    float drive_large_settle_time,
    float drive_timeout,
    float drive_kp,
    float drive_ki,
    float drive_kd,
    float drive_starti,
    float theta_kp,
    float theta_ki,
    float theta_kd,
    float theta_starti
){

    // Initial position and target distance
    float target_distance = hypot(
        X_position - get_X_position(),
        Y_position - get_Y_position()
    );

    // Initial carrot position
    float initial_offset = lead * target_distance + setback;

    float initial_carrot_X =
        X_position - sin(to_rad(angle)) * initial_offset;

    float initial_carrot_Y =
        Y_position - cos(to_rad(angle)) * initial_offset;

    float initial_carrot_distance = hypot(
        initial_carrot_X - get_X_position(),
        initial_carrot_Y - get_Y_position()
    );

    // Initial carrot heading error
    float initial_carrot_heading = from_neg_180_to_180(
        to_deg(atan2(
            initial_carrot_X - get_X_position(),
            initial_carrot_Y - get_Y_position()
        )) - get_absolute_theta()
    );

    // Initial final orientation error
    float initial_final_heading = from_neg_180_to_180(
        angle - get_absolute_theta()
    );

    // Separate PID controllers for the two phases
    PID approachDrivePID(
        initial_carrot_distance,
        drive_kp, drive_ki, drive_kd, drive_starti,
        drive_little_settle_error, drive_little_settle_time,
        drive_large_settle_error, drive_large_settle_time, 0
    );

    PID finalDrivePID(
        target_distance,
        drive_kp, drive_ki, drive_kd, drive_starti,
        drive_little_settle_error, drive_little_settle_time,
        drive_large_settle_error, drive_large_settle_time, 0
    );

    PID approachThetaPID(
        from_neg_90_to_90(initial_carrot_heading),
        theta_kp, theta_ki, theta_kd, theta_starti
    );

    PID finalThetaPID(
        initial_final_heading,
        theta_kp, theta_ki, theta_kd, theta_starti
    );

    // Phase tracking
    bool final_phase = false;
    bool crossed_center_line = false;

    bool prev_center_line_side = is_line_settled(
        X_position, Y_position, angle + 90,
        get_X_position(), get_Y_position()
    );

    // Final heading settling
    double heading_settle_start = -1;
    const float heading_settle_error = 2.0;
    const double heading_settle_time = 100;

    // Overall timeout
    double start_time = Brain.timer(msec);

    while(true){

        float current_X = get_X_position();
        float current_Y = get_Y_position();
        float current_heading = get_absolute_theta();

        // Distance to actual destination
        float delta_X = X_position - current_X;
        float delta_Y = Y_position - current_Y;

        target_distance = hypot(delta_X, delta_Y);

        // Detect crossing the final center line
        bool center_line_side = is_line_settled(
            X_position, Y_position, angle + 90,
            current_X, current_Y
        );

        if(center_line_side != prev_center_line_side){
            crossed_center_line = true;
        }

        prev_center_line_side = center_line_side;

        // Calculate moving carrot
        float carrot_offset = lead * target_distance + setback;

        float carrot_X =
            X_position - sin(to_rad(angle)) * carrot_offset;

        float carrot_Y =
            Y_position - cos(to_rad(angle)) * carrot_offset;

        float carrot_distance = hypot(
            carrot_X - current_X,
            carrot_Y - current_Y
        );

        // Heading toward carrot
        float carrot_heading_error = from_neg_180_to_180(
            to_deg(atan2(
                carrot_X - current_X,
                carrot_Y - current_Y
            )) - current_heading
        );

        // Switch to final position and orientation control
        if(!final_phase){

            if(carrot_distance < drive_large_settle_error ||
               crossed_center_line ||
               target_distance <= fmax(setback, drive_large_settle_error)){

                final_phase = true;
            }
        }

        float drive_direction_error;
        float theta_error;
        float drive_output;
        float theta_output;

        float phase_distance;
        bool position_settled = false;

        if(!final_phase){

            // APPROACH PHASE

            phase_distance = carrot_distance;

            drive_direction_error = carrot_heading_error;

            // Fold heading error to allow reverse driving
            theta_error = from_neg_90_to_90(carrot_heading_error);

            drive_output = approachDrivePID.compute(carrot_distance);

            theta_output = approachThetaPID.compute(theta_error);

        }
        else{

            // FINAL POSE PHASE

            phase_distance = target_distance;

            // Position bearing determines forward or reverse
            drive_direction_error = from_neg_180_to_180(
                to_deg(atan2(delta_X, delta_Y)) - current_heading
            );

            // Final orientation independently controls turning
            theta_error = from_neg_180_to_180(
                angle - current_heading
            );

            drive_output = finalDrivePID.compute(target_distance);

            theta_output = finalThetaPID.compute(theta_error);

            position_settled = finalDrivePID.is_settled();

            // Once position is settled, rotate without translating
            if(position_settled){
                drive_output = 0;
            }

            // Require final heading to stay within 2 degrees
            if(fabs(theta_error) < heading_settle_error){

                if(heading_settle_start < 0){
                    heading_settle_start = Brain.timer(msec);
                }

            }
            else{
                heading_settle_start = -1;
            }

            bool heading_settled =
                heading_settle_start >= 0 &&
                Brain.timer(msec) - heading_settle_start >= heading_settle_time;

            if(position_settled && heading_settled){
                break;
            }
        }

        // Determine forward/reverse direction independently
        float drive_scale_factor = cos(to_rad(drive_direction_error));

        drive_output *= drive_scale_factor;

        // Calculate available drive voltage
        float max_drive_output =
            fabs(drive_scale_factor) * drive_max_volt;

        drive_output = clamp(
            drive_output,
            -max_drive_output,
            max_drive_output
        );

        // Apply minimum voltage only when there is enough
        // available voltage and the position is not settled
        if(!position_settled &&
           phase_distance > drive_little_settle_error &&
           max_drive_output >= drive_min_volt){

            drive_output = clamp_min_volt(
                drive_output,
                drive_min_volt
            );

            drive_output = clamp(
                drive_output,
                -max_drive_output,
                max_drive_output
            );
        }

        // Limit turning output
        theta_output = clamp(
            theta_output,
            -theta_max_volt,
            theta_max_volt
        );

        // Apply drivetrain voltages
        drive_with_volt(
            left_volt_scaling(drive_output, theta_output),
            right_volt_scaling(drive_output, theta_output)
        );

        // Overall timeout
        if(drive_timeout > 0 &&
           Brain.timer(msec) - start_time >= drive_timeout){
            break;
        }

        task::sleep(10);
    }

    drive_with_volt(0, 0);
}


/**
 * Turns to a specified point on the field.
 * Functions similarly to turn() except with a point. The
 * extra_angle_deg parameter turns the robot extra relative to the 
 * desired target. For example, if you want the back of your robot
 * to point at (36, 42), you would run turn_to_point(36, 42, 180).
 * 
 * @param X_position Desired x position in inches.
 * @param Y_position Desired y position in inches.
 * @param extra_angle_deg Angle turned past the desired theta in degrees.
 */

void Drive::turn_to_point(float X_position, float Y_position){
  turn_to_point(X_position, Y_position, 0, turn_max_volt, turn_little_settle_error, turn_little_settle_time, turn_large_settle_error, turn_large_settle_time, turn_timeout, turn_kp, turn_ki, turn_kd, turn_starti);
}

void Drive::turn_to_point(float X_position, float Y_position, float extra_angle_deg){
  turn_to_point(X_position, Y_position, extra_angle_deg, turn_max_volt, turn_little_settle_error, turn_little_settle_time, turn_large_settle_error, turn_large_settle_time, turn_timeout, turn_kp, turn_ki, turn_kd, turn_starti);
}

void Drive::turn_to_point(float X_position, float Y_position, float extra_angle_deg, float turn_max_volt, float turn_little_settle_error, float turn_little_settle_time, float turn_large_settle_error, float turn_large_settle_time, float turn_timeout, float turn_kp, float turn_ki, float turn_kd, float turn_starti){
  PID turnPID(from_neg_180_to_180(to_deg(atan2(X_position-get_X_position(),Y_position-get_Y_position())) - get_absolute_theta()), turn_kp, turn_ki, turn_kd, turn_starti, turn_little_settle_error, turn_little_settle_time, turn_large_settle_error, turn_large_settle_time, turn_timeout);
  while(turnPID.is_settled() == false){
    float error = from_neg_180_to_180(to_deg(atan2(X_position-get_X_position(),Y_position-get_Y_position())) - get_absolute_theta() + extra_angle_deg);
    float output = turnPID.compute(error);
    output = clamp(output, -turn_max_volt, turn_max_volt);
    drive_with_volt(output, -output);
    task::sleep(10);
  }
  drive_with_volt(0, 0);
}


void Drive::arcade_split(){
  float throttle = deadband(controller(primary).Axis3.value(), 5);
  float turn     = deadband(controller(primary).Axis1.value()*turn_importance, 5);

    DriveL.spin(fwd, to_volt(throttle + turn), volt);
    DriveR.spin(fwd, to_volt(throttle - turn), volt);
}

void Drive::arcade_single(){
  float throttle = deadband(controller(primary).Axis3.value(), 5);
  float turn     = deadband(controller(primary).Axis4.value()*turn_importance, 5);

    DriveL.spin(fwd, to_volt(throttle + turn), volt);
    DriveR.spin(fwd, to_volt(throttle - turn), volt);
}

int Drive::position_track_task(){
  chassis.position_track();
  return(0);
}