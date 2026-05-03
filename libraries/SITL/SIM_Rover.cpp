/*
   This program is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.

   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
   GNU General Public License for more details.

   You should have received a copy of the GNU General Public License
   along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */
/*
  rover simulator class
*/

#include "SIM_Rover.h"

#include <string.h>
#include <stdio.h>

#include <AP_Math/AP_Math.h>

namespace SITL {

SimRover::SimRover(const char *frame_str) :
    Aircraft(frame_str)
{
    skid_steering = strstr(frame_str, "skid") != nullptr;

    if (skid_steering) {
        printf("SKID Steering Rover Simulation Started\n");
        // these are taken from a 6V wild thumper with skid steering,
        // with a sabertooth controller
        max_accel = 14;
        max_speed = 4;
        return;
    }

    vectored_thrust = strstr(frame_str, "vector") != nullptr;
    if (vectored_thrust) {
        printf("Vectored Thrust Rover Simulation Started\n");
    }

    omni3 = strstr(frame_str, "omni3mecanum") != nullptr;
    if (omni3) {
        printf("Omni3 Mecanum Rover Simulation Started\n");
    }

    four_wis = strstr(frame_str, "4wis") != nullptr;
    if (four_wis) {
        printf("4WIS (Four-Wheel Independent Steering) Rover Simulation Started\n");
    }

    lock_step_scheduled = true;
}

/*
  return turning circle (diameter) in meters for steering angle proportion in degrees
*/
float SimRover::turn_circle(float steering) const
{
    if (fabsf(steering) < 1.0e-6) {
        return 0;
    }
    return turning_circle * sinf(radians(max_wheel_turn)) / sinf(radians(steering*max_wheel_turn));
}

/*
   return yaw rate in degrees/second given steering_angle and speed
*/
float SimRover::calc_yaw_rate(float steering, float speed)
{
    if (skid_steering) {
        return constrain_float(steering * skid_turn_rate, -MAX_YAW_RATE, MAX_YAW_RATE);
    }
    if (vectored_thrust) {
        return constrain_float(steering * vectored_turn_rate_max, -MAX_YAW_RATE, MAX_YAW_RATE);
    }
    if (fabsf(steering) < 1.0e-6 or fabsf(speed) < 1.0e-6) {
        return 0;
    }
    float d = turn_circle(steering);
    float c = M_PI * d;
    float t = c / speed;
    float rate = constrain_float(360.0f / t, -MAX_YAW_RATE, MAX_YAW_RATE);
    return rate;
}

/*
  return lateral acceleration in m/s/s
*/
float SimRover::calc_lat_accel(float steering_angle, float speed)
{
    float yaw_rate = calc_yaw_rate(steering_angle, speed);
    float accel = radians(yaw_rate) * speed;
    return accel;
}

/*
  update the rover simulation by one time step
 */
void SimRover::update(const struct sitl_input &input)
{
    // how much time has passed?
    float delta_time = frame_time_us * 1.0e-6f;

    // update gyro and accel_body according to frame type
    if (omni3) {
        update_omni3(input, delta_time);
    } else if (four_wis) {
        update_4wis(input, delta_time);
    } else {
        update_ackermann_or_skid(input, delta_time);
    }

    // common to all rovers

    // now in earth frame
    Vector3f accel_earth = dcm * accel_body;
    accel_earth += Vector3f(0, 0, GRAVITY_MSS);

    // we are on the ground, so our vertical accel is zero
    accel_earth.z = 0;

    // work out acceleration as seen by the accelerometers. It sees the kinematic
    // acceleration (ie. real movement), plus gravity
    accel_body = dcm.transposed() * (accel_earth + Vector3f(0, 0, -GRAVITY_MSS));

    // new velocity vector
    velocity_ef += accel_earth * delta_time;

    // new position vector
    position += (velocity_ef * delta_time).todouble();

    update_external_payload(input);

    // update lat/lon/altitude
    update_position();
    time_advance();

    // update magnetic field
    update_mag_field_bf();
}

/*
  update the ackermann or skid rover simulation by one time step
 */
void SimRover::update_ackermann_or_skid(const struct sitl_input &input, float delta_time)
{
    float steering, throttle;

    // if in skid steering mode the steering and throttle values are used for motor1 and motor2
    if (skid_steering) {
        float motor1 = 2*((input.servos[0]-1000)/1000.0f - 0.5f);
        float motor2 = 2*((input.servos[2]-1000)/1000.0f - 0.5f);
        steering = motor1 - motor2;
        throttle = 0.5*(motor1 + motor2);
    } else {
        steering = 2*((input.servos[0]-1000)/1000.0f - 0.5f);
        throttle = 2*((input.servos[2]-1000)/1000.0f - 0.5f);

        // vectored thrust conversion
        if (vectored_thrust) {
            const float steering_angle_rad = radians(steering * vectored_angle_max);
            steering = sinf(steering_angle_rad) * throttle;
            throttle *= cosf(steering_angle_rad);
        }
    }

    // speed in m/s in body frame
    Vector3f velocity_body = dcm.transposed() * velocity_ef;

    // speed along x axis, +ve is forward
    float speed = velocity_body.x;

    // yaw rate in degrees/s
    float yaw_rate = calc_yaw_rate(steering, speed);

    // target speed with current throttle
    float target_speed = throttle * max_speed;

    // linear acceleration in m/s/s - very crude model
    float accel = max_accel * (target_speed - speed) / max_speed;

    gyro = Vector3f(0,0,radians(yaw_rate));

    // update attitude
    dcm.rotate(gyro * delta_time);
    dcm.normalize();

    // accel in body frame due to motor (excluding gravity)
    accel_body = Vector3f(accel, 0, 0);

    // add in accel due to direction change
    accel_body.y += radians(yaw_rate) * speed;
}

/*
  update the omni3 rover simulation by one time step
 */
void SimRover::update_omni3(const struct sitl_input &input, float delta_time)
{
    // in omni3 mode the first three servos are motor speeds
    float motor1 = 2*((input.servos[0]-1000)/1000.0f - 0.5f);
    float motor2 = 2*((input.servos[1]-1000)/1000.0f - 0.5f);
    float motor3 = 2*((input.servos[2]-1000)/1000.0f - 0.5f);

    // use forward kinematics to calculate body frame velocity
    Vector3f wheel_ang_vel(
      motor1 * omni3_wheel_max_ang_vel,
      motor2 * omni3_wheel_max_ang_vel,
      motor3 * omni3_wheel_max_ang_vel
    );

    // derivation of forward kinematics for an Omni3Mecanum rover
    // A. Gfrerrer. "Geometry and kinematics of the Mecanum wheel",
    // Computer Aided Geometric Design 25 (2008) 784–791.
    // Retrieved from https://www.geometrie.tugraz.at/gfrerrer/publications/MecanumWheel.pdf.
    //
    // the frame is equilateral triangle
    //
    // d[i] = 0.18 m is distance from frame centre to each wheel 
    // r_w = 0.04725 m is the wheel radius.
    // delta = radians(-45) is angle of the roller to the direction of forward rotation
    // alpha[i] is the angle the wheel axis is rotated about the body z-axis
    // c[i] = cos(alpha[i] + delta)
    // s[i] = sin(alpha[i] + delta)
    //
    // wheel  d[i]  alpha[i]  a_x[i]   a_y[i]      c[i]      s[i]
    //     1  0.18   1.04719    0.09  0.15588  0.965925  0.258819
    //     2  0.18   3.14159   -0.18  0.0     -0.707106  0.707106
    //     3  0.18   5.23598    0.09 -0.15588 -0.258819 -0.965925
    //
    //  k = 1/(r_w * sin(delta)) = -29.930445 is a scale factor
    //
    // inverse kinematic matrix
    // M[i, 0] = k * c[i]
    // M[i, 1] = k * s[i]
    // M[i, 2] = k * (a_x[i] s[i] - a_y[i] c[i])
    //
    // forward kinematics matrix: Minv = M^-1
    constexpr Matrix3f Minv(
      -0.0215149, 0.01575, 0.0057649,
      -0.0057649, -0.01575, 0.0215149,
      0.0875, 0.0875, 0.0875);

    // twist - this is the target linear and angular velocity
    Vector3f twist = Minv * wheel_ang_vel;

    // speed in m/s in body frame
    Vector3f velocity_body = dcm.transposed() * velocity_ef;

    // linear acceleration in m/s/s - very crude model
    float accel_x = omni3_max_accel * (twist.x - velocity_body.x) / omni3_max_speed;
    float accel_y = omni3_max_accel * (twist.y - velocity_body.y) / omni3_max_speed;

    gyro = Vector3f(0, 0, twist.z);

    // update attitude
    dcm.rotate(gyro * delta_time);
    dcm.normalize();

    // accel in body frame due to motors (excluding gravity)
    accel_body = Vector3f(accel_x, accel_y, 0);
}

/*
  update the 4WIS rover simulation by one time step
  
  4WIS (Four-Wheel Independent Steering) allows each wheel to be steered and driven independently.
  This enables omnidirectional movement and zero-radius turns.
  
  Input mapping (servos array):
  - servos[0-3]: Wheel speeds for wheels 0-3 (front-left, front-right, rear-left, rear-right)
  - servos[4-7]: Steering angles for wheels 0-3
  
  The simulator computes vehicle motion using 4WIS forward kinematics:
  1. Extract individual wheel speeds and steering angles from input
  2. Compute velocity contribution from each wheel
  3. Sum contributions to get total body frame velocity (vx, vy, wz)
  4. Update vehicle attitude and position based on computed motion
  5. Update sensor feedback (wheel speeds, IMU, GPS)
  
  Validates: Requirements 5.1, 5.2
 */
void SimRover::update_4wis(const struct sitl_input &input, float delta_time)
{
    // Step 1: Extract individual wheel speeds from servos 0-3
    // Servo input range: 1000-2000 μs
    // Normalized to -1 to +1 range for bidirectional control
    float wheel_speeds_normalized[4];
    for (int i = 0; i < 4; i++) {
        // Normalize servo input: 1000μs = -1, 1500μs = 0, 2000μs = +1
        wheel_speeds_normalized[i] = 2.0f * ((input.servos[i] - 1000) / 1000.0f - 0.5f);
        // Clamp to valid range to handle servo input noise
        wheel_speeds_normalized[i] = constrain_float(wheel_speeds_normalized[i], -1.0f, 1.0f);
    }
    
    // Step 2: Extract steering angles from servos 4-7
    // Servo input range: 1000-2000 μs
    // Normalized to -1 to +1, then scaled to ±90 degrees (±π/2 radians)
    // Steering angle constraints are enforced here to match physical limits
    float steering_angles[4];
    const float max_steering_angle = M_PI / 2.0f; // 90 degrees in radians
    for (int i = 0; i < 4; i++) {
        // Normalize servo input: 1000μs = -1, 1500μs = 0, 2000μs = +1
        float normalized = 2.0f * ((input.servos[i + 4] - 1000) / 1000.0f - 0.5f);
        // Clamp to valid range
        normalized = constrain_float(normalized, -1.0f, 1.0f);
        // Scale to steering angle in radians and enforce constraints
        // This ensures steering angles stay within physical limits
        steering_angles[i] = constrain_float(normalized * max_steering_angle, 
                                            -max_steering_angle, 
                                            max_steering_angle);
    }
    
    // Step 3: Define wheel positions relative to vehicle center
    // Vehicle frame: X forward, Y left, Z up
    // Wheel ordering: 0=front-left, 1=front-right, 2=rear-left, 3=rear-right
    // Note: Front wheels are at positive X (ahead of center), rear at negative X
    struct WheelPosition {
        float x;  // Forward/backward position (m)
        float y;  // Left/right position (m)
    };
    
    WheelPosition wheel_positions[4] = {
        {four_wis_wheelbase / 2.0f,  four_wis_track_width / 2.0f},   // front-left
        {four_wis_wheelbase / 2.0f, -four_wis_track_width / 2.0f},   // front-right
        {-four_wis_wheelbase / 2.0f,  four_wis_track_width / 2.0f},  // rear-left
        {-four_wis_wheelbase / 2.0f, -four_wis_track_width / 2.0f}   // rear-right
    };
    
    // Step 4: Compute velocity contribution from each wheel using forward kinematics
    // For 4WIS, each wheel contributes to both translation and rotation
    // Forward kinematics: Given wheel speeds and angles, compute vehicle velocity
    //
    // The kinematic model uses the relationship: v_wheel = v_vehicle + ω × r
    // Where:
    //   v_wheel = velocity at wheel contact point (in vehicle frame)
    //   v_vehicle = vehicle center velocity (vx, vy)
    //   ω = angular velocity (yaw rate)
    //   r = position vector from vehicle center to wheel
    //
    // For each wheel i at position (xi, yi):
    //   v_wheel_x = vx - ω * yi
    //   v_wheel_y = vy + ω * xi
    //
    // The wheel velocity magnitude and direction are:
    //   |v_wheel| = wheel_speed
    //   direction = steering_angle
    //
    // This gives us:
    //   wheel_speed * cos(steering_angle) = vx - ω * yi
    //   wheel_speed * sin(steering_angle) = vy + ω * xi
    //
    // We have 4 wheels, giving us 8 equations for 3 unknowns (vx, vy, ω).
    // We solve this overdetermined system using least squares (averaging).
    
    // Compute wheel velocity vectors in body frame
    struct WheelVelocity {
        float vx;  // Forward component (m/s)
        float vy;  // Lateral component (m/s)
    };
    
    WheelVelocity wheel_velocities[4];
    for (int i = 0; i < 4; i++) {
        // Convert normalized wheel speed to linear velocity at wheel contact point (m/s)
        float wheel_linear_vel = wheel_speeds_normalized[i] * four_wis_wheel_radius * four_wis_max_speed;
        
        // Decompose wheel velocity into body frame components
        // Wheel velocity direction is determined by steering angle
        wheel_velocities[i].vx = wheel_linear_vel * cosf(steering_angles[i]);
        wheel_velocities[i].vy = wheel_linear_vel * sinf(steering_angles[i]);
    }
    
    // Solve for vehicle velocity (vx, vy) and angular velocity (ω) using least squares
    // We use the normal equations approach for the overdetermined system
    //
    // We have the relationship: v_wheel = v_vehicle + ω × r
    // For each wheel i at position (rx_i, ry_i):
    //   v_wheel_x_i = vx - ω * ry_i
    //   v_wheel_y_i = vy + ω * rx_i
    //
    // This gives us 8 equations (2 per wheel) for 3 unknowns (vx, vy, ω)
    // We solve using least squares with normal equations: (A^T * A) * x = A^T * b
    //
    // The system in matrix form:
    // [1  0  -ry_0] [vx]   [v_wheel_x_0]
    // [0  1   rx_0] [vy] = [v_wheel_y_0]
    // [1  0  -ry_1] [ω ]   [v_wheel_x_1]
    // [0  1   rx_1]        [v_wheel_y_1]
    // ... (8 rows total)
    //
    // Normal equations: A^T * A * x = A^T * b
    // This gives us a 3x3 system that we can solve directly
    
    // Build the normal equations matrices
    // A^T * A is a 3x3 symmetric matrix:
    // [sum(1)      0           -sum(ry_i)    ]   [n    0      -sum_ry ]
    // [0           sum(1)       sum(rx_i)    ] = [0    n       sum_rx ]
    // [-sum(ry_i)  sum(rx_i)    sum(rx_i^2 + ry_i^2)]   [-sum_ry  sum_rx  sum_r_squared]
    
    float sum_rx = 0.0f;
    float sum_ry = 0.0f;
    float sum_r_squared = 0.0f;
    
    // A^T * b is a 3x1 vector:
    // [sum(v_wheel_x_i)                    ]
    // [sum(v_wheel_y_i)                    ]
    // [sum(-ry_i * v_wheel_x_i + rx_i * v_wheel_y_i)]
    
    float sum_vx = 0.0f;
    float sum_vy = 0.0f;
    float sum_omega_term = 0.0f;
    
    for (int i = 0; i < 4; i++) {
        float rx = wheel_positions[i].x;
        float ry = wheel_positions[i].y;
        
        sum_rx += rx;
        sum_ry += ry;
        sum_r_squared += rx * rx + ry * ry;
        
        sum_vx += wheel_velocities[i].vx;
        sum_vy += wheel_velocities[i].vy;
        sum_omega_term += -ry * wheel_velocities[i].vx + rx * wheel_velocities[i].vy;
    }
    
    // Now solve the 3x3 system using Cramer's rule or direct substitution
    // The matrix A^T * A is:
    // [n          0         -sum_ry      ]
    // [0          n          sum_rx      ]
    // [-sum_ry    sum_rx     sum_r_squared]
    //
    // Where n = 4 (number of wheels)
    
    const float n = 4.0f;
    
    // For this specific structure, we can solve efficiently:
    // From row 1: n * vx - sum_ry * ω = sum_vx
    // From row 2: n * vy + sum_rx * ω = sum_vy
    // From row 3: -sum_ry * vx + sum_rx * vy + sum_r_squared * ω = sum_omega_term
    
    // Substitute vx and vy from rows 1 and 2 into row 3:
    // vx = (sum_vx + sum_ry * ω) / n
    // vy = (sum_vy - sum_rx * ω) / n
    //
    // -sum_ry * (sum_vx + sum_ry * ω) / n + sum_rx * (sum_vy - sum_rx * ω) / n + sum_r_squared * ω = sum_omega_term
    // -sum_ry * sum_vx / n - sum_ry^2 * ω / n + sum_rx * sum_vy / n - sum_rx^2 * ω / n + sum_r_squared * ω = sum_omega_term
    // ω * (sum_r_squared - sum_ry^2 / n - sum_rx^2 / n) = sum_omega_term + sum_ry * sum_vx / n - sum_rx * sum_vy / n
    
    float omega_coefficient = sum_r_squared - (sum_ry * sum_ry + sum_rx * sum_rx) / n;
    float omega_rhs = sum_omega_term + (sum_ry * sum_vx - sum_rx * sum_vy) / n;
    
    float total_angular_velocity = 0.0f;
    if (fabsf(omega_coefficient) > 1e-6f) {
        total_angular_velocity = omega_rhs / omega_coefficient;
    }
    
    // Now compute vx and vy using the solved ω
    Vector3f total_velocity(0, 0, 0);
    total_velocity.x = (sum_vx + sum_ry * total_angular_velocity) / n;
    total_velocity.y = (sum_vy - sum_rx * total_angular_velocity) / n;
    
    // Step 6: Get current velocity in body frame for acceleration calculation
    Vector3f velocity_body = dcm.transposed() * velocity_ef;
    
    // Step 7: Compute linear acceleration using simple proportional control
    // This simulates the vehicle's response to wheel commands
    // accel = max_accel * (target_velocity - current_velocity) / max_speed
    float accel_x = four_wis_max_accel * (total_velocity.x - velocity_body.x) / four_wis_max_speed;
    float accel_y = four_wis_max_accel * (total_velocity.y - velocity_body.y) / four_wis_max_speed;
    
    // Clamp acceleration to realistic limits
    accel_x = constrain_float(accel_x, -four_wis_max_accel, four_wis_max_accel);
    accel_y = constrain_float(accel_y, -four_wis_max_accel, four_wis_max_accel);
    
    // Step 8: Set gyro (angular velocity in body frame)
    // This represents the IMU gyroscope reading
    gyro = Vector3f(0, 0, total_angular_velocity);
    
    // Step 9: Update attitude (integrate angular velocity)
    // This updates the vehicle's orientation (heading) based on rotation
    // The DCM (Direction Cosine Matrix) represents the vehicle's orientation
    // Integrating gyro over time updates the heading: heading(t+dt) = heading(t) + ω*dt
    dcm.rotate(gyro * delta_time);
    dcm.normalize();
    
    // Step 10: Set acceleration in body frame
    // This represents the IMU accelerometer reading (excluding gravity)
    accel_body = Vector3f(accel_x, accel_y, 0);
    
    // Note on position calculation:
    // Vehicle position is calculated in the base Aircraft::update() method:
    // 1. accel_body is transformed to earth frame: accel_earth = dcm * accel_body
    // 2. Velocity is integrated: velocity_ef += accel_earth * delta_time
    // 3. Position is integrated: position += velocity_ef * delta_time
    // 4. GPS coordinates (lat/lon/alt) are computed from position in update_position()
    //
    // This integration process calculates vehicle position and heading from wheel commands:
    // - Wheel commands → wheel velocities (forward kinematics)
    // - Wheel velocities → vehicle velocity (vx, vy) and angular velocity (ω)
    // - Vehicle velocity → acceleration (proportional control)
    // - Acceleration → velocity → position (integration)
    // - Angular velocity → heading (integration via DCM rotation)
    //
    // Validates: Requirements 5.2, 5.3, 5.4, 5.5
    
    // Step 11: Update sensor feedback - wheel speeds (RPM)
    // Store individual wheel speeds for wheel encoder simulation
    // Convert normalized speed to RPM: RPM = (normalized * max_speed * 60) / (2 * π * wheel_radius)
    const float rad_per_sec_to_rpm = 60.0f / (2.0f * M_PI);
    for (int i = 0; i < 4 && i < 32; i++) {  // rpm array has 32 elements
        // Convert normalized wheel speed to angular velocity (rad/s)
        float wheel_angular_vel = wheel_speeds_normalized[i] * four_wis_max_speed / four_wis_wheel_radius;
        // Convert to RPM
        rpm[i] = wheel_angular_vel * rad_per_sec_to_rpm;
    }
    
    // Note: GPS and IMU sensor feedback is handled automatically by the base Aircraft class
    // - IMU: gyro and accel_body are used by update_mag_field_bf() and sensor simulation
    // - GPS: position and velocity_ef are used by update_position() to compute lat/lon/alt
    
    // Step 12: Log 4WIS data for analysis
    // Store wheel speeds, steering angles, vehicle position, heading, and motion commands
    // This data is essential for validating 4WIS kinematics and debugging motion issues
    
    // Log wheel speeds (convert from normalized to rad/s)
    for (int i = 0; i < 4; i++) {
        four_wis_log_data.wheel_speeds[i] = wheel_speeds_normalized[i] * four_wis_max_speed / four_wis_wheel_radius;
        four_wis_log_data.steering_angles[i] = steering_angles[i];
    }
    
    // Log computed vehicle velocities (motion commands)
    four_wis_log_data.vx = total_velocity.x;
    four_wis_log_data.vy = total_velocity.y;
    four_wis_log_data.wz = total_angular_velocity;
    
    // Note: Vehicle position and heading are logged automatically by SITL
    // - Position (x, y, z in earth frame): available in 'position' member (logged in SIM message)
    // - Heading (yaw angle): available in 'dcm' matrix (logged in SIM message)
    // - The SIM log message (LOG_SIMSTATE_MSG) already logs: Roll, Pitch, Yaw, Alt, Lat, Lng, Q1-Q4
    //
    // The 4WIS-specific data (wheel speeds, steering angles, motion commands) complements
    // the standard SITL logs to provide complete visibility into 4WIS operation.
    //
    // Validates: Requirement 5.6 - Log all wheel speeds, steering angles, vehicle position,
    // heading, and motion commands for post-flight analysis
}

} // namespace SITL
