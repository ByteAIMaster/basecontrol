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
   4WIS (Four-Wheel Independent Steering) Kinematic Solver Implementation
   
   This file implements the kinematic equations for Four-Wheel Independent Steering.
   
   Kinematic Model:
   ----------------
   For a 4WIS vehicle, each wheel can be steered and driven independently.
   The vehicle motion is defined by:
   - vx: Forward/backward velocity (m/s)
   - vy: Left/right velocity (m/s)
   - wz: Rotational velocity about vehicle center (rad/s)
   
   For each wheel at position (xi, yi) relative to vehicle center:
   1. Velocity due to translation: (vx, vy)
   2. Velocity due to rotation: (-wz * yi, wz * xi)
   3. Total wheel velocity: (vx - wz * yi, vy + wz * xi)
   4. Steering angle: θi = atan2(vy_wheel, vx_wheel)
   5. Wheel speed: ωi = sqrt(vx_wheel² + vy_wheel²)
   
   Wheel Positions:
   ----------------
   Relative to vehicle center (origin at geometric center):
   - Wheel 0 (Front-Left):  x = -wheelbase/2, y = +track_width/2
   - Wheel 1 (Front-Right): x = -wheelbase/2, y = -track_width/2
   - Wheel 2 (Rear-Left):   x = +wheelbase/2, y = +track_width/2
   - Wheel 3 (Rear-Right):  x = +wheelbase/2, y = -track_width/2
   
   Note: In vehicle frame, X points forward, Y points left, Z points up.
   Front wheels have negative X (behind origin), rear wheels have positive X.
*/

#include "FourWIS_KinematicSolver.h"
#include <cmath>

// Helper function to clamp a value between min and max
static float clamp(float value, float min_val, float max_val) {
    if (value < min_val) return min_val;
    if (value > max_val) return max_val;
    return value;
}

static void minimise_steering_rotation(float &angle, float &speed)
{
    if (angle > static_cast<float>(M_PI_2)) {
        angle -= static_cast<float>(M_PI);
        speed = -speed;
    } else if (angle < -static_cast<float>(M_PI_2)) {
        angle += static_cast<float>(M_PI);
        speed = -speed;
    }
}

WheelCommands solve_4wis_kinematics(
    float vx,
    float vy,
    float wz,
    const FourWISParams& params
) {
    WheelCommands commands;
    
    // Step 1: Input Validation
    // Check for NaN or infinite values in motion command
    if (!std::isfinite(vx) || !std::isfinite(vy) || !std::isfinite(wz)) {
        // Invalid input - return zero commands (safe state)
        commands.set_zero();
        return commands;
    }
    
    // Validate parameters
    if (!params.is_valid()) {
        // Invalid parameters - return zero commands (safe state)
        commands.set_zero();
        return commands;
    }
    
    // Step 2: Calculate Wheel Positions
    // Wheel positions relative to vehicle center
    // Vehicle frame: X forward, Y left, Z up
    // Front wheels are at negative X (behind center), rear at positive X (ahead of center)
    
    const float half_wheelbase = params.wheelbase / 2.0f;
    const float half_track_width = params.track_width / 2.0f;
    
    // Wheel positions: [x, y] for each wheel
    // Wheel 0: Front-Left
    const float x0 = -half_wheelbase;
    const float y0 = half_track_width;
    
    // Wheel 1: Front-Right
    const float x1 = -half_wheelbase;
    const float y1 = -half_track_width;
    
    // Wheel 2: Rear-Left
    const float x2 = half_wheelbase;
    const float y2 = half_track_width;
    
    // Wheel 3: Rear-Right
    const float x3 = half_wheelbase;
    const float y3 = -half_track_width;
    
    // Step 3: Compute Wheel Velocities
    // For each wheel, the velocity has two components:
    // 1. Translation component: (vx, vy) - same for all wheels
    // 2. Rotation component: (-wz * yi, wz * xi) - depends on wheel position
    //
    // The rotation component comes from the cross product of angular velocity
    // and position vector: v_rot = ω × r = [0, 0, wz] × [xi, yi, 0] = [-wz*yi, wz*xi, 0]
    
    // Wheel 0 (Front-Left) velocity
    float vx0 = vx - wz * y0;  // vx - wz * (track_width/2)
    float vy0 = vy + wz * x0;  // vy + wz * (-wheelbase/2)
    
    // Wheel 1 (Front-Right) velocity
    float vx1 = vx - wz * y1;  // vx - wz * (-track_width/2)
    float vy1 = vy + wz * x1;  // vy + wz * (-wheelbase/2)
    
    // Wheel 2 (Rear-Left) velocity
    float vx2 = vx - wz * y2;  // vx - wz * (track_width/2)
    float vy2 = vy + wz * x2;  // vy + wz * (wheelbase/2)
    
    // Wheel 3 (Rear-Right) velocity
    float vx3 = vx - wz * y3;  // vx - wz * (-track_width/2)
    float vy3 = vy + wz * x3;  // vy + wz * (wheelbase/2)
    
    // Step 4: Calculate Steering Angles
    // Steering angle is the direction of the wheel velocity vector
    // θ = atan2(vy_wheel, vx_wheel)
    // This gives the angle in radians from the X-axis (forward direction)
    
    commands.steering_angles[0] = atan2f(vy0, vx0);
    commands.steering_angles[1] = atan2f(vy1, vx1);
    commands.steering_angles[2] = atan2f(vy2, vx2);
    commands.steering_angles[3] = atan2f(vy3, vx3);
    
    // Step 5: Calculate Wheel Speeds
    // Wheel speed is the magnitude of the wheel velocity vector
    // ω = sqrt(vx_wheel² + vy_wheel²)
    // This represents the linear velocity at the wheel contact point
    
    commands.wheel_speeds[0] = sqrtf(vx0 * vx0 + vy0 * vy0);
    commands.wheel_speeds[1] = sqrtf(vx1 * vx1 + vy1 * vy1);
    commands.wheel_speeds[2] = sqrtf(vx2 * vx2 + vy2 * vy2);
    commands.wheel_speeds[3] = sqrtf(vx3 * vx3 + vy3 * vy3);

    // Prefer reversing wheel drive over commanding steering angles beyond +/-90deg.
    // This keeps commands compatible with common 4WIS modules that have limited
    // steering travel but reversible wheel motors.
    for (int i = 0; i < 4; i++) {
        minimise_steering_rotation(commands.steering_angles[i], commands.wheel_speeds[i]);
    }
    
    // Step 6: Apply Steering Angle Limits
    // Clamp steering angles to [-steering_limit, +steering_limit]
    // Convert steering limit from degrees to radians
    const float max_steering_angle_rad = params.steering_angle_limit_rad();
    
    for (int i = 0; i < 4; i++) {
        commands.steering_angles[i] = clamp(
            commands.steering_angles[i],
            -max_steering_angle_rad,
            max_steering_angle_rad
        );
    }
    
    // Step 7: Apply Speed Limits
    // Find the maximum wheel speed
    float max_speed = 0.0f;
    for (int i = 0; i < 4; i++) {
        if (fabsf(commands.wheel_speeds[i]) > max_speed) {
            max_speed = fabsf(commands.wheel_speeds[i]);
        }
    }
    
    // If any wheel exceeds the speed limit, scale all wheels proportionally
    // This maintains the motion direction while respecting the speed limit
    if (max_speed > params.max_wheel_speed) {
        float scale_factor = params.max_wheel_speed / max_speed;
        for (int i = 0; i < 4; i++) {
            commands.wheel_speeds[i] *= scale_factor;
        }
    }
    
    // Step 8: Final Validation
    // Verify that all output values are finite
    if (!commands.is_valid()) {
        // If any value is NaN or Inf, return zero commands
        commands.set_zero();
        return commands;
    }
    
    return commands;
}
