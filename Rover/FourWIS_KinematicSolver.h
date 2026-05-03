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
   4WIS (Four-Wheel Independent Steering) Kinematic Solver
   
   This file defines the kinematic solver for Four-Wheel Independent Steering (4WIS).
   The solver converts desired vehicle motion (velocity and angular velocity) into
   individual wheel commands (speeds and steering angles) for all four wheels.
   
   The kinematic model supports:
   - Omnidirectional movement (translation in any direction)
   - Zero-radius turns (rotation about vehicle center)
   - Combined translation and rotation
   
   Wheel Ordering:
   - Wheel 0: Front-Left
   - Wheel 1: Front-Right
   - Wheel 2: Rear-Left
   - Wheel 3: Rear-Right
   
   Vehicle Frame:
   - X-axis: Forward (positive = forward motion)
   - Y-axis: Left (positive = left motion)
   - Z-axis: Up (positive = counterclockwise rotation when viewed from above)
*/

#pragma once

#include "FourWIS_DataStructures.h"

/*
   solve_4wis_kinematics: Convert desired motion into individual wheel commands
   
   This function implements the 4WIS kinematic equations to compute wheel speeds
   and steering angles for all four wheels based on desired vehicle motion.
   
   Parameters:
   - vx: Desired velocity in X direction (m/s) - forward/backward
   - vy: Desired velocity in Y direction (m/s) - left/right
   - wz: Desired angular velocity (rad/s) - rotation about Z axis
   - params: 4WIS configuration parameters (wheelbase, track_width, limits)
   
   Returns:
   - WheelCommands struct containing wheel speeds (rad/s) and steering angles (rad)
   
   Algorithm:
   1. Calculate wheel positions relative to vehicle center
   2. Compute velocity for each wheel (translation + rotation components)
   3. Calculate steering angle using atan2 of velocity components
   4. Calculate wheel speed as magnitude of velocity vector
   5. Apply steering angle and speed limits
   6. Validate output and return commands
   
   Error Handling:
   - Returns zero commands if input is invalid (NaN, Inf)
   - Clamps steering angles to [-steering_limit, +steering_limit]
   - Scales wheel speeds proportionally if any exceed max_wheel_speed
*/
WheelCommands solve_4wis_kinematics(
    float vx,
    float vy,
    float wz,
    const FourWISParams& params
);

