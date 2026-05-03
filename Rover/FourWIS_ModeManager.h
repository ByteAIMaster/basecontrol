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
   4WIS (Four-Wheel Independent Steering) Mode Manager
   
   This file defines the Mode Manager component responsible for selecting
   and switching between steering modes (DIFFERENTIAL, ACKERMANN, 4WIS).
   
   The Mode Manager:
   - Maintains current steering mode state
   - Validates mode transitions
   - Routes motion commands to appropriate kinematic solver
   - Logs mode transitions for debugging
*/

#pragma once

#include "FourWIS_DataStructures.h"
#include "FourWIS_KinematicSolver.h"

// SteeringMode enum: Defines available steering modes
enum SteeringMode {
    STEERING_MODE_DIFFERENTIAL = 0,  // Differential steering (left/right wheel speed difference)
    STEERING_MODE_ACKERMANN = 1,     // Ackermann steering (front wheels steer, rear fixed)
    STEERING_MODE_4WIS = 2           // Four-Wheel Independent Steering (all wheels steer independently)
};

// ModeManager class: Manages steering mode selection and transitions
class ModeManager {
public:
    // Constructor: Initialize with default mode (DIFFERENTIAL)
    ModeManager();
    
    // Set the current steering mode
    // Returns true if mode was set successfully, false if invalid mode
    bool set_mode(SteeringMode mode);
    
    // Get the current steering mode
    SteeringMode get_mode() const;
    
    // Solve kinematics for the current mode
    // Routes motion commands to the appropriate kinematic solver based on current mode
    // - For STEERING_MODE_4WIS: calls solve_4wis_kinematics()
    // - For STEERING_MODE_DIFFERENTIAL: returns zero commands (placeholder)
    // - For STEERING_MODE_ACKERMANN: returns zero commands (placeholder)
    // Parameters must be provided for 4WIS mode
    WheelCommands solve(float vx, float vy, float wz, const FourWISParams* params = nullptr);
    
    // Check if a mode value is valid
    static bool is_valid_mode(int mode_value);
    
    // Convert mode enum to string for logging
    static const char* mode_to_string(SteeringMode mode);
    
private:
    SteeringMode current_mode;  // Current active steering mode
    uint32_t last_mode_change_ms;  // Timestamp of last mode change (for logging)
};

