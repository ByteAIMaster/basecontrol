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
   4WIS (Four-Wheel Independent Steering) Mode Manager Implementation
   
   This file implements the Mode Manager component that handles:
   - Steering mode selection and validation
   - Mode state tracking
   - Mode transition logging
   - Routing motion commands to appropriate kinematic solver
*/

#include "FourWIS_ModeManager.h"
#include "FourWIS_KinematicSolver.h"
#include "Rover.h"
#include <AP_HAL/AP_HAL.h>

extern const AP_HAL::HAL& hal;

// Constructor: Initialize with default mode (DIFFERENTIAL)
ModeManager::ModeManager()
    : current_mode(STEERING_MODE_DIFFERENTIAL),
      last_mode_change_ms(0)
{
}

// Set the current steering mode
// Returns true if mode was set successfully, false if invalid mode
bool ModeManager::set_mode(SteeringMode mode)
{
    // Validate mode value
    if (!is_valid_mode((int)mode)) {
        // Invalid mode - log error and return false
        hal.console->printf("ModeManager: Invalid steering mode %d\n", (int)mode);
        return false;
    }
    
    // Check if mode is already set (no change needed)
    if (current_mode == mode) {
        // Mode already active - no change needed
        return true;
    }
    
    // Store previous mode for logging
    SteeringMode previous_mode = current_mode;
    
    // Set new mode
    current_mode = mode;
    last_mode_change_ms = AP_HAL::millis();
    
    // Log mode transition
    hal.console->printf("ModeManager: Steering mode changed from %s to %s\n",
                       mode_to_string(previous_mode),
                       mode_to_string(current_mode));
    
    return true;
}

// Get the current steering mode
SteeringMode ModeManager::get_mode() const
{
    return current_mode;
}

// Solve kinematics for the current mode
// Routes motion commands to the appropriate kinematic solver based on current mode
WheelCommands ModeManager::solve(float vx, float vy, float wz, const FourWISParams* params)
{
    WheelCommands commands;
    
    // Route to appropriate solver based on current mode
    switch (current_mode) {
        case STEERING_MODE_4WIS:
            // 4WIS mode: Use the 4WIS kinematic solver
            if (params != nullptr) {
                commands = solve_4wis_kinematics(vx, vy, wz, *params);
            } else {
                // Error: 4WIS mode requires parameters
                hal.console->printf("ModeManager: Error - 4WIS mode requires parameters\n");
                commands.set_zero();
            }
            break;
            
        case STEERING_MODE_DIFFERENTIAL:
            // Differential mode: Placeholder (returns zero commands)
            // TODO: Implement differential steering solver in future phase
            commands.set_zero();
            break;
            
        case STEERING_MODE_ACKERMANN:
            // Ackermann mode: Placeholder (returns zero commands)
            // TODO: Implement Ackermann steering solver in future phase
            commands.set_zero();
            break;
            
        default:
            // Unknown mode: Return zero commands (safe state)
            hal.console->printf("ModeManager: Error - Unknown steering mode %d\n", (int)current_mode);
            commands.set_zero();
            break;
    }
    
    return commands;
}

// Check if a mode value is valid
bool ModeManager::is_valid_mode(int mode_value)
{
    return (mode_value >= STEERING_MODE_DIFFERENTIAL && 
            mode_value <= STEERING_MODE_4WIS);
}

// Convert mode enum to string for logging
const char* ModeManager::mode_to_string(SteeringMode mode)
{
    switch (mode) {
        case STEERING_MODE_DIFFERENTIAL:
            return "DIFFERENTIAL";
        case STEERING_MODE_ACKERMANN:
            return "ACKERMANN";
        case STEERING_MODE_4WIS:
            return "4WIS";
        default:
            return "UNKNOWN";
    }
}

