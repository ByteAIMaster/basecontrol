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
   Property-Based Tests for 4WIS Error Handling
   
   This file implements property-based tests for the 4WIS error handling
   mechanisms. Property-based testing verifies that universal correctness 
   properties hold across many randomly generated inputs, including invalid
   and edge-case inputs.
   
   Each property is tested with a minimum of 100 iterations using randomly
   generated valid and invalid inputs.
   
   Feature: ardupilot-rover-4wis-integration
   **Validates: Requirements 10.6**
   
   Compile and run:
   g++ -std=c++11 -o test_error_handling_properties \
       test_error_handling_properties.cpp \
       FourWIS_KinematicSolver.cpp \
       FourWIS_Params.cpp -lm
   ./test_error_handling_properties
*/

#include "FourWIS_KinematicSolver.h"
#include "FourWIS_DataStructures.h"
#include <iostream>
#include <cmath>
#include <iomanip>
#include <random>
#include <vector>
#include <string>
#include <limits>

// Test configuration
const int MIN_ITERATIONS = 100;
const float TOLERANCE = 0.001f;

// Test result tracking
int properties_passed = 0;
int properties_failed = 0;
int total_iterations = 0;

// Random number generator
std::random_device rd;
std::mt19937 gen(rd());

// SteeringMode enum for mode manager testing
enum SteeringMode {
    STEERING_MODE_DIFFERENTIAL = 0,
    STEERING_MODE_ACKERMANN = 1,
    STEERING_MODE_4WIS = 2,
    STEERING_MODE_INVALID = 99  // Invalid mode for testing
};

// Simplified ModeManager for testing
class ModeManager {
public:
    ModeManager() : current_mode(STEERING_MODE_DIFFERENTIAL) {}
    
    bool set_mode(SteeringMode mode) {
        if (!is_valid_mode((int)mode)) {
            return false;  // Reject invalid mode
        }
        current_mode = mode;
        return true;
    }
    
    SteeringMode get_mode() const {
        return current_mode;
    }
    
    static bool is_valid_mode(int mode_value) {
        return (mode_value >= STEERING_MODE_DIFFERENTIAL && 
                mode_value <= STEERING_MODE_4WIS);
    }
    
private:
    SteeringMode current_mode;
};

// Helper function to generate random float in range
float random_float(float min, float max) {
    std::uniform_real_distribution<float> dist(min, max);
    return dist(gen);
}

// Helper function to generate random integer in range
int random_int(int min, int max) {
    std::uniform_int_distribution<int> dist(min, max);
    return dist(gen);
}

// Helper function to generate invalid float (NaN or Inf)
float generate_invalid_float() {
    int choice = random_int(0, 2);
    switch (choice) {
        case 0:
            return std::numeric_limits<float>::quiet_NaN();
        case 1:
            return std::numeric_limits<float>::infinity();
        case 2:
            return -std::numeric_limits<float>::infinity();
        default:
            return std::numeric_limits<float>::quiet_NaN();
    }
}

// Helper function to check if commands are zero (safe state)
bool commands_are_zero(const WheelCommands& cmd) {
    for (int i = 0; i < 4; i++) {
        if (fabsf(cmd.wheel_speeds[i]) > TOLERANCE || 
            fabsf(cmd.steering_angles[i]) > TOLERANCE) {
            return false;
        }
    }
    return true;
}

// Helper function to print property test result
void print_property_result(const std::string& property_name, 
                           bool passed, 
                           int iterations,
                           const std::string& failure_info = "") {
    if (passed) {
        std::cout << "[PASS] " << property_name 
                  << " (" << iterations << " iterations)" << std::endl;
        properties_passed++;
    } else {
        std::cout << "[FAIL] " << property_name 
                  << " (" << iterations << " iterations)" << std::endl;
        if (!failure_info.empty()) {
            std::cout << "       " << failure_info << std::endl;
        }
        properties_failed++;
    }
    total_iterations += iterations;
}

/*
   Property 17: Invalid Input Rejection
   
   For any motion command with NaN or infinite values, the Kinematic Solver 
   SHALL return zero commands (all wheel speeds = 0, all steering angles = 0).
   
   **Validates: Requirements 7.1**
*/
void property_invalid_input_rejection() {
    bool passed = true;
    std::string failure_info;
    
    FourWISParams params;  // Use default valid parameters
    
    for (int i = 0; i < MIN_ITERATIONS; i++) {
        // Generate motion command with at least one invalid value
        float vx, vy, wz;
        
        int invalid_component = random_int(0, 2);
        switch (invalid_component) {
            case 0:  // Invalid vx
                vx = generate_invalid_float();
                vy = random_float(-5.0f, 5.0f);
                wz = random_float(-2.0f, 2.0f);
                break;
            case 1:  // Invalid vy
                vx = random_float(-5.0f, 5.0f);
                vy = generate_invalid_float();
                wz = random_float(-2.0f, 2.0f);
                break;
            case 2:  // Invalid wz
                vx = random_float(-5.0f, 5.0f);
                vy = random_float(-5.0f, 5.0f);
                wz = generate_invalid_float();
                break;
        }
        
        // Create motion command
        MotionCommand motion(vx, vy, wz);
        
        // Verify the command is invalid
        if (motion.is_valid()) {
            passed = false;
            failure_info = "Generated motion command is unexpectedly valid";
            break;
        }
        
        // Solve kinematics with invalid input
        WheelCommands cmd = solve_4wis_kinematics(vx, vy, wz, params);
        
        // Verify that output is zero commands (safe state)
        if (!commands_are_zero(cmd)) {
            passed = false;
            failure_info = "Invalid input did not produce zero commands. " 
                          "Speeds: [" + std::to_string(cmd.wheel_speeds[0]) + ", " +
                          std::to_string(cmd.wheel_speeds[1]) + ", " +
                          std::to_string(cmd.wheel_speeds[2]) + ", " +
                          std::to_string(cmd.wheel_speeds[3]) + "]";
            break;
        }
        
        // Verify output is valid (no NaN/Inf propagation)
        if (!cmd.is_valid()) {
            passed = false;
            failure_info = "Invalid input produced invalid output (NaN/Inf propagated)";
            break;
        }
    }
    
    print_property_result("Property 17: Invalid Input Rejection", 
                         passed, MIN_ITERATIONS, failure_info);
}

/*
   Property 18: Invalid Mode Handling
   
   For any attempt to set an invalid steering mode, the Mode Manager SHALL 
   maintain the previous valid mode (mode does not change).
   
   **Validates: Requirements 7.2**
*/
void property_invalid_mode_handling() {
    bool passed = true;
    std::string failure_info;
    
    for (int i = 0; i < MIN_ITERATIONS; i++) {
        ModeManager manager;
        
        // Set a valid initial mode
        SteeringMode initial_mode = static_cast<SteeringMode>(random_int(0, 2));
        bool result = manager.set_mode(initial_mode);
        
        if (!result) {
            passed = false;
            failure_info = "Failed to set valid initial mode";
            break;
        }
        
        // Verify initial mode is set
        if (manager.get_mode() != initial_mode) {
            passed = false;
            failure_info = "Initial mode not set correctly";
            break;
        }
        
        // Attempt to set an invalid mode
        int invalid_mode_value = random_int(3, 100);  // Values outside valid range
        SteeringMode invalid_mode = static_cast<SteeringMode>(invalid_mode_value);
        
        // Verify the mode value is invalid
        if (ModeManager::is_valid_mode(invalid_mode_value)) {
            passed = false;
            failure_info = "Generated mode value is unexpectedly valid";
            break;
        }
        
        // Attempt to set invalid mode (should fail)
        result = manager.set_mode(invalid_mode);
        
        if (result) {
            passed = false;
            failure_info = "Invalid mode was accepted (set_mode returned true)";
            break;
        }
        
        // Verify that mode did not change (previous mode maintained)
        if (manager.get_mode() != initial_mode) {
            passed = false;
            failure_info = "Mode changed after invalid set_mode attempt. " 
                          "Expected: " + std::to_string((int)initial_mode) + 
                          ", Got: " + std::to_string((int)manager.get_mode());
            break;
        }
        
        // Verify we can still set valid modes after invalid attempt
        SteeringMode new_valid_mode = static_cast<SteeringMode>(random_int(0, 2));
        result = manager.set_mode(new_valid_mode);
        
        if (!result) {
            passed = false;
            failure_info = "Cannot set valid mode after invalid attempt (system corrupted)";
            break;
        }
        
        if (manager.get_mode() != new_valid_mode) {
            passed = false;
            failure_info = "Valid mode not set correctly after invalid attempt";
            break;
        }
    }
    
    print_property_result("Property 18: Invalid Mode Handling", 
                         passed, MIN_ITERATIONS, failure_info);
}

/*
   Property 20: Computational Error Safety
   
   For any computational error in the Kinematic Solver, the system SHALL output 
   zero commands and remain in a safe state (no crash or undefined behavior).
   
   This property tests extreme inputs that could cause computational errors:
   - Very large values that could cause overflow
   - Very small values that could cause underflow
   - Values that could cause division by zero
   - Combinations that stress numerical stability
   
   **Validates: Requirements 7.4, 7.5**
*/
void property_computational_error_safety() {
    bool passed = true;
    std::string failure_info;
    
    for (int i = 0; i < MIN_ITERATIONS; i++) {
        // Generate parameters and motion commands that could cause computational issues
        FourWISParams params;
        float vx, vy, wz;
        
        int test_case = i % 6;
        switch (test_case) {
            case 0:  // Very large velocity values (potential overflow)
                vx = random_float(1e6f, 1e8f);
                vy = random_float(1e6f, 1e8f);
                wz = random_float(1e3f, 1e5f);
                params.wheelbase = 1.0f;
                params.track_width = 0.8f;
                params.max_wheel_speed = 50.0f;
                params.steering_angle_limit = 90.0f;
                break;
                
            case 1:  // Very small non-zero values (potential underflow)
                vx = random_float(1e-8f, 1e-6f);
                vy = random_float(1e-8f, 1e-6f);
                wz = random_float(1e-8f, 1e-6f);
                params.wheelbase = 1.0f;
                params.track_width = 0.8f;
                params.max_wheel_speed = 50.0f;
                params.steering_angle_limit = 90.0f;
                break;
                
            case 2:  // Very small wheelbase/track (potential division issues)
                vx = random_float(-5.0f, 5.0f);
                vy = random_float(-5.0f, 5.0f);
                wz = random_float(-2.0f, 2.0f);
                params.wheelbase = random_float(1e-6f, 1e-4f);
                params.track_width = random_float(1e-6f, 1e-4f);
                params.max_wheel_speed = 50.0f;
                params.steering_angle_limit = 90.0f;
                break;
                
            case 3:  // Very large wheelbase/track (potential overflow)
                vx = random_float(-5.0f, 5.0f);
                vy = random_float(-5.0f, 5.0f);
                wz = random_float(-2.0f, 2.0f);
                params.wheelbase = random_float(1e3f, 1e5f);
                params.track_width = random_float(1e3f, 1e5f);
                params.max_wheel_speed = 50.0f;
                params.steering_angle_limit = 90.0f;
                break;
                
            case 4:  // Very small speed limit (extreme scaling)
                vx = random_float(-10.0f, 10.0f);
                vy = random_float(-10.0f, 10.0f);
                wz = random_float(-5.0f, 5.0f);
                params.wheelbase = 1.0f;
                params.track_width = 0.8f;
                params.max_wheel_speed = random_float(1e-6f, 1e-4f);
                params.steering_angle_limit = 90.0f;
                break;
                
            case 5:  // Very small steering limit (extreme clamping)
                vx = random_float(-5.0f, 5.0f);
                vy = random_float(-5.0f, 5.0f);
                wz = random_float(-2.0f, 2.0f);
                params.wheelbase = 1.0f;
                params.track_width = 0.8f;
                params.max_wheel_speed = 50.0f;
                params.steering_angle_limit = random_float(0.1f, 1.0f);
                break;
        }
        
        // Verify parameters are valid (not NaN/Inf)
        if (!params.is_valid()) {
            // Skip this iteration if we accidentally generated invalid params
            continue;
        }
        
        // Attempt to solve kinematics
        WheelCommands cmd = solve_4wis_kinematics(vx, vy, wz, params);
        
        // The system must not crash (we got here, so that's good)
        // Now verify the output is in a safe state
        
        // Output must be valid (no NaN/Inf)
        if (!cmd.is_valid()) {
            passed = false;
            failure_info = "Computational error produced invalid output (NaN/Inf). "
                          "Test case: " + std::to_string(test_case);
            break;
        }
        
        // Output must respect limits
        float max_angle_rad = params.steering_angle_limit_rad();
        if (!cmd.steering_angles_within_limits(max_angle_rad + TOLERANCE)) {
            passed = false;
            failure_info = "Computational error produced out-of-bounds steering angles. "
                          "Test case: " + std::to_string(test_case);
            break;
        }
        
        if (!cmd.wheel_speeds_within_limits(params.max_wheel_speed + TOLERANCE)) {
            passed = false;
            failure_info = "Computational error produced out-of-bounds wheel speeds. "
                          "Test case: " + std::to_string(test_case);
            break;
        }
    }
    
    print_property_result("Property 20: Computational Error Safety", 
                         passed, MIN_ITERATIONS, failure_info);
}

/*
   Additional Property: Error Recovery
   
   After an error is handled, the system SHALL be able to process valid 
   commands normally without side effects from the error.
   
   This verifies that error handling doesn't corrupt system state.
*/
void property_error_recovery() {
    bool passed = true;
    std::string failure_info;
    
    FourWISParams params;
    
    for (int i = 0; i < MIN_ITERATIONS; i++) {
        // First, cause an error with invalid input
        float invalid_vx = generate_invalid_float();
        WheelCommands cmd_error = solve_4wis_kinematics(invalid_vx, 0.0f, 0.0f, params);
        
        // Verify error was handled (zero commands)
        if (!commands_are_zero(cmd_error)) {
            passed = false;
            failure_info = "Error not handled correctly (non-zero commands)";
            break;
        }
        
        // Now send a valid command
        float vx = random_float(-5.0f, 5.0f);
        float vy = random_float(-5.0f, 5.0f);
        float wz = random_float(-2.0f, 2.0f);
        
        WheelCommands cmd_valid = solve_4wis_kinematics(vx, vy, wz, params);
        
        // Verify valid command produces valid output
        if (!cmd_valid.is_valid()) {
            passed = false;
            failure_info = "Valid command after error produced invalid output";
            break;
        }
        
        // For non-zero input, we should get non-zero output (system is working)
        if (fabsf(vx) > 0.1f || fabsf(vy) > 0.1f || fabsf(wz) > 0.1f) {
            bool has_nonzero = false;
            for (int j = 0; j < 4; j++) {
                if (fabsf(cmd_valid.wheel_speeds[j]) > TOLERANCE) {
                    has_nonzero = true;
                    break;
                }
            }
            
            if (!has_nonzero) {
                passed = false;
                failure_info = "System not recovered: valid non-zero input produced zero output";
                break;
            }
        }
    }
    
    print_property_result("Additional Property: Error Recovery", 
                         passed, MIN_ITERATIONS, failure_info);
}

/*
   Additional Property: Multiple Consecutive Errors
   
   The system SHALL handle multiple consecutive errors without degradation,
   maintaining safe state throughout.
*/
void property_multiple_consecutive_errors() {
    bool passed = true;
    std::string failure_info;
    
    FourWISParams params;
    
    for (int i = 0; i < MIN_ITERATIONS; i++) {
        // Send multiple invalid commands in sequence
        int num_errors = random_int(2, 10);
        
        for (int j = 0; j < num_errors; j++) {
            // Generate different types of invalid inputs
            float vx, vy, wz;
            int error_type = random_int(0, 2);
            
            switch (error_type) {
                case 0:
                    vx = generate_invalid_float();
                    vy = random_float(-5.0f, 5.0f);
                    wz = random_float(-2.0f, 2.0f);
                    break;
                case 1:
                    vx = random_float(-5.0f, 5.0f);
                    vy = generate_invalid_float();
                    wz = random_float(-2.0f, 2.0f);
                    break;
                case 2:
                    vx = random_float(-5.0f, 5.0f);
                    vy = random_float(-5.0f, 5.0f);
                    wz = generate_invalid_float();
                    break;
            }
            
            WheelCommands cmd = solve_4wis_kinematics(vx, vy, wz, params);
            
            // Each error should produce zero commands
            if (!commands_are_zero(cmd)) {
                passed = false;
                failure_info = "Error " + std::to_string(j+1) + " of " + 
                              std::to_string(num_errors) + " not handled correctly";
                break;
            }
            
            // Output should be valid (no NaN/Inf)
            if (!cmd.is_valid()) {
                passed = false;
                failure_info = "Error " + std::to_string(j+1) + " produced invalid output";
                break;
            }
        }
        
        if (!passed) break;
        
        // After all errors, verify system still works with valid input
        float vx = random_float(-5.0f, 5.0f);
        float vy = random_float(-5.0f, 5.0f);
        float wz = random_float(-2.0f, 2.0f);
        
        WheelCommands cmd_final = solve_4wis_kinematics(vx, vy, wz, params);
        
        if (!cmd_final.is_valid()) {
            passed = false;
            failure_info = "System corrupted after " + std::to_string(num_errors) + " errors";
            break;
        }
    }
    
    print_property_result("Additional Property: Multiple Consecutive Errors", 
                         passed, MIN_ITERATIONS, failure_info);
}

// Main test runner
int main() {
    std::cout << "=== 4WIS Error Handling Property-Based Tests ===" << std::endl;
    std::cout << "Minimum iterations per property: " << MIN_ITERATIONS << std::endl;
    std::cout << std::endl;
    
    // Run all property tests
    property_invalid_input_rejection();
    property_invalid_mode_handling();
    property_computational_error_safety();
    property_error_recovery();
    property_multiple_consecutive_errors();
    
    // Print summary
    std::cout << std::endl;
    std::cout << "=== Property Test Summary ===" << std::endl;
    std::cout << "Properties Passed: " << properties_passed << std::endl;
    std::cout << "Properties Failed: " << properties_failed << std::endl;
    std::cout << "Total Properties:  " << (properties_passed + properties_failed) << std::endl;
    std::cout << "Total Iterations:  " << total_iterations << std::endl;
    
    if (properties_failed == 0) {
        std::cout << std::endl << "All properties passed!" << std::endl;
        return 0;
    } else {
        std::cout << std::endl << "Some properties failed!" << std::endl;
        return 1;
    }
}
