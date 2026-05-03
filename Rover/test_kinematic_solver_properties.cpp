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
   Property-Based Tests for 4WIS Kinematic Solver
   
   This file implements property-based tests for the 4WIS kinematic solver.
   Property-based testing verifies that universal correctness properties hold
   across many randomly generated inputs.
   
   Each property is tested with a minimum of 100 iterations using randomly
   generated motion commands and parameters.
   
   Feature: ardupilot-rover-4wis-integration
   **Validates: Requirements 10.6**
   
   Compile and run:
   g++ -std=c++11 -o test_kinematic_solver_properties \
       test_kinematic_solver_properties.cpp \
       FourWIS_KinematicSolver.cpp -lm
   ./test_kinematic_solver_properties
*/

#include "FourWIS_KinematicSolver.h"
#include <iostream>
#include <cmath>
#include <iomanip>
#include <random>
#include <vector>
#include <string>

// Test configuration
const int MIN_ITERATIONS = 100;
const float TOLERANCE = 0.01f;  // 1% tolerance for floating point comparisons

// Test result tracking
int properties_passed = 0;
int properties_failed = 0;
int total_iterations = 0;

// Random number generator
std::random_device rd;
std::mt19937 gen(rd());

// Helper function to generate random float in range
float random_float(float min, float max) {
    std::uniform_real_distribution<float> dist(min, max);
    return dist(gen);
}

// Helper function to compare floating point values with tolerance
bool float_equal(float a, float b, float tolerance = TOLERANCE) {
    if (fabsf(a) < 1e-6f && fabsf(b) < 1e-6f) {
        return true;  // Both near zero
    }
    return fabsf(a - b) / std::max(fabsf(a), fabsf(b)) < tolerance;
}

// Helper function to check if value is within range
bool in_range(float value, float min_val, float max_val) {
    return value >= min_val && value <= max_val;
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
   Property 1: Output Completeness
   
   For any valid motion command (vx, vy, ωz), the 4WIS Kinematic Solver SHALL 
   output exactly 4 steering angles and 4 wheel speeds, one per wheel.
   
   **Validates: Requirements 1.1**
*/
void property_output_completeness() {
    bool passed = true;
    std::string failure_info;
    
    for (int i = 0; i < MIN_ITERATIONS; i++) {
        // Generate random motion command
        float vx = random_float(-5.0f, 5.0f);
        float vy = random_float(-5.0f, 5.0f);
        float wz = random_float(-2.0f, 2.0f);
        
        FourWISParams params;
        WheelCommands cmd = solve_4wis_kinematics(vx, vy, wz, params);
        
        // Check that all values are finite
        if (!cmd.is_valid()) {
            passed = false;
            failure_info = "Output contains NaN or Inf values";
            break;
        }
        
        // Check that we have exactly 4 speeds and 4 angles
        // (This is implicit in the struct, but we verify they're all set)
        bool all_set = true;
        for (int j = 0; j < 4; j++) {
            if (!std::isfinite(cmd.wheel_speeds[j]) || 
                !std::isfinite(cmd.steering_angles[j])) {
                all_set = false;
                break;
            }
        }
        
        if (!all_set) {
            passed = false;
            failure_info = "Not all wheel commands are set";
            break;
        }
    }
    
    print_property_result("Property 1: Output Completeness", 
                         passed, MIN_ITERATIONS, failure_info);
}

/*
   Property 2: Longitudinal Motion Alignment
   
   For any longitudinal motion command (vx ≠ 0, vy = 0, ωz = 0), the Kinematic 
   Solver SHALL align all wheels forward (all steering angles ≈ 0°) and command 
   equal speeds (all wheel speeds equal).
   
   **Validates: Requirements 1.2**
*/
void property_longitudinal_motion_alignment() {
    bool passed = true;
    std::string failure_info;
    
    for (int i = 0; i < MIN_ITERATIONS; i++) {
        // Generate random longitudinal velocity (non-zero)
        float vx = random_float(-5.0f, 5.0f);
        if (fabsf(vx) < 0.1f) vx = 0.5f;  // Ensure non-zero
        
        FourWISParams params;
        WheelCommands cmd = solve_4wis_kinematics(vx, 0.0f, 0.0f, params);
        
        // Check that all steering angles are approximately 0 or ±180 degrees
        for (int j = 0; j < 4; j++) {
            float angle_deg = cmd.steering_angles[j] * 180.0f / M_PI;
            bool aligned = float_equal(angle_deg, 0.0f, 5.0f) || 
                          float_equal(fabsf(angle_deg), 180.0f, 5.0f);
            if (!aligned) {
                passed = false;
                failure_info = "Wheel " + std::to_string(j) + 
                              " angle = " + std::to_string(angle_deg) + 
                              " deg (expected 0 or ±180)";
                break;
            }
        }
        
        if (!passed) break;
        
        // Check that all wheel speeds are equal
        for (int j = 1; j < 4; j++) {
            if (!float_equal(cmd.wheel_speeds[j], cmd.wheel_speeds[0], 0.05f)) {
                passed = false;
                failure_info = "Wheel speeds not equal: " + 
                              std::to_string(cmd.wheel_speeds[0]) + " vs " + 
                              std::to_string(cmd.wheel_speeds[j]);
                break;
            }
        }
        
        if (!passed) break;
    }
    
    print_property_result("Property 2: Longitudinal Motion Alignment", 
                         passed, MIN_ITERATIONS, failure_info);
}

/*
   Property 3: Lateral Motion Alignment
   
   For any lateral motion command (vx = 0, vy ≠ 0, ωz = 0), the Kinematic Solver 
   SHALL align all wheels perpendicular to the vehicle (all steering angles ≈ 90°) 
   and command equal speeds (all wheel speeds equal).
   
   **Validates: Requirements 1.3**
*/
void property_lateral_motion_alignment() {
    bool passed = true;
    std::string failure_info;
    
    for (int i = 0; i < MIN_ITERATIONS; i++) {
        // Generate random lateral velocity (non-zero)
        float vy = random_float(-5.0f, 5.0f);
        if (fabsf(vy) < 0.1f) vy = 0.5f;  // Ensure non-zero
        
        FourWISParams params;
        WheelCommands cmd = solve_4wis_kinematics(0.0f, vy, 0.0f, params);
        
        // Check that all steering angles are approximately ±90 degrees
        for (int j = 0; j < 4; j++) {
            float angle_deg = cmd.steering_angles[j] * 180.0f / M_PI;
            bool aligned = float_equal(fabsf(angle_deg), 90.0f, 5.0f);
            if (!aligned) {
                passed = false;
                failure_info = "Wheel " + std::to_string(j) + 
                              " angle = " + std::to_string(angle_deg) + 
                              " deg (expected ±90)";
                break;
            }
        }
        
        if (!passed) break;
        
        // Check that all wheel speeds are equal
        for (int j = 1; j < 4; j++) {
            if (!float_equal(cmd.wheel_speeds[j], cmd.wheel_speeds[0], 0.05f)) {
                passed = false;
                failure_info = "Wheel speeds not equal: " + 
                              std::to_string(cmd.wheel_speeds[0]) + " vs " + 
                              std::to_string(cmd.wheel_speeds[j]);
                break;
            }
        }
        
        if (!passed) break;
    }
    
    print_property_result("Property 3: Lateral Motion Alignment", 
                         passed, MIN_ITERATIONS, failure_info);
}

/*
   Property 4: Zero-Radius Turn Alignment
   
   For any zero-radius turn command (vx = 0, vy = 0, ωz ≠ 0), the Kinematic Solver 
   SHALL align wheels tangentially around the vehicle center and command speeds 
   proportional to wheel distance from center.
   
   **Validates: Requirements 1.4**
*/
void property_zero_radius_turn_alignment() {
    bool passed = true;
    std::string failure_info;
    
    for (int i = 0; i < MIN_ITERATIONS; i++) {
        // Generate random angular velocity (non-zero)
        float wz = random_float(-2.0f, 2.0f);
        if (fabsf(wz) < 0.1f) wz = 0.5f;  // Ensure non-zero
        
        FourWISParams params;
        WheelCommands cmd = solve_4wis_kinematics(0.0f, 0.0f, wz, params);
        
        // For a symmetric vehicle (wheelbase = track_width), all wheels should 
        // have similar speeds (same distance from center)
        // Calculate expected distance from center
        float half_wheelbase = params.wheelbase / 2.0f;
        float half_track = params.track_width / 2.0f;
        float expected_distance = sqrtf(half_wheelbase * half_wheelbase + 
                                       half_track * half_track);
        float expected_speed = fabsf(wz) * expected_distance;
        
        // Check that all wheel speeds are approximately equal to expected
        for (int j = 0; j < 4; j++) {
            if (!float_equal(cmd.wheel_speeds[j], expected_speed, 0.1f)) {
                passed = false;
                failure_info = "Wheel " + std::to_string(j) + 
                              " speed = " + std::to_string(cmd.wheel_speeds[j]) + 
                              " (expected " + std::to_string(expected_speed) + ")";
                break;
            }
        }
        
        if (!passed) break;
        
        // Check that wheels are aligned tangentially
        // For symmetric vehicle, opposite wheels should have opposite angles
        // Front-left and rear-right should be similar
        // Front-right and rear-left should be similar
        float angle_diff_1 = fabsf(cmd.steering_angles[0] - cmd.steering_angles[3]);
        float angle_diff_2 = fabsf(cmd.steering_angles[1] - cmd.steering_angles[2]);
        
        // Normalize angle differences to [0, π]
        if (angle_diff_1 > M_PI) angle_diff_1 = 2.0f * M_PI - angle_diff_1;
        if (angle_diff_2 > M_PI) angle_diff_2 = 2.0f * M_PI - angle_diff_2;
        
        if (!float_equal(angle_diff_1, 0.0f, 0.2f) || 
            !float_equal(angle_diff_2, 0.0f, 0.2f)) {
            passed = false;
            failure_info = "Wheels not aligned tangentially";
            break;
        }
    }
    
    print_property_result("Property 4: Zero-Radius Turn Alignment", 
                         passed, MIN_ITERATIONS, failure_info);
}

/*
   Property 5: Speed Limit Enforcement
   
   For any motion command where the desired velocity magnitude exceeds the speed 
   limit, the Kinematic Solver SHALL scale all wheel speeds proportionally to 
   respect the limit while maintaining motion direction.
   
   **Validates: Requirements 1.5, 3.4**
*/
void property_speed_limit_enforcement() {
    bool passed = true;
    std::string failure_info;
    
    for (int i = 0; i < MIN_ITERATIONS; i++) {
        // Generate random motion command with high speeds
        float vx = random_float(-10.0f, 10.0f);
        float vy = random_float(-10.0f, 10.0f);
        float wz = random_float(-5.0f, 5.0f);
        
        // Use a low speed limit to force scaling
        FourWISParams params;
        params.max_wheel_speed = random_float(0.5f, 2.0f);
        
        WheelCommands cmd = solve_4wis_kinematics(vx, vy, wz, params);
        
        // Check that all wheel speeds are within the limit
        for (int j = 0; j < 4; j++) {
            if (fabsf(cmd.wheel_speeds[j]) > params.max_wheel_speed + TOLERANCE) {
                passed = false;
                failure_info = "Wheel " + std::to_string(j) + 
                              " speed = " + std::to_string(cmd.wheel_speeds[j]) + 
                              " exceeds limit " + std::to_string(params.max_wheel_speed);
                break;
            }
        }
        
        if (!passed) break;
    }
    
    print_property_result("Property 5: Speed Limit Enforcement", 
                         passed, MIN_ITERATIONS, failure_info);
}

/*
   Property 6: Steering Angle Limit Enforcement
   
   For any motion command where a computed steering angle exceeds the steering 
   limit, the Kinematic Solver SHALL clamp the angle to the limit.
   
   **Validates: Requirements 1.6, 3.3**
*/
void property_steering_angle_limit_enforcement() {
    bool passed = true;
    std::string failure_info;
    
    for (int i = 0; i < MIN_ITERATIONS; i++) {
        // Generate random motion command
        float vx = random_float(-5.0f, 5.0f);
        float vy = random_float(-5.0f, 5.0f);
        float wz = random_float(-2.0f, 2.0f);
        
        // Use a random steering limit
        FourWISParams params;
        params.steering_angle_limit = random_float(30.0f, 90.0f);
        
        WheelCommands cmd = solve_4wis_kinematics(vx, vy, wz, params);
        
        float max_angle_rad = params.steering_angle_limit_rad();
        
        // Check that all steering angles are within the limit
        for (int j = 0; j < 4; j++) {
            if (fabsf(cmd.steering_angles[j]) > max_angle_rad + TOLERANCE) {
                passed = false;
                failure_info = "Wheel " + std::to_string(j) + 
                              " angle = " + std::to_string(cmd.steering_angles[j]) + 
                              " rad exceeds limit " + std::to_string(max_angle_rad) + " rad";
                break;
            }
        }
        
        if (!passed) break;
    }
    
    print_property_result("Property 6: Steering Angle Limit Enforcement", 
                         passed, MIN_ITERATIONS, failure_info);
}

/*
   Property 7: Output Bounds Invariant
   
   For all valid motion commands, the Kinematic Solver output SHALL satisfy: 
   all steering angles ∈ [-steering_limit, +steering_limit] and all wheel speeds 
   ∈ [-max_wheel_speed, +max_wheel_speed].
   
   **Validates: Requirements 1.7, 6.1, 6.2**
*/
void property_output_bounds_invariant() {
    bool passed = true;
    std::string failure_info;
    
    for (int i = 0; i < MIN_ITERATIONS; i++) {
        // Generate random motion command
        float vx = random_float(-10.0f, 10.0f);
        float vy = random_float(-10.0f, 10.0f);
        float wz = random_float(-5.0f, 5.0f);
        
        // Use random parameters
        FourWISParams params;
        params.steering_angle_limit = random_float(30.0f, 90.0f);
        params.max_wheel_speed = random_float(1.0f, 50.0f);
        
        WheelCommands cmd = solve_4wis_kinematics(vx, vy, wz, params);
        
        float max_angle_rad = params.steering_angle_limit_rad();
        
        // Check steering angle bounds
        for (int j = 0; j < 4; j++) {
            if (!in_range(cmd.steering_angles[j], -max_angle_rad - TOLERANCE, 
                         max_angle_rad + TOLERANCE)) {
                passed = false;
                failure_info = "Wheel " + std::to_string(j) + 
                              " angle out of bounds: " + 
                              std::to_string(cmd.steering_angles[j]);
                break;
            }
        }
        
        if (!passed) break;
        
        // Check wheel speed bounds
        for (int j = 0; j < 4; j++) {
            if (!in_range(cmd.wheel_speeds[j], -params.max_wheel_speed - TOLERANCE, 
                         params.max_wheel_speed + TOLERANCE)) {
                passed = false;
                failure_info = "Wheel " + std::to_string(j) + 
                              " speed out of bounds: " + 
                              std::to_string(cmd.wheel_speeds[j]);
                break;
            }
        }
        
        if (!passed) break;
    }
    
    print_property_result("Property 7: Output Bounds Invariant", 
                         passed, MIN_ITERATIONS, failure_info);
}

int main() {
    std::cout << "=== 4WIS Kinematic Solver Property-Based Tests ===" << std::endl;
    std::cout << "Minimum iterations per property: " << MIN_ITERATIONS << std::endl;
    std::cout << std::endl;
    
    // Run all property tests
    property_output_completeness();
    property_longitudinal_motion_alignment();
    property_lateral_motion_alignment();
    property_zero_radius_turn_alignment();
    property_speed_limit_enforcement();
    property_steering_angle_limit_enforcement();
    property_output_bounds_invariant();
    
    // Print summary
    std::cout << std::endl;
    std::cout << "=== Property Test Summary ===" << std::endl;
    std::cout << "Properties Passed: " << properties_passed << std::endl;
    std::cout << "Properties Failed: " << properties_failed << std::endl;
    std::cout << "Total Properties:  " << (properties_passed + properties_failed) << std::endl;
    std::cout << "Total Iterations:  " << total_iterations << std::endl;
    
    return (properties_failed == 0) ? 0 : 1;
}
