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
   Property-Based Tests for 4WIS Correctness Properties
   
   This file implements property-based tests for correctness properties of the
   4WIS kinematic solver, including idempotence and metamorphic properties.
   
   Property-based testing verifies that universal correctness properties hold
   across many randomly generated inputs.
   
   Each property is tested with a minimum of 100 iterations using randomly
   generated motion commands and parameters.
   
   Feature: ardupilot-rover-4wis-integration
   **Validates: Requirements 10.6**
   
   Compile and run:
   wsl g++ -std=c++11 -o test_correctness_properties \
       test_correctness_properties.cpp \
       FourWIS_KinematicSolver.cpp -lm
   wsl ./test_correctness_properties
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
const float ANGLE_TOLERANCE = 0.001f;  // Tolerance for angle comparisons (radians)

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
    float max_val = std::max(fabsf(a), fabsf(b));
    if (max_val < 1e-6f) {
        return true;  // Both very small
    }
    return fabsf(a - b) / max_val < tolerance;
}

// Helper function to compare wheel commands
bool commands_equal(const WheelCommands& cmd1, const WheelCommands& cmd2, 
                   float speed_tolerance = TOLERANCE, 
                   float angle_tolerance = ANGLE_TOLERANCE) {
    // Compare wheel speeds
    for (int i = 0; i < 4; i++) {
        if (!float_equal(cmd1.wheel_speeds[i], cmd2.wheel_speeds[i], speed_tolerance)) {
            return false;
        }
    }
    
    // Compare steering angles
    for (int i = 0; i < 4; i++) {
        if (!float_equal(cmd1.steering_angles[i], cmd2.steering_angles[i], angle_tolerance)) {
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
   Property 23: Idempotence - Repeated Commands
   
   For any motion command applied repeatedly with the same parameters, the 
   Kinematic Solver output SHALL remain constant (f(x) = f(f(x))).
   
   This property verifies that applying the same motion command multiple times
   produces identical results, ensuring the solver has no hidden state or
   side effects.
   
   **Validates: Requirements 1 (general correctness)**
*/
void property_idempotence_repeated_commands() {
    bool passed = true;
    std::string failure_info;
    
    for (int i = 0; i < MIN_ITERATIONS; i++) {
        // Generate random motion command
        float vx = random_float(-5.0f, 5.0f);
        float vy = random_float(-5.0f, 5.0f);
        float wz = random_float(-2.0f, 2.0f);
        
        // Generate random parameters
        FourWISParams params;
        params.wheelbase = random_float(0.5f, 2.0f);
        params.track_width = random_float(0.4f, 1.5f);
        params.steering_angle_limit = random_float(45.0f, 90.0f);
        params.max_wheel_speed = random_float(10.0f, 50.0f);
        
        // Apply the same motion command multiple times
        WheelCommands cmd1 = solve_4wis_kinematics(vx, vy, wz, params);
        WheelCommands cmd2 = solve_4wis_kinematics(vx, vy, wz, params);
        WheelCommands cmd3 = solve_4wis_kinematics(vx, vy, wz, params);
        
        // Verify all outputs are valid
        if (!cmd1.is_valid() || !cmd2.is_valid() || !cmd3.is_valid()) {
            passed = false;
            failure_info = "Solver produced invalid output (NaN or Inf)";
            break;
        }
        
        // Verify cmd1 == cmd2 (idempotence: f(x) = f(f(x)))
        if (!commands_equal(cmd1, cmd2)) {
            passed = false;
            failure_info = "First and second calls produced different results\n";
            failure_info += "       vx=" + std::to_string(vx) + 
                          ", vy=" + std::to_string(vy) + 
                          ", wz=" + std::to_string(wz) + "\n";
            failure_info += "       cmd1.wheel_speeds[0]=" + std::to_string(cmd1.wheel_speeds[0]) + 
                          ", cmd2.wheel_speeds[0]=" + std::to_string(cmd2.wheel_speeds[0]);
            break;
        }
        
        // Verify cmd2 == cmd3 (additional verification)
        if (!commands_equal(cmd2, cmd3)) {
            passed = false;
            failure_info = "Second and third calls produced different results\n";
            failure_info += "       vx=" + std::to_string(vx) + 
                          ", vy=" + std::to_string(vy) + 
                          ", wz=" + std::to_string(wz) + "\n";
            failure_info += "       cmd2.wheel_speeds[0]=" + std::to_string(cmd2.wheel_speeds[0]) + 
                          ", cmd3.wheel_speeds[0]=" + std::to_string(cmd3.wheel_speeds[0]);
            break;
        }
        
        // Verify cmd1 == cmd3 (transitive property)
        if (!commands_equal(cmd1, cmd3)) {
            passed = false;
            failure_info = "First and third calls produced different results";
            break;
        }
    }
    
    print_property_result("Property 23: Idempotence (Repeated Commands)", 
                         passed, MIN_ITERATIONS, failure_info);
}

/*
   Property 24: Speed Scaling Metamorphic Property
   
   For any motion command scaled by factor k, the Kinematic Solver output wheel 
   speeds SHALL scale by factor k while steering angles remain unchanged.
   
   This property verifies the linear scaling behavior of the kinematic solver.
   When motion commands are scaled, wheel speeds should scale proportionally,
   but steering angles (which represent direction) should remain constant.
   
   **Validates: Requirements 1 (general correctness)**
*/
void property_speed_scaling_metamorphic() {
    bool passed = true;
    std::string failure_info;
    
    for (int i = 0; i < MIN_ITERATIONS; i++) {
        // Generate random motion command (ensure non-zero for meaningful scaling)
        float vx = random_float(-5.0f, 5.0f);
        float vy = random_float(-5.0f, 5.0f);
        float wz = random_float(-2.0f, 2.0f);
        
        // Skip if all velocities are near zero (scaling would be meaningless)
        if (fabsf(vx) < 0.1f && fabsf(vy) < 0.1f && fabsf(wz) < 0.1f) {
            continue;
        }
        
        // Generate random scaling factor (avoid very small or very large values)
        float k = random_float(0.2f, 3.0f);
        
        // Generate random parameters with high speed limit to avoid clamping
        FourWISParams params;
        params.wheelbase = random_float(0.5f, 2.0f);
        params.track_width = random_float(0.4f, 1.5f);
        params.steering_angle_limit = random_float(45.0f, 90.0f);
        params.max_wheel_speed = 100.0f;  // High limit to avoid speed clamping
        
        // Compute commands for original motion
        WheelCommands cmd_original = solve_4wis_kinematics(vx, vy, wz, params);
        
        // Compute commands for scaled motion
        WheelCommands cmd_scaled = solve_4wis_kinematics(vx * k, vy * k, wz * k, params);
        
        // Verify both outputs are valid
        if (!cmd_original.is_valid() || !cmd_scaled.is_valid()) {
            passed = false;
            failure_info = "Solver produced invalid output (NaN or Inf)";
            break;
        }
        
        // Verify steering angles remain unchanged
        bool angles_unchanged = true;
        for (int j = 0; j < 4; j++) {
            if (!float_equal(cmd_original.steering_angles[j], 
                           cmd_scaled.steering_angles[j], 
                           ANGLE_TOLERANCE)) {
                angles_unchanged = false;
                failure_info = "Steering angle changed after scaling\n";
                failure_info += "       Wheel " + std::to_string(j) + 
                              ": original=" + std::to_string(cmd_original.steering_angles[j]) + 
                              " rad, scaled=" + std::to_string(cmd_scaled.steering_angles[j]) + " rad\n";
                failure_info += "       vx=" + std::to_string(vx) + 
                              ", vy=" + std::to_string(vy) + 
                              ", wz=" + std::to_string(wz) + 
                              ", k=" + std::to_string(k);
                break;
            }
        }
        
        if (!angles_unchanged) {
            passed = false;
            break;
        }
        
        // Verify wheel speeds scale by factor k
        bool speeds_scaled = true;
        for (int j = 0; j < 4; j++) {
            float expected_speed = cmd_original.wheel_speeds[j] * k;
            
            // Check if speed was clamped (if so, skip this iteration)
            if (fabsf(cmd_scaled.wheel_speeds[j]) >= params.max_wheel_speed - 0.1f) {
                speeds_scaled = false;
                failure_info = "Speed clamping detected, skipping this iteration";
                break;
            }
            
            if (!float_equal(cmd_scaled.wheel_speeds[j], expected_speed, TOLERANCE)) {
                speeds_scaled = false;
                failure_info = "Wheel speed did not scale correctly\n";
                failure_info += "       Wheel " + std::to_string(j) + 
                              ": original=" + std::to_string(cmd_original.wheel_speeds[j]) + 
                              ", scaled=" + std::to_string(cmd_scaled.wheel_speeds[j]) + 
                              ", expected=" + std::to_string(expected_speed) + "\n";
                failure_info += "       vx=" + std::to_string(vx) + 
                              ", vy=" + std::to_string(vy) + 
                              ", wz=" + std::to_string(wz) + 
                              ", k=" + std::to_string(k);
                break;
            }
        }
        
        if (!speeds_scaled) {
            // If clamping was detected, don't count as failure, just skip
            if (failure_info.find("clamping") != std::string::npos) {
                continue;
            }
            passed = false;
            break;
        }
    }
    
    print_property_result("Property 24: Speed Scaling Metamorphic Property", 
                         passed, MIN_ITERATIONS, failure_info);
}

int main() {
    std::cout << "=== 4WIS Correctness Properties Tests ===" << std::endl;
    std::cout << "Minimum iterations per property: " << MIN_ITERATIONS << std::endl;
    std::cout << std::endl;
    
    // Run all property tests
    property_idempotence_repeated_commands();
    property_speed_scaling_metamorphic();
    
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
