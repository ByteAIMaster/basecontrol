/*
   Unit tests for 4WIS Kinematic Solver
   
   This test file verifies the correctness of the 4WIS kinematic solver
   implementation against the requirements and design specifications.
   
   Test Categories:
   1. Longitudinal motion (forward/backward)
   2. Lateral motion (left/right)
   3. Rotation (zero-radius turn)
   4. Combined motion
   5. Speed limit enforcement
   6. Steering angle limit enforcement
   7. Error handling (NaN, Inf inputs)
   8. Edge cases (zero motion, extreme values)
   
   Compile and run:
   g++ -std=c++11 -o test_kinematic_solver test_kinematic_solver.cpp \
       FourWIS_KinematicSolver.cpp -lm
   ./test_kinematic_solver
*/

#include "FourWIS_KinematicSolver.h"
#include <iostream>
#include <cmath>
#include <iomanip>
#include <limits>

// Test result tracking
int tests_passed = 0;
int tests_failed = 0;

// Helper function to compare floating point values with tolerance
bool float_equal(float a, float b, float tolerance = 0.001f) {
    return fabsf(a - b) < tolerance;
}

// Helper function to print test results
void print_test_result(const char* test_name, bool passed) {
    if (passed) {
        std::cout << "[PASS] " << test_name << std::endl;
        tests_passed++;
    } else {
        std::cout << "[FAIL] " << test_name << std::endl;
        tests_failed++;
    }
}

// Helper function to print wheel commands for debugging
void print_wheel_commands(const WheelCommands& cmd) {
    std::cout << "  Wheel Speeds (rad/s): [";
    for (int i = 0; i < 4; i++) {
        std::cout << std::fixed << std::setprecision(3) << cmd.wheel_speeds[i];
        if (i < 3) std::cout << ", ";
    }
    std::cout << "]" << std::endl;
    
    std::cout << "  Steering Angles (deg): [";
    for (int i = 0; i < 4; i++) {
        std::cout << std::fixed << std::setprecision(1) 
                  << (cmd.steering_angles[i] * 180.0f / M_PI);
        if (i < 3) std::cout << ", ";
    }
    std::cout << "]" << std::endl;
}

// Test 1: Longitudinal motion (forward)
void test_longitudinal_forward() {
    FourWISParams params;
    WheelCommands cmd = solve_4wis_kinematics(1.0f, 0.0f, 0.0f, params);
    
    // All wheels should point forward (0 degrees)
    bool angles_correct = true;
    for (int i = 0; i < 4; i++) {
        if (!float_equal(cmd.steering_angles[i], 0.0f, 0.01f)) {
            angles_correct = false;
        }
    }
    
    // All wheels should have equal speeds
    bool speeds_equal = true;
    for (int i = 1; i < 4; i++) {
        if (!float_equal(cmd.wheel_speeds[i], cmd.wheel_speeds[0], 0.01f)) {
            speeds_equal = false;
        }
    }
    
    // Wheel speeds should be approximately 1.0 m/s
    bool speed_correct = float_equal(cmd.wheel_speeds[0], 1.0f, 0.01f);
    
    bool passed = angles_correct && speeds_equal && speed_correct;
    print_test_result("Longitudinal Forward Motion", passed);
    if (!passed) {
        print_wheel_commands(cmd);
    }
}

// Test 2: Longitudinal motion (backward)
void test_longitudinal_backward() {
    FourWISParams params;
    WheelCommands cmd = solve_4wis_kinematics(-1.0f, 0.0f, 0.0f, params);
    
    // All wheels should point backward (±180 degrees)
    bool angles_correct = true;
    for (int i = 0; i < 4; i++) {
        float angle_deg = cmd.steering_angles[i] * 180.0f / M_PI;
        if (!float_equal(fabsf(angle_deg), 180.0f, 1.0f)) {
            angles_correct = false;
        }
    }
    
    // All wheels should have equal speeds
    bool speeds_equal = true;
    for (int i = 1; i < 4; i++) {
        if (!float_equal(cmd.wheel_speeds[i], cmd.wheel_speeds[0], 0.01f)) {
            speeds_equal = false;
        }
    }
    
    bool passed = angles_correct && speeds_equal;
    print_test_result("Longitudinal Backward Motion", passed);
    if (!passed) {
        print_wheel_commands(cmd);
    }
}

// Test 3: Lateral motion (left)
void test_lateral_left() {
    FourWISParams params;
    WheelCommands cmd = solve_4wis_kinematics(0.0f, 1.0f, 0.0f, params);
    
    // All wheels should point left (90 degrees)
    bool angles_correct = true;
    for (int i = 0; i < 4; i++) {
        float angle_deg = cmd.steering_angles[i] * 180.0f / M_PI;
        if (!float_equal(angle_deg, 90.0f, 1.0f)) {
            angles_correct = false;
        }
    }
    
    // All wheels should have equal speeds
    bool speeds_equal = true;
    for (int i = 1; i < 4; i++) {
        if (!float_equal(cmd.wheel_speeds[i], cmd.wheel_speeds[0], 0.01f)) {
            speeds_equal = false;
        }
    }
    
    bool passed = angles_correct && speeds_equal;
    print_test_result("Lateral Left Motion", passed);
    if (!passed) {
        print_wheel_commands(cmd);
    }
}

// Test 4: Lateral motion (right)
void test_lateral_right() {
    FourWISParams params;
    WheelCommands cmd = solve_4wis_kinematics(0.0f, -1.0f, 0.0f, params);
    
    // All wheels should point right (-90 degrees)
    bool angles_correct = true;
    for (int i = 0; i < 4; i++) {
        float angle_deg = cmd.steering_angles[i] * 180.0f / M_PI;
        if (!float_equal(angle_deg, -90.0f, 1.0f)) {
            angles_correct = false;
        }
    }
    
    // All wheels should have equal speeds
    bool speeds_equal = true;
    for (int i = 1; i < 4; i++) {
        if (!float_equal(cmd.wheel_speeds[i], cmd.wheel_speeds[0], 0.01f)) {
            speeds_equal = false;
        }
    }
    
    bool passed = angles_correct && speeds_equal;
    print_test_result("Lateral Right Motion", passed);
    if (!passed) {
        print_wheel_commands(cmd);
    }
}

// Test 5: Zero-radius turn (counterclockwise)
void test_rotation_ccw() {
    FourWISParams params;
    WheelCommands cmd = solve_4wis_kinematics(0.0f, 0.0f, 1.0f, params);
    
    // Wheels should be tangent to circles around vehicle center
    // Front-left and rear-left should point forward-ish
    // Front-right and rear-right should point backward-ish
    // Speeds should be proportional to distance from center
    
    // Check that speeds are non-zero
    bool speeds_nonzero = true;
    for (int i = 0; i < 4; i++) {
        if (cmd.wheel_speeds[i] < 0.1f) {
            speeds_nonzero = false;
        }
    }
    
    // Check that all wheels have similar speeds (for symmetric vehicle)
    // Distance from center is sqrt((wheelbase/2)^2 + (track_width/2)^2)
    bool speeds_similar = true;
    for (int i = 1; i < 4; i++) {
        if (!float_equal(cmd.wheel_speeds[i], cmd.wheel_speeds[0], 0.1f)) {
            speeds_similar = false;
        }
    }
    
    bool passed = speeds_nonzero && speeds_similar;
    print_test_result("Zero-Radius Turn (CCW)", passed);
    if (!passed) {
        print_wheel_commands(cmd);
    }
}

// Test 6: Combined motion (forward + left)
void test_combined_motion() {
    FourWISParams params;
    WheelCommands cmd = solve_4wis_kinematics(1.0f, 1.0f, 0.0f, params);
    
    // All wheels should point at 45 degrees (forward-left)
    bool angles_correct = true;
    for (int i = 0; i < 4; i++) {
        float angle_deg = cmd.steering_angles[i] * 180.0f / M_PI;
        if (!float_equal(angle_deg, 45.0f, 1.0f)) {
            angles_correct = false;
        }
    }
    
    // All wheels should have equal speeds
    bool speeds_equal = true;
    for (int i = 1; i < 4; i++) {
        if (!float_equal(cmd.wheel_speeds[i], cmd.wheel_speeds[0], 0.01f)) {
            speeds_equal = false;
        }
    }
    
    // Speed should be sqrt(2) ≈ 1.414
    bool speed_correct = float_equal(cmd.wheel_speeds[0], sqrtf(2.0f), 0.01f);
    
    bool passed = angles_correct && speeds_equal && speed_correct;
    print_test_result("Combined Motion (Forward + Left)", passed);
    if (!passed) {
        print_wheel_commands(cmd);
    }
}

// Test 7: Speed limit enforcement
void test_speed_limit() {
    FourWISParams params;
    params.max_wheel_speed = 1.0f;  // Set low speed limit
    
    // Command high speed
    WheelCommands cmd = solve_4wis_kinematics(5.0f, 0.0f, 0.0f, params);
    
    // All wheel speeds should be at or below the limit
    bool within_limit = true;
    for (int i = 0; i < 4; i++) {
        if (cmd.wheel_speeds[i] > params.max_wheel_speed + 0.001f) {
            within_limit = false;
        }
    }
    
    // Speeds should be scaled proportionally (all equal for longitudinal motion)
    bool proportional = true;
    for (int i = 1; i < 4; i++) {
        if (!float_equal(cmd.wheel_speeds[i], cmd.wheel_speeds[0], 0.01f)) {
            proportional = false;
        }
    }
    
    bool passed = within_limit && proportional;
    print_test_result("Speed Limit Enforcement", passed);
    if (!passed) {
        print_wheel_commands(cmd);
    }
}

// Test 8: Steering angle limit enforcement
void test_steering_limit() {
    FourWISParams params;
    params.steering_angle_limit = 45.0f;  // Set 45 degree limit
    
    // Command lateral motion (would normally be 90 degrees)
    WheelCommands cmd = solve_4wis_kinematics(0.0f, 1.0f, 0.0f, params);
    
    // All steering angles should be at or below the limit
    bool within_limit = true;
    float max_angle_rad = params.steering_angle_limit_rad();
    for (int i = 0; i < 4; i++) {
        if (fabsf(cmd.steering_angles[i]) > max_angle_rad + 0.01f) {
            within_limit = false;
        }
    }
    
    bool passed = within_limit;
    print_test_result("Steering Angle Limit Enforcement", passed);
    if (!passed) {
        print_wheel_commands(cmd);
    }
}

// Test 9: Invalid input (NaN)
void test_invalid_nan() {
    FourWISParams params;
    WheelCommands cmd = solve_4wis_kinematics(
        std::numeric_limits<float>::quiet_NaN(), 0.0f, 0.0f, params
    );
    
    // Should return zero commands
    bool all_zero = true;
    for (int i = 0; i < 4; i++) {
        if (cmd.wheel_speeds[i] != 0.0f || cmd.steering_angles[i] != 0.0f) {
            all_zero = false;
        }
    }
    
    bool passed = all_zero;
    print_test_result("Invalid Input (NaN)", passed);
}

// Test 10: Invalid input (Infinity)
void test_invalid_inf() {
    FourWISParams params;
    WheelCommands cmd = solve_4wis_kinematics(
        std::numeric_limits<float>::infinity(), 0.0f, 0.0f, params
    );
    
    // Should return zero commands
    bool all_zero = true;
    for (int i = 0; i < 4; i++) {
        if (cmd.wheel_speeds[i] != 0.0f || cmd.steering_angles[i] != 0.0f) {
            all_zero = false;
        }
    }
    
    bool passed = all_zero;
    print_test_result("Invalid Input (Infinity)", passed);
}

// Test 11: Zero motion
void test_zero_motion() {
    FourWISParams params;
    WheelCommands cmd = solve_4wis_kinematics(0.0f, 0.0f, 0.0f, params);
    
    // All wheel speeds should be zero
    bool speeds_zero = true;
    for (int i = 0; i < 4; i++) {
        if (cmd.wheel_speeds[i] != 0.0f) {
            speeds_zero = false;
        }
    }
    
    bool passed = speeds_zero;
    print_test_result("Zero Motion", passed);
}

// Test 12: Output completeness
void test_output_completeness() {
    FourWISParams params;
    WheelCommands cmd = solve_4wis_kinematics(1.0f, 1.0f, 1.0f, params);
    
    // Should have exactly 4 speeds and 4 angles, all finite
    bool complete = cmd.is_valid();
    
    bool passed = complete;
    print_test_result("Output Completeness", passed);
}

int main() {
    std::cout << "=== 4WIS Kinematic Solver Unit Tests ===" << std::endl;
    std::cout << std::endl;
    
    // Run all tests
    test_longitudinal_forward();
    test_longitudinal_backward();
    test_lateral_left();
    test_lateral_right();
    test_rotation_ccw();
    test_combined_motion();
    test_speed_limit();
    test_steering_limit();
    test_invalid_nan();
    test_invalid_inf();
    test_zero_motion();
    test_output_completeness();
    
    // Print summary
    std::cout << std::endl;
    std::cout << "=== Test Summary ===" << std::endl;
    std::cout << "Passed: " << tests_passed << std::endl;
    std::cout << "Failed: " << tests_failed << std::endl;
    std::cout << "Total:  " << (tests_passed + tests_failed) << std::endl;
    
    return (tests_failed == 0) ? 0 : 1;
}
