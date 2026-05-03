/*
   Unit tests for 4WIS Data Structures
   
   Tests validation methods and basic functionality of:
   - MotionCommand
   - WheelCommands
   - FourWISParams
*/

#include "FourWIS_DataStructures.h"
#include <cstdio>
#include <cmath>
#include <cassert>

// Test helper macros
#define TEST_ASSERT(condition, message) \
    if (!(condition)) { \
        printf("FAIL: %s\n", message); \
        return false; \
    }

#define TEST_ASSERT_FLOAT_EQUAL(a, b, epsilon, message) \
    if (fabsf((a) - (b)) > (epsilon)) { \
        printf("FAIL: %s (expected %.6f, got %.6f)\n", message, (float)(b), (float)(a)); \
        return false; \
    }

// MotionCommand Tests
bool test_motion_command_default_constructor() {
    MotionCommand cmd;
    TEST_ASSERT(cmd.vx == 0.0f, "Default vx should be 0");
    TEST_ASSERT(cmd.vy == 0.0f, "Default vy should be 0");
    TEST_ASSERT(cmd.wz == 0.0f, "Default wz should be 0");
    TEST_ASSERT(cmd.timestamp == 0, "Default timestamp should be 0");
    TEST_ASSERT(cmd.is_valid(), "Default command should be valid");
    TEST_ASSERT(cmd.is_zero(), "Default command should be zero");
    printf("PASS: MotionCommand default constructor\n");
    return true;
}

bool test_motion_command_parameterized_constructor() {
    MotionCommand cmd(1.5f, -0.5f, 0.3f, 1000);
    TEST_ASSERT_FLOAT_EQUAL(cmd.vx, 1.5f, 0.001f, "vx should be 1.5");
    TEST_ASSERT_FLOAT_EQUAL(cmd.vy, -0.5f, 0.001f, "vy should be -0.5");
    TEST_ASSERT_FLOAT_EQUAL(cmd.wz, 0.3f, 0.001f, "wz should be 0.3");
    TEST_ASSERT(cmd.timestamp == 1000, "timestamp should be 1000");
    TEST_ASSERT(cmd.is_valid(), "Command should be valid");
    TEST_ASSERT(!cmd.is_zero(), "Command should not be zero");
    printf("PASS: MotionCommand parameterized constructor\n");
    return true;
}

bool test_motion_command_validation() {
    // Valid command
    MotionCommand valid_cmd(1.0f, 2.0f, 0.5f);
    TEST_ASSERT(valid_cmd.is_valid(), "Valid command should pass validation");
    
    // Invalid command with NaN
    MotionCommand nan_cmd(NAN, 1.0f, 0.5f);
    TEST_ASSERT(!nan_cmd.is_valid(), "Command with NaN should fail validation");
    
    // Invalid command with Inf
    MotionCommand inf_cmd(1.0f, INFINITY, 0.5f);
    TEST_ASSERT(!inf_cmd.is_valid(), "Command with Inf should fail validation");
    
    printf("PASS: MotionCommand validation\n");
    return true;
}

bool test_motion_command_velocity_magnitude() {
    MotionCommand cmd(3.0f, 4.0f, 0.0f);
    float mag = cmd.velocity_magnitude();
    TEST_ASSERT_FLOAT_EQUAL(mag, 5.0f, 0.001f, "Velocity magnitude should be 5.0 (3-4-5 triangle)");
    printf("PASS: MotionCommand velocity magnitude\n");
    return true;
}

// WheelCommands Tests
bool test_wheel_commands_default_constructor() {
    WheelCommands cmds;
    for (int i = 0; i < 4; i++) {
        TEST_ASSERT(cmds.wheel_speeds[i] == 0.0f, "Default wheel speed should be 0");
        TEST_ASSERT(cmds.steering_angles[i] == 0.0f, "Default steering angle should be 0");
    }
    TEST_ASSERT(cmds.is_valid(), "Default commands should be valid");
    printf("PASS: WheelCommands default constructor\n");
    return true;
}

bool test_wheel_commands_validation() {
    WheelCommands valid_cmds;
    valid_cmds.wheel_speeds[0] = 10.0f;
    valid_cmds.steering_angles[0] = 0.5f;
    TEST_ASSERT(valid_cmds.is_valid(), "Valid commands should pass validation");
    
    WheelCommands nan_cmds;
    nan_cmds.wheel_speeds[2] = NAN;
    TEST_ASSERT(!nan_cmds.is_valid(), "Commands with NaN should fail validation");
    
    WheelCommands inf_cmds;
    inf_cmds.steering_angles[3] = INFINITY;
    TEST_ASSERT(!inf_cmds.is_valid(), "Commands with Inf should fail validation");
    
    printf("PASS: WheelCommands validation\n");
    return true;
}

bool test_wheel_commands_steering_angle_limits() {
    WheelCommands cmds;
    float max_angle = M_PI / 2.0f; // 90 degrees in radians
    
    // Within limits
    for (int i = 0; i < 4; i++) {
        cmds.steering_angles[i] = (M_PI / 4.0f); // 45 degrees
    }
    TEST_ASSERT(cmds.steering_angles_within_limits(max_angle), "Angles within limits should pass");
    
    // Exceeds limits
    cmds.steering_angles[1] = M_PI; // 180 degrees
    TEST_ASSERT(!cmds.steering_angles_within_limits(max_angle), "Angles exceeding limits should fail");
    
    printf("PASS: WheelCommands steering angle limits\n");
    return true;
}

bool test_wheel_commands_speed_limits() {
    WheelCommands cmds;
    float max_speed = 50.0f; // rad/s
    
    // Within limits
    for (int i = 0; i < 4; i++) {
        cmds.wheel_speeds[i] = 25.0f;
    }
    TEST_ASSERT(cmds.wheel_speeds_within_limits(max_speed), "Speeds within limits should pass");
    
    // Exceeds limits
    cmds.wheel_speeds[2] = 75.0f;
    TEST_ASSERT(!cmds.wheel_speeds_within_limits(max_speed), "Speeds exceeding limits should fail");
    
    printf("PASS: WheelCommands speed limits\n");
    return true;
}

bool test_wheel_commands_set_zero() {
    WheelCommands cmds;
    // Set some non-zero values
    for (int i = 0; i < 4; i++) {
        cmds.wheel_speeds[i] = 10.0f;
        cmds.steering_angles[i] = 0.5f;
    }
    
    // Reset to zero
    cmds.set_zero();
    
    for (int i = 0; i < 4; i++) {
        TEST_ASSERT(cmds.wheel_speeds[i] == 0.0f, "Wheel speed should be zero after set_zero");
        TEST_ASSERT(cmds.steering_angles[i] == 0.0f, "Steering angle should be zero after set_zero");
    }
    
    printf("PASS: WheelCommands set_zero\n");
    return true;
}

// FourWISParams Tests
bool test_four_wis_params_default_constructor() {
    FourWISParams params;
    TEST_ASSERT_FLOAT_EQUAL(params.steering_angle_limit, 90.0f, 0.001f, "Default steering limit should be 90 degrees");
    TEST_ASSERT_FLOAT_EQUAL(params.max_wheel_speed, 50.0f, 0.001f, "Default max speed should be 50 rad/s");
    TEST_ASSERT_FLOAT_EQUAL(params.wheelbase, 1.0f, 0.001f, "Default wheelbase should be 1.0 m");
    TEST_ASSERT_FLOAT_EQUAL(params.track_width, 0.8f, 0.001f, "Default track width should be 0.8 m");
    TEST_ASSERT(params.is_valid(), "Default params should be valid");
    printf("PASS: FourWISParams default constructor\n");
    return true;
}

bool test_four_wis_params_parameterized_constructor() {
    FourWISParams params(45.0f, 30.0f, 1.2f, 0.9f);
    TEST_ASSERT_FLOAT_EQUAL(params.steering_angle_limit, 45.0f, 0.001f, "Steering limit should be 45 degrees");
    TEST_ASSERT_FLOAT_EQUAL(params.max_wheel_speed, 30.0f, 0.001f, "Max speed should be 30 rad/s");
    TEST_ASSERT_FLOAT_EQUAL(params.wheelbase, 1.2f, 0.001f, "Wheelbase should be 1.2 m");
    TEST_ASSERT_FLOAT_EQUAL(params.track_width, 0.9f, 0.001f, "Track width should be 0.9 m");
    TEST_ASSERT(params.is_valid(), "Params should be valid");
    printf("PASS: FourWISParams parameterized constructor\n");
    return true;
}

bool test_four_wis_params_validation() {
    // Valid params
    FourWISParams valid_params(90.0f, 50.0f, 1.0f, 0.8f);
    TEST_ASSERT(valid_params.is_valid(), "Valid params should pass validation");
    
    // Invalid steering angle (negative)
    FourWISParams neg_steer(-10.0f, 50.0f, 1.0f, 0.8f);
    TEST_ASSERT(!neg_steer.is_valid(), "Negative steering angle should fail validation");
    
    // Invalid steering angle (too large)
    FourWISParams large_steer(200.0f, 50.0f, 1.0f, 0.8f);
    TEST_ASSERT(!large_steer.is_valid(), "Steering angle > 180 should fail validation");
    
    // Invalid speed (negative)
    FourWISParams neg_speed(90.0f, -10.0f, 1.0f, 0.8f);
    TEST_ASSERT(!neg_speed.is_valid(), "Negative speed should fail validation");
    
    // Invalid wheelbase (zero)
    FourWISParams zero_wb(90.0f, 50.0f, 0.0f, 0.8f);
    TEST_ASSERT(!zero_wb.is_valid(), "Zero wheelbase should fail validation");
    
    // Invalid track width (negative)
    FourWISParams neg_tw(90.0f, 50.0f, 1.0f, -0.5f);
    TEST_ASSERT(!neg_tw.is_valid(), "Negative track width should fail validation");
    
    // Invalid with NaN
    FourWISParams nan_params(NAN, 50.0f, 1.0f, 0.8f);
    TEST_ASSERT(!nan_params.is_valid(), "Params with NaN should fail validation");
    
    printf("PASS: FourWISParams validation\n");
    return true;
}

bool test_four_wis_params_angle_conversion() {
    FourWISParams params;
    params.steering_angle_limit = 90.0f;
    
    float rad = params.steering_angle_limit_rad();
    TEST_ASSERT_FLOAT_EQUAL(rad, M_PI / 2.0f, 0.001f, "90 degrees should convert to π/2 radians");
    
    params.set_steering_angle_limit_rad(M_PI / 4.0f);
    TEST_ASSERT_FLOAT_EQUAL(params.steering_angle_limit, 45.0f, 0.001f, "π/4 radians should convert to 45 degrees");
    
    printf("PASS: FourWISParams angle conversion\n");
    return true;
}

// Main test runner
int main() {
    printf("Running 4WIS Data Structures Unit Tests\n");
    printf("========================================\n\n");
    
    int passed = 0;
    int total = 0;
    
    // MotionCommand tests
    total++; if (test_motion_command_default_constructor()) passed++;
    total++; if (test_motion_command_parameterized_constructor()) passed++;
    total++; if (test_motion_command_validation()) passed++;
    total++; if (test_motion_command_velocity_magnitude()) passed++;
    
    // WheelCommands tests
    total++; if (test_wheel_commands_default_constructor()) passed++;
    total++; if (test_wheel_commands_validation()) passed++;
    total++; if (test_wheel_commands_steering_angle_limits()) passed++;
    total++; if (test_wheel_commands_speed_limits()) passed++;
    total++; if (test_wheel_commands_set_zero()) passed++;
    
    // FourWISParams tests
    total++; if (test_four_wis_params_default_constructor()) passed++;
    total++; if (test_four_wis_params_parameterized_constructor()) passed++;
    total++; if (test_four_wis_params_validation()) passed++;
    total++; if (test_four_wis_params_angle_conversion()) passed++;
    
    printf("\n========================================\n");
    printf("Test Results: %d/%d passed\n", passed, total);
    
    if (passed == total) {
        printf("All tests PASSED!\n");
        return 0;
    } else {
        printf("Some tests FAILED!\n");
        return 1;
    }
}
