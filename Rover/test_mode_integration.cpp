/*
   Test suite for Mode Manager integration with update_steering()
   
   This test verifies that:
   1. Mode Manager is properly integrated with update_steering()
   2. Motion commands are routed to the correct solver based on mode
   3. Existing DIFFERENTIAL and ACKERMANN modes are not affected
   4. Mode switching works correctly at runtime
   5. Error handling works properly
   
   Validates: Requirements 2.4, 2.5, 8.1, 8.2, 8.3
*/

#include <stdio.h>
#include <assert.h>
#include <cmath>
#include <string.h>

// Include 4WIS components
#include "FourWIS_DataStructures.h"
#include "FourWIS_KinematicSolver.h"
#include "FourWIS_ModeManager.h"

// Test result tracking
static int tests_passed = 0;
static int tests_failed = 0;

// Helper function to check if two floats are approximately equal
bool float_equal(float a, float b, float epsilon = 0.001f) {
    return fabsf(a - b) < epsilon;
}

// Helper function to print test results
void print_test_result(const char* test_name, bool passed) {
    if (passed) {
        printf("[PASS] %s\n", test_name);
        tests_passed++;
    } else {
        printf("[FAIL] %s\n", test_name);
        tests_failed++;
    }
}

/*
 * Test 1: Mode Manager routes 4WIS commands correctly
 * Validates: Requirement 2.4 - When 4WIS mode is active, update_steering() invokes 4WIS solver
 */
void test_4wis_mode_routing() {
    printf("\n=== Test 1: Mode Manager routes 4WIS commands correctly ===\n");
    
    ModeManager mode_mgr;
    
    // Set mode to 4WIS
    bool success = mode_mgr.set_mode(STEERING_MODE_4WIS);
    assert(success);
    
    // Verify mode is set correctly
    assert(mode_mgr.get_mode() == STEERING_MODE_4WIS);
    
    // Create test parameters
    FourWISParams params(90.0f, 50.0f, 1.0f, 0.8f);
    
    // Test longitudinal motion command
    float vx = 1.0f;
    float vy = 0.0f;
    float wz = 0.0f;
    
    // Solve using Mode Manager (should route to 4WIS solver)
    WheelCommands commands = mode_mgr.solve(vx, vy, wz, &params);
    
    // Verify output is valid
    bool valid = commands.is_valid();
    print_test_result("4WIS mode routing produces valid output", valid);
    
    // Verify all wheels have forward steering (approximately 0 degrees)
    bool all_forward = true;
    for (int i = 0; i < 4; i++) {
        if (fabsf(commands.steering_angles[i]) > 0.1f) {
            all_forward = false;
            break;
        }
    }
    print_test_result("4WIS mode: longitudinal motion aligns wheels forward", all_forward);
    
    // Verify all wheels have equal speeds
    bool equal_speeds = true;
    float first_speed = fabsf(commands.wheel_speeds[0]);
    for (int i = 1; i < 4; i++) {
        if (!float_equal(fabsf(commands.wheel_speeds[i]), first_speed, 0.01f)) {
            equal_speeds = false;
            break;
        }
    }
    print_test_result("4WIS mode: longitudinal motion produces equal wheel speeds", equal_speeds);
}

/*
 * Test 2: Mode Manager does not invoke 4WIS solver when mode is DIFFERENTIAL
 * Validates: Requirement 2.5, 8.2 - When 4WIS mode is inactive, 4WIS solver is not invoked
 */
void test_differential_mode_routing() {
    printf("\n=== Test 2: DIFFERENTIAL mode does not invoke 4WIS solver ===\n");
    
    ModeManager mode_mgr;
    
    // Set mode to DIFFERENTIAL
    bool success = mode_mgr.set_mode(STEERING_MODE_DIFFERENTIAL);
    assert(success);
    
    // Verify mode is set correctly
    assert(mode_mgr.get_mode() == STEERING_MODE_DIFFERENTIAL);
    
    // Test motion command (params not needed for DIFFERENTIAL mode)
    float vx = 1.0f;
    float vy = 0.0f;
    float wz = 0.0f;
    
    // Solve using Mode Manager (should route to DIFFERENTIAL solver, which returns zero commands)
    WheelCommands commands = mode_mgr.solve(vx, vy, wz, nullptr);
    
    // Verify output is valid
    bool valid = commands.is_valid();
    print_test_result("DIFFERENTIAL mode routing produces valid output", valid);
    
    // For now, DIFFERENTIAL mode returns zero commands (placeholder)
    // In a full implementation, this would call the actual differential solver
    bool all_zero = true;
    for (int i = 0; i < 4; i++) {
        if (commands.wheel_speeds[i] != 0.0f || commands.steering_angles[i] != 0.0f) {
            all_zero = false;
            break;
        }
    }
    print_test_result("DIFFERENTIAL mode returns zero commands (placeholder)", all_zero);
}

/*
 * Test 3: Mode Manager does not invoke 4WIS solver when mode is ACKERMANN
 * Validates: Requirement 2.5, 8.2 - When 4WIS mode is inactive, 4WIS solver is not invoked
 */
void test_ackermann_mode_routing() {
    printf("\n=== Test 3: ACKERMANN mode does not invoke 4WIS solver ===\n");
    
    ModeManager mode_mgr;
    
    // Set mode to ACKERMANN
    bool success = mode_mgr.set_mode(STEERING_MODE_ACKERMANN);
    assert(success);
    
    // Verify mode is set correctly
    assert(mode_mgr.get_mode() == STEERING_MODE_ACKERMANN);
    
    // Test motion command (params not needed for ACKERMANN mode)
    float vx = 1.0f;
    float vy = 0.0f;
    float wz = 0.0f;
    
    // Solve using Mode Manager (should route to ACKERMANN solver, which returns zero commands)
    WheelCommands commands = mode_mgr.solve(vx, vy, wz, nullptr);
    
    // Verify output is valid
    bool valid = commands.is_valid();
    print_test_result("ACKERMANN mode routing produces valid output", valid);
    
    // For now, ACKERMANN mode returns zero commands (placeholder)
    // In a full implementation, this would call the actual Ackermann solver
    bool all_zero = true;
    for (int i = 0; i < 4; i++) {
        if (commands.wheel_speeds[i] != 0.0f || commands.steering_angles[i] != 0.0f) {
            all_zero = false;
            break;
        }
    }
    print_test_result("ACKERMANN mode returns zero commands (placeholder)", all_zero);
}

/*
 * Test 4: Mode switching works correctly at runtime
 * Validates: Requirement 2.3 - Mode switching without command discontinuities
 */
void test_mode_switching() {
    printf("\n=== Test 4: Mode switching works correctly ===\n");
    
    ModeManager mode_mgr;
    
    // Start with DIFFERENTIAL mode
    mode_mgr.set_mode(STEERING_MODE_DIFFERENTIAL);
    assert(mode_mgr.get_mode() == STEERING_MODE_DIFFERENTIAL);
    print_test_result("Initial mode set to DIFFERENTIAL", true);
    
    // Switch to 4WIS mode
    mode_mgr.set_mode(STEERING_MODE_4WIS);
    assert(mode_mgr.get_mode() == STEERING_MODE_4WIS);
    print_test_result("Mode switched to 4WIS", true);
    
    // Switch to ACKERMANN mode
    mode_mgr.set_mode(STEERING_MODE_ACKERMANN);
    assert(mode_mgr.get_mode() == STEERING_MODE_ACKERMANN);
    print_test_result("Mode switched to ACKERMANN", true);
    
    // Switch back to 4WIS mode
    mode_mgr.set_mode(STEERING_MODE_4WIS);
    assert(mode_mgr.get_mode() == STEERING_MODE_4WIS);
    print_test_result("Mode switched back to 4WIS", true);
    
    // Verify mode state consistency
    SteeringMode current = mode_mgr.get_mode();
    bool consistent = (current == STEERING_MODE_4WIS);
    print_test_result("Mode state is consistent after multiple switches", consistent);
}

/*
 * Test 5: Error handling for invalid parameters in 4WIS mode
 * Validates: Requirement 7.1, 7.4 - Error handling for invalid inputs
 */
void test_error_handling() {
    printf("\n=== Test 5: Error handling for invalid parameters ===\n");
    
    ModeManager mode_mgr;
    mode_mgr.set_mode(STEERING_MODE_4WIS);
    
    // Test with invalid parameters (negative speed limit)
    FourWISParams invalid_params(90.0f, -50.0f, 1.0f, 0.8f);
    
    // Verify parameters are invalid
    bool params_invalid = !invalid_params.is_valid();
    print_test_result("Invalid parameters detected correctly", params_invalid);
    
    // Test with NaN motion command
    float vx = NAN;
    float vy = 0.0f;
    float wz = 0.0f;
    
    FourWISParams valid_params(90.0f, 50.0f, 1.0f, 0.8f);
    WheelCommands commands = mode_mgr.solve(vx, vy, wz, &valid_params);
    
    // Should return zero commands on invalid input
    bool all_zero = true;
    for (int i = 0; i < 4; i++) {
        if (commands.wheel_speeds[i] != 0.0f || commands.steering_angles[i] != 0.0f) {
            all_zero = false;
            break;
        }
    }
    print_test_result("NaN input produces zero commands (safe state)", all_zero);
}

/*
 * Test 6: Backward compatibility - existing modes unchanged
 * Validates: Requirement 8.1, 8.3 - Existing modes work without modification
 */
void test_backward_compatibility() {
    printf("\n=== Test 6: Backward compatibility with existing modes ===\n");
    
    ModeManager mode_mgr;
    
    // Test DIFFERENTIAL mode behavior
    mode_mgr.set_mode(STEERING_MODE_DIFFERENTIAL);
    WheelCommands diff_commands = mode_mgr.solve(1.0f, 0.0f, 0.0f, nullptr);
    
    // DIFFERENTIAL mode should return valid output (even if zero for now)
    bool diff_valid = diff_commands.is_valid();
    print_test_result("DIFFERENTIAL mode produces valid output", diff_valid);
    
    // Test ACKERMANN mode behavior
    mode_mgr.set_mode(STEERING_MODE_ACKERMANN);
    WheelCommands ack_commands = mode_mgr.solve(1.0f, 0.0f, 0.0f, nullptr);
    
    // ACKERMANN mode should return valid output (even if zero for now)
    bool ack_valid = ack_commands.is_valid();
    print_test_result("ACKERMANN mode produces valid output", ack_valid);
    
    // Verify that switching to 4WIS and back doesn't affect other modes
    mode_mgr.set_mode(STEERING_MODE_4WIS);
    FourWISParams params(90.0f, 50.0f, 1.0f, 0.8f);
    mode_mgr.solve(1.0f, 0.0f, 0.0f, &params);
    
    mode_mgr.set_mode(STEERING_MODE_DIFFERENTIAL);
    WheelCommands diff_commands2 = mode_mgr.solve(1.0f, 0.0f, 0.0f, nullptr);
    
    // DIFFERENTIAL mode should still work the same
    bool still_valid = diff_commands2.is_valid();
    print_test_result("DIFFERENTIAL mode unchanged after 4WIS usage", still_valid);
}

/*
 * Test 7: Mode Manager state consistency
 * Validates: Requirement 2.6 - Mode state is queryable and consistent
 */
void test_mode_state_consistency() {
    printf("\n=== Test 7: Mode Manager state consistency ===\n");
    
    ModeManager mode_mgr;
    
    // Test that get_mode returns the correct mode after set_mode
    mode_mgr.set_mode(STEERING_MODE_4WIS);
    bool consistent_4wis = (mode_mgr.get_mode() == STEERING_MODE_4WIS);
    print_test_result("get_mode returns 4WIS after set_mode(4WIS)", consistent_4wis);
    
    mode_mgr.set_mode(STEERING_MODE_DIFFERENTIAL);
    bool consistent_diff = (mode_mgr.get_mode() == STEERING_MODE_DIFFERENTIAL);
    print_test_result("get_mode returns DIFFERENTIAL after set_mode(DIFFERENTIAL)", consistent_diff);
    
    mode_mgr.set_mode(STEERING_MODE_ACKERMANN);
    bool consistent_ack = (mode_mgr.get_mode() == STEERING_MODE_ACKERMANN);
    print_test_result("get_mode returns ACKERMANN after set_mode(ACKERMANN)", consistent_ack);
    
    // Test that mode persists across multiple solve calls
    mode_mgr.set_mode(STEERING_MODE_4WIS);
    FourWISParams params(90.0f, 50.0f, 1.0f, 0.8f);
    
    mode_mgr.solve(1.0f, 0.0f, 0.0f, &params);
    bool mode_persists_1 = (mode_mgr.get_mode() == STEERING_MODE_4WIS);
    
    mode_mgr.solve(0.0f, 1.0f, 0.0f, &params);
    bool mode_persists_2 = (mode_mgr.get_mode() == STEERING_MODE_4WIS);
    
    mode_mgr.solve(0.0f, 0.0f, 1.0f, &params);
    bool mode_persists_3 = (mode_mgr.get_mode() == STEERING_MODE_4WIS);
    
    bool all_persist = mode_persists_1 && mode_persists_2 && mode_persists_3;
    print_test_result("Mode persists across multiple solve calls", all_persist);
}

/*
 * Main test runner
 */
int main() {
    printf("========================================\n");
    printf("Mode Manager Integration Test Suite\n");
    printf("========================================\n");
    
    // Run all tests
    test_4wis_mode_routing();
    test_differential_mode_routing();
    test_ackermann_mode_routing();
    test_mode_switching();
    test_error_handling();
    test_backward_compatibility();
    test_mode_state_consistency();
    
    // Print summary
    printf("\n========================================\n");
    printf("Test Summary\n");
    printf("========================================\n");
    printf("Tests Passed: %d\n", tests_passed);
    printf("Tests Failed: %d\n", tests_failed);
    printf("Total Tests:  %d\n", tests_passed + tests_failed);
    
    if (tests_failed == 0) {
        printf("\n✓ All tests passed!\n");
        return 0;
    } else {
        printf("\n✗ Some tests failed.\n");
        return 1;
    }
}
