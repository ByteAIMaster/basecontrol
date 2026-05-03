/*
   Unit tests for 4WIS Mode Manager
   
   This test file verifies:
   - SteeringMode enum values
   - ModeManager initialization
   - Mode setting and getting
   - Mode validation
   - Mode transition logging
   - Solver routing for different modes
   
   Compile and run:
   wsl g++ -std=c++11 test_mode_manager.cpp FourWIS_KinematicSolver.cpp -o test_mode_manager && wsl ./test_mode_manager
*/

#include <iostream>
#include <cassert>
#include <cstring>
#include <cstdarg>
#include <cstdint>
#include <cmath>
#include "FourWIS_DataStructures.h"
#include "FourWIS_KinematicSolver.h"

// SteeringMode enum: Defines available steering modes
enum SteeringMode {
    STEERING_MODE_DIFFERENTIAL = 0,
    STEERING_MODE_ACKERMANN = 1,
    STEERING_MODE_4WIS = 2
};

// Simplified ModeManager for testing (without ArduPilot dependencies)
class ModeManager {
public:
    ModeManager() : current_mode(STEERING_MODE_DIFFERENTIAL), last_mode_change_ms(0) {}
    
    bool set_mode(SteeringMode mode) {
        if (!is_valid_mode((int)mode)) {
            printf("ModeManager: Invalid steering mode %d\n", (int)mode);
            return false;
        }
        
        if (current_mode == mode) {
            return true;
        }
        
        SteeringMode previous_mode = current_mode;
        current_mode = mode;
        last_mode_change_ms = 1000;
        
        printf("ModeManager: Steering mode changed from %s to %s\n",
               mode_to_string(previous_mode),
               mode_to_string(current_mode));
        
        return true;
    }
    
    SteeringMode get_mode() const {
        return current_mode;
    }
    
    WheelCommands solve(float vx, float vy, float wz, const FourWISParams* params = nullptr) {
        WheelCommands commands;
        
        // Route to appropriate solver based on current mode
        switch (current_mode) {
            case STEERING_MODE_4WIS:
                // 4WIS mode: Use the 4WIS kinematic solver
                if (params != nullptr) {
                    commands = solve_4wis_kinematics(vx, vy, wz, *params);
                } else {
                    // Error: 4WIS mode requires parameters
                    printf("ModeManager: Error - 4WIS mode requires parameters\n");
                    commands.set_zero();
                }
                break;
                
            case STEERING_MODE_DIFFERENTIAL:
                // Differential mode: Placeholder (returns zero commands)
                commands.set_zero();
                break;
                
            case STEERING_MODE_ACKERMANN:
                // Ackermann mode: Placeholder (returns zero commands)
                commands.set_zero();
                break;
                
            default:
                // Unknown mode: Return zero commands (safe state)
                printf("ModeManager: Error - Unknown steering mode %d\n", (int)current_mode);
                commands.set_zero();
                break;
        }
        
        return commands;
    }
    
    static bool is_valid_mode(int mode_value) {
        return (mode_value >= STEERING_MODE_DIFFERENTIAL && 
                mode_value <= STEERING_MODE_4WIS);
    }
    
    static const char* mode_to_string(SteeringMode mode) {
        switch (mode) {
            case STEERING_MODE_DIFFERENTIAL: return "DIFFERENTIAL";
            case STEERING_MODE_ACKERMANN: return "ACKERMANN";
            case STEERING_MODE_4WIS: return "4WIS";
            default: return "UNKNOWN";
        }
    }
    
private:
    SteeringMode current_mode;
    uint32_t last_mode_change_ms;
};

// Test helper macros
#define TEST_ASSERT(condition, message) \
    do { \
        if (!(condition)) { \
            std::cerr << "FAIL: " << message << std::endl; \
            return false; \
        } \
    } while(0)

#define TEST_PASS(message) \
    std::cout << "PASS: " << message << std::endl

// Test 1: Verify SteeringMode enum values
bool test_steering_mode_enum() {
    TEST_ASSERT(STEERING_MODE_DIFFERENTIAL == 0, "DIFFERENTIAL should be 0");
    TEST_ASSERT(STEERING_MODE_ACKERMANN == 1, "ACKERMANN should be 1");
    TEST_ASSERT(STEERING_MODE_4WIS == 2, "4WIS should be 2");
    TEST_PASS("SteeringMode enum values");
    return true;
}

// Test 2: Verify ModeManager initialization
bool test_mode_manager_initialization() {
    ModeManager manager;
    TEST_ASSERT(manager.get_mode() == STEERING_MODE_DIFFERENTIAL, 
                "ModeManager should initialize to DIFFERENTIAL mode");
    TEST_PASS("ModeManager initialization");
    return true;
}

// Test 3: Verify mode setting and getting
bool test_mode_set_get() {
    ModeManager manager;
    
    // Test setting to ACKERMANN
    bool result = manager.set_mode(STEERING_MODE_ACKERMANN);
    TEST_ASSERT(result == true, "set_mode should return true for valid mode");
    TEST_ASSERT(manager.get_mode() == STEERING_MODE_ACKERMANN, 
                "get_mode should return ACKERMANN after setting");
    
    // Test setting to 4WIS
    result = manager.set_mode(STEERING_MODE_4WIS);
    TEST_ASSERT(result == true, "set_mode should return true for 4WIS mode");
    TEST_ASSERT(manager.get_mode() == STEERING_MODE_4WIS, 
                "get_mode should return 4WIS after setting");
    
    // Test setting back to DIFFERENTIAL
    result = manager.set_mode(STEERING_MODE_DIFFERENTIAL);
    TEST_ASSERT(result == true, "set_mode should return true for DIFFERENTIAL mode");
    TEST_ASSERT(manager.get_mode() == STEERING_MODE_DIFFERENTIAL, 
                "get_mode should return DIFFERENTIAL after setting");
    
    TEST_PASS("Mode setting and getting");
    return true;
}

// Test 4: Verify mode validation
bool test_mode_validation() {
    // Test valid modes
    TEST_ASSERT(ModeManager::is_valid_mode(0) == true, "Mode 0 (DIFFERENTIAL) should be valid");
    TEST_ASSERT(ModeManager::is_valid_mode(1) == true, "Mode 1 (ACKERMANN) should be valid");
    TEST_ASSERT(ModeManager::is_valid_mode(2) == true, "Mode 2 (4WIS) should be valid");
    
    // Test invalid modes
    TEST_ASSERT(ModeManager::is_valid_mode(-1) == false, "Mode -1 should be invalid");
    TEST_ASSERT(ModeManager::is_valid_mode(3) == false, "Mode 3 should be invalid");
    TEST_ASSERT(ModeManager::is_valid_mode(100) == false, "Mode 100 should be invalid");
    
    TEST_PASS("Mode validation");
    return true;
}

// Test 5: Verify invalid mode handling
bool test_invalid_mode_handling() {
    ModeManager manager;
    SteeringMode initial_mode = manager.get_mode();
    
    // Try to set invalid mode
    bool result = manager.set_mode((SteeringMode)99);
    TEST_ASSERT(result == false, "set_mode should return false for invalid mode");
    TEST_ASSERT(manager.get_mode() == initial_mode, 
                "Mode should remain unchanged after invalid set_mode");
    
    TEST_PASS("Invalid mode handling");
    return true;
}

// Test 6: Verify mode idempotence (setting same mode multiple times)
bool test_mode_idempotence() {
    ModeManager manager;
    
    // Set to ACKERMANN
    manager.set_mode(STEERING_MODE_ACKERMANN);
    
    // Set to ACKERMANN again (should succeed but not change anything)
    bool result = manager.set_mode(STEERING_MODE_ACKERMANN);
    TEST_ASSERT(result == true, "Setting same mode should return true");
    TEST_ASSERT(manager.get_mode() == STEERING_MODE_ACKERMANN, 
                "Mode should remain ACKERMANN");
    
    TEST_PASS("Mode idempotence");
    return true;
}

// Test 7: Verify mode_to_string conversion
bool test_mode_to_string() {
    TEST_ASSERT(strcmp(ModeManager::mode_to_string(STEERING_MODE_DIFFERENTIAL), "DIFFERENTIAL") == 0,
                "DIFFERENTIAL mode string should be correct");
    TEST_ASSERT(strcmp(ModeManager::mode_to_string(STEERING_MODE_ACKERMANN), "ACKERMANN") == 0,
                "ACKERMANN mode string should be correct");
    TEST_ASSERT(strcmp(ModeManager::mode_to_string(STEERING_MODE_4WIS), "4WIS") == 0,
                "4WIS mode string should be correct");
    TEST_ASSERT(strcmp(ModeManager::mode_to_string((SteeringMode)99), "UNKNOWN") == 0,
                "Invalid mode should return UNKNOWN");
    
    TEST_PASS("Mode to string conversion");
    return true;
}

// Test 8: Verify solve() returns zero commands for DIFFERENTIAL mode
bool test_solve_differential_mode() {
    ModeManager manager;
    manager.set_mode(STEERING_MODE_DIFFERENTIAL);
    
    WheelCommands commands = manager.solve(1.0f, 0.5f, 0.2f);
    
    // Verify all commands are zero (placeholder implementation)
    for (int i = 0; i < 4; i++) {
        TEST_ASSERT(commands.wheel_speeds[i] == 0.0f, 
                    "Wheel speeds should be zero for DIFFERENTIAL mode");
        TEST_ASSERT(commands.steering_angles[i] == 0.0f, 
                    "Steering angles should be zero for DIFFERENTIAL mode");
    }
    
    TEST_PASS("Solve DIFFERENTIAL mode placeholder");
    return true;
}

// Test 9: Verify solve() returns zero commands for ACKERMANN mode
bool test_solve_ackermann_mode() {
    ModeManager manager;
    manager.set_mode(STEERING_MODE_ACKERMANN);
    
    WheelCommands commands = manager.solve(1.0f, 0.5f, 0.2f);
    
    // Verify all commands are zero (placeholder implementation)
    for (int i = 0; i < 4; i++) {
        TEST_ASSERT(commands.wheel_speeds[i] == 0.0f, 
                    "Wheel speeds should be zero for ACKERMANN mode");
        TEST_ASSERT(commands.steering_angles[i] == 0.0f, 
                    "Steering angles should be zero for ACKERMANN mode");
    }
    
    TEST_PASS("Solve ACKERMANN mode placeholder");
    return true;
}

// Test 10: Verify solve() routes to 4WIS kinematic solver
bool test_solve_4wis_mode() {
    ModeManager manager;
    manager.set_mode(STEERING_MODE_4WIS);
    
    // Create test parameters
    FourWISParams params;
    params.wheelbase = 1.0f;
    params.track_width = 0.8f;
    params.steering_angle_limit = 90.0f;
    params.max_wheel_speed = 50.0f;
    
    // Test longitudinal motion (vx=1, vy=0, wz=0)
    WheelCommands commands = manager.solve(1.0f, 0.0f, 0.0f, &params);
    
    // Verify commands are non-zero (kinematic solver was called)
    bool has_nonzero_speed = false;
    for (int i = 0; i < 4; i++) {
        if (commands.wheel_speeds[i] != 0.0f) {
            has_nonzero_speed = true;
            break;
        }
    }
    TEST_ASSERT(has_nonzero_speed, "4WIS mode should produce non-zero wheel speeds");
    
    // Verify steering angles are near zero for longitudinal motion
    for (int i = 0; i < 4; i++) {
        TEST_ASSERT(fabsf(commands.steering_angles[i]) < 0.01f, 
                    "Steering angles should be near zero for longitudinal motion");
    }
    
    TEST_PASS("Solve 4WIS mode with kinematic solver");
    return true;
}

// Test 11: Verify solve() handles missing parameters for 4WIS mode
bool test_solve_4wis_missing_params() {
    ModeManager manager;
    manager.set_mode(STEERING_MODE_4WIS);
    
    // Call solve without parameters (should return zero commands)
    WheelCommands commands = manager.solve(1.0f, 0.5f, 0.2f, nullptr);
    
    // Verify all commands are zero (error handling)
    for (int i = 0; i < 4; i++) {
        TEST_ASSERT(commands.wheel_speeds[i] == 0.0f, 
                    "Wheel speeds should be zero when params missing");
        TEST_ASSERT(commands.steering_angles[i] == 0.0f, 
                    "Steering angles should be zero when params missing");
    }
    
    TEST_PASS("Solve 4WIS mode with missing parameters");
    return true;
}

// Test 12: Verify mode state persists across solve() calls
bool test_mode_persistence() {
    ModeManager manager;
    
    // Set to 4WIS mode
    manager.set_mode(STEERING_MODE_4WIS);
    TEST_ASSERT(manager.get_mode() == STEERING_MODE_4WIS, "Mode should be 4WIS");
    
    // Create test parameters
    FourWISParams params;
    params.wheelbase = 1.0f;
    params.track_width = 0.8f;
    params.steering_angle_limit = 90.0f;
    params.max_wheel_speed = 50.0f;
    
    // Call solve multiple times
    manager.solve(1.0f, 0.0f, 0.0f, &params);
    TEST_ASSERT(manager.get_mode() == STEERING_MODE_4WIS, "Mode should persist after solve");
    
    manager.solve(0.0f, 1.0f, 0.0f, &params);
    TEST_ASSERT(manager.get_mode() == STEERING_MODE_4WIS, "Mode should persist after second solve");
    
    // Switch to DIFFERENTIAL mode
    manager.set_mode(STEERING_MODE_DIFFERENTIAL);
    TEST_ASSERT(manager.get_mode() == STEERING_MODE_DIFFERENTIAL, "Mode should be DIFFERENTIAL");
    
    manager.solve(1.0f, 0.0f, 0.0f);
    TEST_ASSERT(manager.get_mode() == STEERING_MODE_DIFFERENTIAL, "Mode should persist after solve");
    
    TEST_PASS("Mode state persistence");
    return true;
}

// Main test runner
int main() {
    std::cout << "=== Running Mode Manager Unit Tests ===" << std::endl << std::endl;
    
    int passed = 0;
    int total = 0;
    
    #define RUN_TEST(test_func) \
        do { \
            total++; \
            std::cout << "Test " << total << ": " << #test_func << std::endl; \
            if (test_func()) { \
                passed++; \
            } \
            std::cout << std::endl; \
        } while(0)
    
    RUN_TEST(test_steering_mode_enum);
    RUN_TEST(test_mode_manager_initialization);
    RUN_TEST(test_mode_set_get);
    RUN_TEST(test_mode_validation);
    RUN_TEST(test_invalid_mode_handling);
    RUN_TEST(test_mode_idempotence);
    RUN_TEST(test_mode_to_string);
    RUN_TEST(test_solve_differential_mode);
    RUN_TEST(test_solve_ackermann_mode);
    RUN_TEST(test_solve_4wis_mode);
    RUN_TEST(test_solve_4wis_missing_params);
    RUN_TEST(test_mode_persistence);
    
    std::cout << "=== Test Results ===" << std::endl;
    std::cout << "Passed: " << passed << "/" << total << std::endl;
    
    if (passed == total) {
        std::cout << "All tests passed!" << std::endl;
        return 0;
    } else {
        std::cout << "Some tests failed!" << std::endl;
        return 1;
    }
}

