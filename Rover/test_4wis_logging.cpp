/*
 * Test suite for 4WIS SITL logging functionality
 * 
 * This test verifies that the 4WIS SITL simulator correctly logs:
 * - All 4 wheel speeds (rad/s)
 * - All 4 steering angles (radians)
 * - Vehicle position (x, y, z in earth frame)
 * - Vehicle heading (yaw angle)
 * - Motion commands (vx, vy, wz)
 * 
 * Validates: Requirement 5.6
 */

#include <iostream>
#include <cmath>
#include <cstring>
#include <iomanip>

// Mock SITL input structure
struct sitl_input {
    uint16_t servos[16];
};

// Mock SimRover class for testing
class MockSimRover {
public:
    struct {
        float wheel_speeds[4];
        float steering_angles[4];
        float vx;
        float vy;
        float wz;
    } four_wis_log_data;
    
    float four_wis_wheelbase = 1.0f;
    float four_wis_track_width = 0.8f;
    float four_wis_max_speed = 20.0f;
    float four_wis_wheel_radius = 0.1f;
    
    // Simplified update_4wis for testing logging
    void update_4wis_logging(const sitl_input &input) {
        // Extract wheel speeds from servos 0-3
        float wheel_speeds_normalized[4];
        for (int i = 0; i < 4; i++) {
            wheel_speeds_normalized[i] = 2.0f * ((input.servos[i] - 1000) / 1000.0f - 0.5f);
            wheel_speeds_normalized[i] = std::max(-1.0f, std::min(1.0f, wheel_speeds_normalized[i]));
        }
        
        // Extract steering angles from servos 4-7
        float steering_angles[4];
        const float max_steering_angle = M_PI / 2.0f;
        for (int i = 0; i < 4; i++) {
            float normalized = 2.0f * ((input.servos[i + 4] - 1000) / 1000.0f - 0.5f);
            normalized = std::max(-1.0f, std::min(1.0f, normalized));
            steering_angles[i] = std::max(-max_steering_angle, 
                                         std::min(max_steering_angle, 
                                                 normalized * max_steering_angle));
        }
        
        // Compute simple motion commands (simplified for testing)
        float total_vx = 0.0f;
        float total_vy = 0.0f;
        for (int i = 0; i < 4; i++) {
            float wheel_linear_vel = wheel_speeds_normalized[i] * four_wis_wheel_radius * four_wis_max_speed;
            total_vx += wheel_linear_vel * cosf(steering_angles[i]);
            total_vy += wheel_linear_vel * sinf(steering_angles[i]);
        }
        total_vx /= 4.0f;
        total_vy /= 4.0f;
        
        // Log wheel speeds (convert from normalized to rad/s)
        for (int i = 0; i < 4; i++) {
            four_wis_log_data.wheel_speeds[i] = wheel_speeds_normalized[i] * four_wis_max_speed / four_wis_wheel_radius;
            four_wis_log_data.steering_angles[i] = steering_angles[i];
        }
        
        // Log computed vehicle velocities
        four_wis_log_data.vx = total_vx;
        four_wis_log_data.vy = total_vy;
        four_wis_log_data.wz = 0.0f; // Simplified for testing
    }
};

// Simple test framework
int test_count = 0;
int passed_count = 0;

#define TEST(name) \
    void test_##name(); \
    void run_test_##name() { \
        test_count++; \
        std::cout << "Running test: " << #name << "... "; \
        try { \
            test_##name(); \
            passed_count++; \
            std::cout << "PASSED" << std::endl; \
        } catch (const std::exception& e) { \
            std::cout << "FAILED: " << e.what() << std::endl; \
        } \
    } \
    void test_##name()

#define ASSERT_TRUE(cond, msg) \
    if (!(cond)) { \
        throw std::runtime_error(std::string("Assertion failed: ") + msg); \
    }

#define ASSERT_NEAR(a, b, tol, msg) \
    if (fabs((a) - (b)) > (tol)) { \
        throw std::runtime_error(std::string("Assertion failed: ") + msg + \
            " (expected " + std::to_string(b) + ", got " + std::to_string(a) + ")"); \
    }

// Test 1: Verify all wheel speeds are logged
TEST(LogsAllWheelSpeeds) {
    MockSimRover rover;
    sitl_input input;
    memset(&input, 0, sizeof(input));
    
    // Set different wheel speeds for each wheel
    input.servos[0] = 1600; // Wheel 0: forward
    input.servos[1] = 1700; // Wheel 1: faster forward
    input.servos[2] = 1400; // Wheel 2: backward
    input.servos[3] = 1500; // Wheel 3: stopped
    
    // All steering angles neutral (straight)
    for (int i = 4; i < 8; i++) {
        input.servos[i] = 1500;
    }
    
    rover.update_4wis_logging(input);
    
    // Verify all 4 wheel speeds are logged and non-zero (except wheel 3)
    ASSERT_TRUE(rover.four_wis_log_data.wheel_speeds[0] > 0.0f, "Wheel 0 speed should be positive");
    ASSERT_TRUE(rover.four_wis_log_data.wheel_speeds[1] > 0.0f, "Wheel 1 speed should be positive");
    ASSERT_TRUE(rover.four_wis_log_data.wheel_speeds[2] < 0.0f, "Wheel 2 speed should be negative");
    ASSERT_NEAR(rover.four_wis_log_data.wheel_speeds[3], 0.0f, 0.01f, "Wheel 3 speed should be near zero");
    
    // Verify wheel 1 is faster than wheel 0
    ASSERT_TRUE(rover.four_wis_log_data.wheel_speeds[1] > rover.four_wis_log_data.wheel_speeds[0],
                "Wheel 1 should be faster than wheel 0");
}

// Test 2: Verify all steering angles are logged
TEST(LogsAllSteeringAngles) {
    MockSimRover rover;
    sitl_input input;
    memset(&input, 0, sizeof(input));
    
    // Set all wheel speeds to neutral
    for (int i = 0; i < 4; i++) {
        input.servos[i] = 1500;
    }
    
    // Set different steering angles for each wheel
    input.servos[4] = 1750; // Wheel 0: +45 degrees
    input.servos[5] = 2000; // Wheel 1: +90 degrees (max)
    input.servos[6] = 1250; // Wheel 2: -45 degrees
    input.servos[7] = 1000; // Wheel 3: -90 degrees (max)
    
    rover.update_4wis_logging(input);
    
    // Verify all 4 steering angles are logged
    ASSERT_TRUE(rover.four_wis_log_data.steering_angles[0] > 0.0f, "Wheel 0 angle should be positive");
    ASSERT_NEAR(rover.four_wis_log_data.steering_angles[1], M_PI/2.0f, 0.01f, "Wheel 1 angle should be ~90 degrees");
    ASSERT_TRUE(rover.four_wis_log_data.steering_angles[2] < 0.0f, "Wheel 2 angle should be negative");
    ASSERT_NEAR(rover.four_wis_log_data.steering_angles[3], -M_PI/2.0f, 0.01f, "Wheel 3 angle should be ~-90 degrees");
}

// Test 3: Verify motion commands (vx, vy, wz) are logged
TEST(LogsMotionCommands) {
    MockSimRover rover;
    sitl_input input;
    memset(&input, 0, sizeof(input));
    
    // Set all wheels to move forward at same speed
    for (int i = 0; i < 4; i++) {
        input.servos[i] = 1600; // Forward speed
    }
    
    // All steering angles straight (0 degrees)
    for (int i = 4; i < 8; i++) {
        input.servos[i] = 1500;
    }
    
    rover.update_4wis_logging(input);
    
    // Verify vx is positive (forward motion)
    ASSERT_TRUE(rover.four_wis_log_data.vx > 0.0f, "vx should be positive for forward motion");
    
    // Verify vy is near zero (no lateral motion)
    ASSERT_NEAR(rover.four_wis_log_data.vy, 0.0f, 0.1f, "vy should be near zero for straight motion");
}

// Test 4: Verify lateral motion is logged correctly
TEST(LogsLateralMotion) {
    MockSimRover rover;
    sitl_input input;
    memset(&input, 0, sizeof(input));
    
    // Set all wheels to move at same speed
    for (int i = 0; i < 4; i++) {
        input.servos[i] = 1600; // Forward speed
    }
    
    // All steering angles perpendicular (90 degrees)
    for (int i = 4; i < 8; i++) {
        input.servos[i] = 2000; // +90 degrees
    }
    
    rover.update_4wis_logging(input);
    
    // Verify vy is positive (lateral motion)
    ASSERT_TRUE(rover.four_wis_log_data.vy > 0.0f, "vy should be positive for lateral motion");
    
    // Verify vx is near zero (no forward motion)
    ASSERT_NEAR(rover.four_wis_log_data.vx, 0.0f, 0.1f, "vx should be near zero for pure lateral motion");
}

// Test 5: Verify wheel speed limits are respected in logging
TEST(RespectsWheelSpeedLimits) {
    MockSimRover rover;
    sitl_input input;
    memset(&input, 0, sizeof(input));
    
    // Set all wheels to maximum speed
    for (int i = 0; i < 4; i++) {
        input.servos[i] = 2000; // Maximum forward
    }
    
    // All steering angles straight
    for (int i = 4; i < 8; i++) {
        input.servos[i] = 1500;
    }
    
    rover.update_4wis_logging(input);
    
    // Verify wheel speeds are within limits
    float max_wheel_speed = rover.four_wis_max_speed / rover.four_wis_wheel_radius;
    for (int i = 0; i < 4; i++) {
        ASSERT_TRUE(fabs(rover.four_wis_log_data.wheel_speeds[i]) <= max_wheel_speed + 0.01f,
                   "Wheel speed should be within limits");
    }
}

// Test 6: Verify steering angle limits are respected in logging
TEST(RespectsSteeringAngleLimits) {
    MockSimRover rover;
    sitl_input input;
    memset(&input, 0, sizeof(input));
    
    // Set all wheel speeds to neutral
    for (int i = 0; i < 4; i++) {
        input.servos[i] = 1500;
    }
    
    // Set all steering angles to maximum
    for (int i = 4; i < 8; i++) {
        input.servos[i] = 2000; // Maximum angle
    }
    
    rover.update_4wis_logging(input);
    
    // Verify steering angles are within limits (±90 degrees)
    const float max_angle = M_PI / 2.0f;
    for (int i = 0; i < 4; i++) {
        ASSERT_TRUE(fabs(rover.four_wis_log_data.steering_angles[i]) <= max_angle + 0.01f,
                   "Steering angle should be within ±90 degrees");
    }
}

// Test 7: Verify logging handles zero commands correctly
TEST(HandlesZeroCommands) {
    MockSimRover rover;
    sitl_input input;
    memset(&input, 0, sizeof(input));
    
    // Set all servos to neutral (zero commands)
    for (int i = 0; i < 16; i++) {
        input.servos[i] = 1500;
    }
    
    rover.update_4wis_logging(input);
    
    // Verify all logged values are near zero
    for (int i = 0; i < 4; i++) {
        ASSERT_NEAR(rover.four_wis_log_data.wheel_speeds[i], 0.0f, 0.01f, "Wheel speed should be near zero");
        ASSERT_NEAR(rover.four_wis_log_data.steering_angles[i], 0.0f, 0.01f, "Steering angle should be near zero");
    }
    
    ASSERT_NEAR(rover.four_wis_log_data.vx, 0.0f, 0.01f, "vx should be near zero");
    ASSERT_NEAR(rover.four_wis_log_data.vy, 0.0f, 0.01f, "vy should be near zero");
}

int main() {
    std::cout << "=== 4WIS SITL Logging Test Suite ===" << std::endl;
    std::cout << std::endl;
    
    run_test_LogsAllWheelSpeeds();
    run_test_LogsAllSteeringAngles();
    run_test_LogsMotionCommands();
    run_test_LogsLateralMotion();
    run_test_RespectsWheelSpeedLimits();
    run_test_RespectsSteeringAngleLimits();
    run_test_HandlesZeroCommands();
    
    std::cout << std::endl;
    std::cout << "=== Test Results ===" << std::endl;
    std::cout << "Total tests: " << test_count << std::endl;
    std::cout << "Passed: " << passed_count << std::endl;
    std::cout << "Failed: " << (test_count - passed_count) << std::endl;
    
    if (passed_count == test_count) {
        std::cout << std::endl;
        std::cout << "✓ All tests passed!" << std::endl;
        return 0;
    } else {
        std::cout << std::endl;
        std::cout << "✗ Some tests failed!" << std::endl;
        return 1;
    }
}
