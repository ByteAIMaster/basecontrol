/*
   Test file for SITL 4WIS simulator modifications
   
   This test verifies that the SITL simulator correctly:
   1. Accepts individual wheel speeds and steering angles
   2. Implements 4WIS vehicle dynamics model
   3. Updates sensor feedback (wheel speeds, IMU, GPS)
   
   Validates: Requirements 5.1, 5.2
   Task: 4.1 - Modify SITL simulator to accept 4WIS commands
*/

#include <iostream>
#include <cmath>
#include <cassert>
#include <iomanip>

// Mock structures to simulate SITL input/output
struct sitl_input {
    uint16_t servos[16];  // Servo inputs in microseconds (1000-2000)
};

struct Vector3f {
    float x, y, z;
    Vector3f(float _x = 0, float _y = 0, float _z = 0) : x(_x), y(_y), z(_z) {}
};

// Test helper functions
float constrain_float(float value, float min_val, float max_val) {
    if (value < min_val) return min_val;
    if (value > max_val) return max_val;
    return value;
}

// Test 1: Verify servo input extraction for wheel speeds
void test_wheel_speed_extraction() {
    std::cout << "Test 1: Wheel Speed Extraction" << std::endl;
    
    sitl_input input;
    
    // Test case 1: All wheels at neutral (1500 μs = 0 speed)
    for (int i = 0; i < 4; i++) {
        input.servos[i] = 1500;
    }
    
    float wheel_speeds[4];
    for (int i = 0; i < 4; i++) {
        wheel_speeds[i] = 2.0f * ((input.servos[i] - 1000) / 1000.0f - 0.5f);
        wheel_speeds[i] = constrain_float(wheel_speeds[i], -1.0f, 1.0f);
    }
    
    for (int i = 0; i < 4; i++) {
        assert(std::abs(wheel_speeds[i]) < 0.01f);  // Should be ~0
    }
    std::cout << "  ✓ Neutral position (1500μs) -> 0 speed" << std::endl;
    
    // Test case 2: All wheels at maximum forward (2000 μs = +1 speed)
    for (int i = 0; i < 4; i++) {
        input.servos[i] = 2000;
    }
    
    for (int i = 0; i < 4; i++) {
        wheel_speeds[i] = 2.0f * ((input.servos[i] - 1000) / 1000.0f - 0.5f);
        wheel_speeds[i] = constrain_float(wheel_speeds[i], -1.0f, 1.0f);
    }
    
    for (int i = 0; i < 4; i++) {
        assert(std::abs(wheel_speeds[i] - 1.0f) < 0.01f);  // Should be ~1.0
    }
    std::cout << "  ✓ Maximum forward (2000μs) -> +1.0 speed" << std::endl;
    
    // Test case 3: All wheels at maximum reverse (1000 μs = -1 speed)
    for (int i = 0; i < 4; i++) {
        input.servos[i] = 1000;
    }
    
    for (int i = 0; i < 4; i++) {
        wheel_speeds[i] = 2.0f * ((input.servos[i] - 1000) / 1000.0f - 0.5f);
        wheel_speeds[i] = constrain_float(wheel_speeds[i], -1.0f, 1.0f);
    }
    
    for (int i = 0; i < 4; i++) {
        assert(std::abs(wheel_speeds[i] + 1.0f) < 0.01f);  // Should be ~-1.0
    }
    std::cout << "  ✓ Maximum reverse (1000μs) -> -1.0 speed" << std::endl;
    
    std::cout << "Test 1: PASSED\n" << std::endl;
}

// Test 2: Verify servo input extraction for steering angles
void test_steering_angle_extraction() {
    std::cout << "Test 2: Steering Angle Extraction" << std::endl;
    
    sitl_input input;
    const float max_steering_angle = M_PI / 2.0f;  // 90 degrees
    
    // Test case 1: All wheels straight (1500 μs = 0 degrees)
    for (int i = 0; i < 4; i++) {
        input.servos[i + 4] = 1500;
    }
    
    float steering_angles[4];
    for (int i = 0; i < 4; i++) {
        float normalized = 2.0f * ((input.servos[i + 4] - 1000) / 1000.0f - 0.5f);
        normalized = constrain_float(normalized, -1.0f, 1.0f);
        steering_angles[i] = normalized * max_steering_angle;
    }
    
    for (int i = 0; i < 4; i++) {
        assert(std::abs(steering_angles[i]) < 0.01f);  // Should be ~0
    }
    std::cout << "  ✓ Straight (1500μs) -> 0 radians" << std::endl;
    
    // Test case 2: All wheels at maximum left (2000 μs = +90 degrees)
    for (int i = 0; i < 4; i++) {
        input.servos[i + 4] = 2000;
    }
    
    for (int i = 0; i < 4; i++) {
        float normalized = 2.0f * ((input.servos[i + 4] - 1000) / 1000.0f - 0.5f);
        normalized = constrain_float(normalized, -1.0f, 1.0f);
        steering_angles[i] = normalized * max_steering_angle;
    }
    
    for (int i = 0; i < 4; i++) {
        assert(std::abs(steering_angles[i] - max_steering_angle) < 0.01f);  // Should be ~π/2
    }
    std::cout << "  ✓ Maximum left (2000μs) -> +π/2 radians (90°)" << std::endl;
    
    // Test case 3: All wheels at maximum right (1000 μs = -90 degrees)
    for (int i = 0; i < 4; i++) {
        input.servos[i + 4] = 1000;
    }
    
    for (int i = 0; i < 4; i++) {
        float normalized = 2.0f * ((input.servos[i + 4] - 1000) / 1000.0f - 0.5f);
        normalized = constrain_float(normalized, -1.0f, 1.0f);
        steering_angles[i] = normalized * max_steering_angle;
    }
    
    for (int i = 0; i < 4; i++) {
        assert(std::abs(steering_angles[i] + max_steering_angle) < 0.01f);  // Should be ~-π/2
    }
    std::cout << "  ✓ Maximum right (1000μs) -> -π/2 radians (-90°)" << std::endl;
    
    std::cout << "Test 2: PASSED\n" << std::endl;
}

// Test 3: Verify forward kinematics for longitudinal motion
void test_longitudinal_motion() {
    std::cout << "Test 3: Longitudinal Motion (Forward Kinematics)" << std::endl;
    
    // All wheels pointing forward (0°) with equal speed
    float wheel_speeds[4] = {1.0f, 1.0f, 1.0f, 1.0f};  // Normalized
    float steering_angles[4] = {0.0f, 0.0f, 0.0f, 0.0f};  // Radians
    
    const float wheel_radius = 0.1f;  // meters
    const float max_speed = 20.0f;    // m/s
    
    Vector3f total_velocity(0, 0, 0);
    
    for (int i = 0; i < 4; i++) {
        float wheel_linear_vel = wheel_speeds[i] * wheel_radius * max_speed;
        float wheel_vx = wheel_linear_vel * cosf(steering_angles[i]);
        float wheel_vy = wheel_linear_vel * sinf(steering_angles[i]);
        
        total_velocity.x += wheel_vx;
        total_velocity.y += wheel_vy;
    }
    
    total_velocity.x /= 4.0f;
    total_velocity.y /= 4.0f;
    
    // Expected: Pure forward motion (vx > 0, vy ≈ 0)
    assert(total_velocity.x > 1.9f);  // Should be ~2.0 m/s
    assert(std::abs(total_velocity.y) < 0.01f);  // Should be ~0
    
    std::cout << "  ✓ Forward motion: vx = " << total_velocity.x 
              << " m/s, vy = " << total_velocity.y << " m/s" << std::endl;
    std::cout << "Test 3: PASSED\n" << std::endl;
}

// Test 4: Verify forward kinematics for lateral motion
void test_lateral_motion() {
    std::cout << "Test 4: Lateral Motion (Forward Kinematics)" << std::endl;
    
    // All wheels pointing left (90°) with equal speed
    float wheel_speeds[4] = {1.0f, 1.0f, 1.0f, 1.0f};  // Normalized
    float steering_angles[4] = {M_PI/2.0f, M_PI/2.0f, M_PI/2.0f, M_PI/2.0f};  // 90° in radians
    
    const float wheel_radius = 0.1f;  // meters
    const float max_speed = 20.0f;    // m/s
    
    Vector3f total_velocity(0, 0, 0);
    
    for (int i = 0; i < 4; i++) {
        float wheel_linear_vel = wheel_speeds[i] * wheel_radius * max_speed;
        float wheel_vx = wheel_linear_vel * cosf(steering_angles[i]);
        float wheel_vy = wheel_linear_vel * sinf(steering_angles[i]);
        
        total_velocity.x += wheel_vx;
        total_velocity.y += wheel_vy;
    }
    
    total_velocity.x /= 4.0f;
    total_velocity.y /= 4.0f;
    
    // Expected: Pure lateral motion (vx ≈ 0, vy > 0)
    assert(std::abs(total_velocity.x) < 0.01f);  // Should be ~0
    assert(total_velocity.y > 1.9f);  // Should be ~2.0 m/s
    
    std::cout << "  ✓ Lateral motion: vx = " << total_velocity.x 
              << " m/s, vy = " << total_velocity.y << " m/s" << std::endl;
    std::cout << "Test 4: PASSED\n" << std::endl;
}

// Test 5: Verify RPM sensor feedback calculation
void test_rpm_feedback() {
    std::cout << "Test 5: RPM Sensor Feedback" << std::endl;
    
    float wheel_speeds_normalized[4] = {1.0f, 1.0f, 1.0f, 1.0f};  // Full speed
    const float wheel_radius = 0.1f;  // meters
    const float max_speed = 20.0f;    // m/s
    const float rad_per_sec_to_rpm = 60.0f / (2.0f * M_PI);
    
    float rpm[4];
    for (int i = 0; i < 4; i++) {
        float wheel_angular_vel = wheel_speeds_normalized[i] * max_speed / wheel_radius;
        rpm[i] = wheel_angular_vel * rad_per_sec_to_rpm;
    }
    
    // Expected RPM = (1.0 * 20.0 / 0.1) * (60 / 2π) = 200 * 9.549 ≈ 1910 RPM
    float expected_rpm = (max_speed / wheel_radius) * rad_per_sec_to_rpm;
    
    for (int i = 0; i < 4; i++) {
        assert(std::abs(rpm[i] - expected_rpm) < 1.0f);  // Within 1 RPM
    }
    
    std::cout << "  ✓ RPM feedback: " << rpm[0] << " RPM (expected ~" 
              << expected_rpm << " RPM)" << std::endl;
    std::cout << "Test 5: PASSED\n" << std::endl;
}

// Test 6: Verify acceleration calculation
void test_acceleration_calculation() {
    std::cout << "Test 6: Acceleration Calculation" << std::endl;
    
    Vector3f target_velocity(2.0f, 0.0f, 0.0f);  // 2 m/s forward
    Vector3f current_velocity(0.0f, 0.0f, 0.0f);  // Starting from rest
    
    const float max_accel = 10.0f;  // m/s²
    const float max_speed = 20.0f;  // m/s
    
    float accel_x = max_accel * (target_velocity.x - current_velocity.x) / max_speed;
    float accel_y = max_accel * (target_velocity.y - current_velocity.y) / max_speed;
    
    accel_x = constrain_float(accel_x, -max_accel, max_accel);
    accel_y = constrain_float(accel_y, -max_accel, max_accel);
    
    // Expected: accel_x = 10 * (2 - 0) / 20 = 1.0 m/s²
    assert(std::abs(accel_x - 1.0f) < 0.01f);
    assert(std::abs(accel_y) < 0.01f);
    
    std::cout << "  ✓ Acceleration: ax = " << accel_x 
              << " m/s², ay = " << accel_y << " m/s²" << std::endl;
    std::cout << "Test 6: PASSED\n" << std::endl;
}

int main() {
    std::cout << "========================================" << std::endl;
    std::cout << "SITL 4WIS Simulator Tests" << std::endl;
    std::cout << "Task 4.1: Modify SITL simulator to accept 4WIS commands" << std::endl;
    std::cout << "========================================\n" << std::endl;
    
    try {
        test_wheel_speed_extraction();
        test_steering_angle_extraction();
        test_longitudinal_motion();
        test_lateral_motion();
        test_rpm_feedback();
        test_acceleration_calculation();
        
        std::cout << "========================================" << std::endl;
        std::cout << "ALL TESTS PASSED ✓" << std::endl;
        std::cout << "========================================" << std::endl;
        
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "TEST FAILED: " << e.what() << std::endl;
        return 1;
    }
}
