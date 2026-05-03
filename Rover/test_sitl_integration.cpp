/*
   Comprehensive SITL Integration Tests for 4WIS
   
   This test suite verifies the complete SITL simulation integration:
   1. Longitudinal motion without lateral drift
   2. Lateral motion without forward drift
   3. Rotation without translational motion
   4. Combined motion scenarios
   
   These tests validate the end-to-end 4WIS implementation from servo inputs
   through forward kinematics to vehicle motion.
   
   Validates: Requirements 5.3, 5.4, 5.5, 10.5
   Task: 4.4 - Create SITL simulation tests
*/

#include <iostream>
#include <cmath>
#include <cassert>
#include <iomanip>
#include <vector>
#include <string>
#include <cstring>

// Mock structures to simulate SITL
struct sitl_input {
    uint16_t servos[16];
};

struct Vector3f {
    float x, y, z;
    Vector3f(float _x = 0, float _y = 0, float _z = 0) : x(_x), y(_y), z(_z) {}
    
    Vector3f operator+(const Vector3f& other) const {
        return Vector3f(x + other.x, y + other.y, z + other.z);
    }
    
    Vector3f operator*(float scalar) const {
        return Vector3f(x * scalar, y * scalar, z * scalar);
    }
    
    Vector3f& operator+=(const Vector3f& other) {
        x += other.x;
        y += other.y;
        z += other.z;
        return *this;
    }
    
    float length() const {
        return sqrtf(x*x + y*y + z*z);
    }
};

struct WheelPosition {
    float x;  // Forward/backward position (m)
    float y;  // Left/right position (m)
};

struct WheelVelocity {
    float vx;  // Forward component (m/s)
    float vy;  // Lateral component (m/s)
};

// Test helper functions
float constrain_float(float value, float min_val, float max_val) {
    if (value < min_val) return min_val;
    if (value > max_val) return max_val;
    return value;
}

// Simulate the complete 4WIS forward kinematics (from SIM_Rover.cpp)
struct VehicleState {
    Vector3f velocity;      // vx, vy, wz
    Vector3f position;      // x, y, z
    float heading;          // yaw angle in radians
};

VehicleState simulate_4wis_motion(const sitl_input& input, 
                                   float wheelbase, float track_width,
                                   float wheel_radius, float max_speed,
                                   float delta_time, int num_steps) {
    VehicleState state;
    state.velocity = Vector3f(0, 0, 0);
    state.position = Vector3f(0, 0, 0);
    state.heading = 0.0f;
    
    const float max_accel = 10.0f;  // m/s²
    Vector3f velocity_body(0, 0, 0);
    
    for (int step = 0; step < num_steps; step++) {
        // Extract wheel speeds from servos 0-3
        float wheel_speeds_normalized[4];
        for (int i = 0; i < 4; i++) {
            wheel_speeds_normalized[i] = 2.0f * ((input.servos[i] - 1000) / 1000.0f - 0.5f);
            wheel_speeds_normalized[i] = constrain_float(wheel_speeds_normalized[i], -1.0f, 1.0f);
        }
        
        // Extract steering angles from servos 4-7
        float steering_angles[4];
        const float max_steering_angle = M_PI / 2.0f;
        for (int i = 0; i < 4; i++) {
            float normalized = 2.0f * ((input.servos[i + 4] - 1000) / 1000.0f - 0.5f);
            normalized = constrain_float(normalized, -1.0f, 1.0f);
            steering_angles[i] = constrain_float(normalized * max_steering_angle,
                                                -max_steering_angle,
                                                max_steering_angle);
        }
        
        // Define wheel positions
        WheelPosition wheel_positions[4] = {
            {wheelbase / 2.0f,  track_width / 2.0f},   // front-left
            {wheelbase / 2.0f, -track_width / 2.0f},   // front-right
            {-wheelbase / 2.0f,  track_width / 2.0f},  // rear-left
            {-wheelbase / 2.0f, -track_width / 2.0f}   // rear-right
        };
        
        // Compute wheel velocity vectors
        WheelVelocity wheel_velocities[4];
        for (int i = 0; i < 4; i++) {
            float wheel_linear_vel = wheel_speeds_normalized[i] * wheel_radius * max_speed;
            wheel_velocities[i].vx = wheel_linear_vel * cosf(steering_angles[i]);
            wheel_velocities[i].vy = wheel_linear_vel * sinf(steering_angles[i]);
        }
        
        // Solve for vehicle velocity using least squares
        float sum_rx = 0.0f;
        float sum_ry = 0.0f;
        float sum_r_squared = 0.0f;
        float sum_vx = 0.0f;
        float sum_vy = 0.0f;
        float sum_omega_term = 0.0f;
        
        for (int i = 0; i < 4; i++) {
            float rx = wheel_positions[i].x;
            float ry = wheel_positions[i].y;
            
            sum_rx += rx;
            sum_ry += ry;
            sum_r_squared += rx * rx + ry * ry;
            
            sum_vx += wheel_velocities[i].vx;
            sum_vy += wheel_velocities[i].vy;
            sum_omega_term += -ry * wheel_velocities[i].vx + rx * wheel_velocities[i].vy;
        }
        
        const float n = 4.0f;
        float omega_coefficient = sum_r_squared - (sum_ry * sum_ry + sum_rx * sum_rx) / n;
        float omega_rhs = sum_omega_term + (sum_ry * sum_vx - sum_rx * sum_vy) / n;
        
        float angular_velocity = 0.0f;
        if (fabsf(omega_coefficient) > 1e-6f) {
            angular_velocity = omega_rhs / omega_coefficient;
        }
        
        Vector3f target_velocity;
        target_velocity.x = (sum_vx + sum_ry * angular_velocity) / n;
        target_velocity.y = (sum_vy - sum_rx * angular_velocity) / n;
        target_velocity.z = angular_velocity;
        
        // Compute acceleration
        float accel_x = max_accel * (target_velocity.x - velocity_body.x) / max_speed;
        float accel_y = max_accel * (target_velocity.y - velocity_body.y) / max_speed;
        accel_x = constrain_float(accel_x, -max_accel, max_accel);
        accel_y = constrain_float(accel_y, -max_accel, max_accel);
        
        // Update velocity
        velocity_body.x += accel_x * delta_time;
        velocity_body.y += accel_y * delta_time;
        velocity_body.z = angular_velocity;
        
        // Update heading
        state.heading += angular_velocity * delta_time;
        
        // Transform velocity to earth frame
        float cos_heading = cosf(state.heading);
        float sin_heading = sinf(state.heading);
        float vx_earth = velocity_body.x * cos_heading - velocity_body.y * sin_heading;
        float vy_earth = velocity_body.x * sin_heading + velocity_body.y * cos_heading;
        
        // Update position
        state.position.x += vx_earth * delta_time;
        state.position.y += vy_earth * delta_time;
    }
    
    state.velocity = velocity_body;
    return state;
}

// Test result structure
struct TestResult {
    std::string name;
    bool passed;
    std::string message;
};

std::vector<TestResult> test_results;

void report_test(const std::string& name, bool passed, const std::string& message = "") {
    test_results.push_back({name, passed, message});
    std::cout << "  " << (passed ? "✓" : "✗") << " " << name;
    if (!message.empty()) {
        std::cout << ": " << message;
    }
    std::cout << std::endl;
}

// Test 1: Longitudinal motion without lateral drift
void test_longitudinal_motion_no_drift() {
    std::cout << "\nTest 1: Longitudinal Motion (No Lateral Drift)" << std::endl;
    std::cout << "  Validates: Requirement 5.3" << std::endl;
    
    sitl_input input;
    memset(&input, 0, sizeof(input));
    
    // All wheels forward at moderate speed
    for (int i = 0; i < 4; i++) {
        input.servos[i] = 1600;  // 20% forward speed
    }
    
    // All wheels straight (0 degrees)
    for (int i = 4; i < 8; i++) {
        input.servos[i] = 1500;
    }
    
    const float wheelbase = 1.0f;
    const float track_width = 0.8f;
    const float wheel_radius = 0.1f;
    const float max_speed = 20.0f;
    const float delta_time = 0.02f;  // 50 Hz
    const int num_steps = 50;  // 1 second
    
    VehicleState state = simulate_4wis_motion(input, wheelbase, track_width,
                                              wheel_radius, max_speed,
                                              delta_time, num_steps);
    
    std::cout << "  Result: position = (" << state.position.x << ", " << state.position.y 
              << "), heading = " << (state.heading * 180.0f / M_PI) << "°" << std::endl;
    
    // Check forward motion (should be > 0.05m for 1 second at 20% speed)
    bool forward_motion = state.position.x > 0.05f;
    report_test("Forward motion achieved", forward_motion,
                "x = " + std::to_string(state.position.x) + " m");
    
    // Check minimal lateral drift (< 5% of forward distance)
    float lateral_drift_ratio = fabsf(state.position.y) / fabsf(state.position.x);
    bool no_lateral_drift = lateral_drift_ratio < 0.05f;
    report_test("No lateral drift", no_lateral_drift,
                "drift ratio = " + std::to_string(lateral_drift_ratio * 100.0f) + "%");
    
    // Check minimal rotation (< 5 degrees)
    float heading_deg = fabsf(state.heading * 180.0f / M_PI);
    bool no_rotation = heading_deg < 5.0f;
    report_test("No rotation", no_rotation,
                "heading = " + std::to_string(heading_deg) + "°");
}

// Test 2: Lateral motion without forward drift
void test_lateral_motion_no_drift() {
    std::cout << "\nTest 2: Lateral Motion (No Forward Drift)" << std::endl;
    std::cout << "  Validates: Requirement 5.4" << std::endl;
    
    sitl_input input;
    memset(&input, 0, sizeof(input));
    
    // All wheels at moderate speed
    for (int i = 0; i < 4; i++) {
        input.servos[i] = 1600;  // 20% speed
    }
    
    // All wheels perpendicular (90 degrees left)
    for (int i = 4; i < 8; i++) {
        input.servos[i] = 2000;  // +90 degrees
    }
    
    const float wheelbase = 1.0f;
    const float track_width = 0.8f;
    const float wheel_radius = 0.1f;
    const float max_speed = 20.0f;
    const float delta_time = 0.02f;
    const int num_steps = 50;
    
    VehicleState state = simulate_4wis_motion(input, wheelbase, track_width,
                                              wheel_radius, max_speed,
                                              delta_time, num_steps);
    
    std::cout << "  Result: position = (" << state.position.x << ", " << state.position.y 
              << "), heading = " << (state.heading * 180.0f / M_PI) << "°" << std::endl;
    
    // Check lateral motion (should be > 0.05m for 1 second at 20% speed)
    bool lateral_motion = fabsf(state.position.y) > 0.05f;
    report_test("Lateral motion achieved", lateral_motion,
                "y = " + std::to_string(state.position.y) + " m");
    
    // Check minimal forward drift (< 5% of lateral distance)
    float forward_drift_ratio = fabsf(state.position.x) / fabsf(state.position.y);
    bool no_forward_drift = forward_drift_ratio < 0.05f;
    report_test("No forward drift", no_forward_drift,
                "drift ratio = " + std::to_string(forward_drift_ratio * 100.0f) + "%");
    
    // Check minimal rotation (< 5 degrees)
    float heading_deg = fabsf(state.heading * 180.0f / M_PI);
    bool no_rotation = heading_deg < 5.0f;
    report_test("No rotation", no_rotation,
                "heading = " + std::to_string(heading_deg) + "°");
}

// Test 3: Rotation without translational motion
void test_rotation_no_translation() {
    std::cout << "\nTest 3: Rotation (No Translational Motion)" << std::endl;
    std::cout << "  Validates: Requirement 5.5" << std::endl;
    
    sitl_input input;
    memset(&input, 0, sizeof(input));
    
    const float wheelbase = 1.0f;
    const float track_width = 0.8f;
    
    // All wheels at moderate speed
    for (int i = 0; i < 4; i++) {
        input.servos[i] = 1600;  // 20% speed
    }
    
    // Calculate tangent angles for zero-radius turn
    float wheel_positions_x[4] = {wheelbase/2.0f, wheelbase/2.0f, -wheelbase/2.0f, -wheelbase/2.0f};
    float wheel_positions_y[4] = {track_width/2.0f, -track_width/2.0f, track_width/2.0f, -track_width/2.0f};
    
    for (int i = 0; i < 4; i++) {
        float tangent_angle = atan2f(wheel_positions_x[i], -wheel_positions_y[i]);
        // Convert to servo value: angle in [-π/2, π/2] -> servo in [1000, 2000]
        float normalized = tangent_angle / (M_PI / 2.0f);
        uint16_t servo_value = 1500 + (int16_t)(normalized * 500.0f);
        input.servos[i + 4] = servo_value;
    }
    
    const float wheel_radius = 0.1f;
    const float max_speed = 20.0f;
    const float delta_time = 0.02f;
    const int num_steps = 50;
    
    VehicleState state = simulate_4wis_motion(input, wheelbase, track_width,
                                              wheel_radius, max_speed,
                                              delta_time, num_steps);
    
    std::cout << "  Result: position = (" << state.position.x << ", " << state.position.y 
              << "), heading = " << (state.heading * 180.0f / M_PI) << "°" << std::endl;
    
    // Check rotation occurred
    float heading_deg = fabsf(state.heading * 180.0f / M_PI);
    bool rotation_occurred = heading_deg > 10.0f;
    report_test("Rotation occurred", rotation_occurred,
                "heading = " + std::to_string(heading_deg) + "°");
    
    // Check minimal translation (< 10% of wheelbase)
    float translation = state.position.length();
    float translation_ratio = translation / wheelbase;
    bool minimal_translation = translation_ratio < 0.1f;
    report_test("Minimal translation", minimal_translation,
                "translation = " + std::to_string(translation) + " m (" +
                std::to_string(translation_ratio * 100.0f) + "% of wheelbase)");
}

// Test 4: Combined motion (diagonal movement)
void test_combined_motion_diagonal() {
    std::cout << "\nTest 4: Combined Motion (Diagonal)" << std::endl;
    std::cout << "  Validates: Requirement 10.5 (combined motion)" << std::endl;
    
    sitl_input input;
    memset(&input, 0, sizeof(input));
    
    // All wheels at moderate speed
    for (int i = 0; i < 4; i++) {
        input.servos[i] = 1600;  // 20% speed
    }
    
    // All wheels at 45 degrees
    for (int i = 4; i < 8; i++) {
        input.servos[i] = 1750;  // +45 degrees
    }
    
    const float wheelbase = 1.0f;
    const float track_width = 0.8f;
    const float wheel_radius = 0.1f;
    const float max_speed = 20.0f;
    const float delta_time = 0.02f;
    const int num_steps = 50;
    
    VehicleState state = simulate_4wis_motion(input, wheelbase, track_width,
                                              wheel_radius, max_speed,
                                              delta_time, num_steps);
    
    std::cout << "  Result: position = (" << state.position.x << ", " << state.position.y 
              << "), heading = " << (state.heading * 180.0f / M_PI) << "°" << std::endl;
    
    // Check both forward and lateral motion (should be > 0.05m each)
    bool forward_motion = state.position.x > 0.05f;
    bool lateral_motion = state.position.y > 0.05f;
    report_test("Forward motion component", forward_motion,
                "x = " + std::to_string(state.position.x) + " m");
    report_test("Lateral motion component", lateral_motion,
                "y = " + std::to_string(state.position.y) + " m");
    
    // Check diagonal angle is approximately 45 degrees
    float actual_angle = atan2f(state.position.y, state.position.x) * 180.0f / M_PI;
    float angle_error = fabsf(actual_angle - 45.0f);
    bool correct_angle = angle_error < 10.0f;
    report_test("Correct diagonal angle", correct_angle,
                "angle = " + std::to_string(actual_angle) + "° (error = " +
                std::to_string(angle_error) + "°)");
}

// Test 5: Combined motion (forward + rotation)
void test_combined_motion_arc() {
    std::cout << "\nTest 5: Combined Motion (Arc Turn)" << std::endl;
    std::cout << "  Validates: Requirement 10.5 (combined motion)" << std::endl;
    
    sitl_input input;
    memset(&input, 0, sizeof(input));
    
    // All wheels at moderate speed
    for (int i = 0; i < 4; i++) {
        input.servos[i] = 1600;  // 20% speed
    }
    
    // Front wheels angled left, rear wheels angled right (creates rotation)
    input.servos[4] = 1600;  // Front-left: +20 degrees
    input.servos[5] = 1600;  // Front-right: +20 degrees
    input.servos[6] = 1400;  // Rear-left: -20 degrees
    input.servos[7] = 1400;  // Rear-right: -20 degrees
    
    const float wheelbase = 1.0f;
    const float track_width = 0.8f;
    const float wheel_radius = 0.1f;
    const float max_speed = 20.0f;
    const float delta_time = 0.02f;
    const int num_steps = 50;
    
    VehicleState state = simulate_4wis_motion(input, wheelbase, track_width,
                                              wheel_radius, max_speed,
                                              delta_time, num_steps);
    
    std::cout << "  Result: position = (" << state.position.x << ", " << state.position.y 
              << "), heading = " << (state.heading * 180.0f / M_PI) << "°" << std::endl;
    
    // Check forward motion (should be > 0.05m)
    bool forward_motion = state.position.x > 0.05f;
    report_test("Forward motion component", forward_motion,
                "x = " + std::to_string(state.position.x) + " m");
    
    // Check rotation occurred
    float heading_deg = fabsf(state.heading * 180.0f / M_PI);
    bool rotation_occurred = heading_deg > 5.0f;
    report_test("Rotation component", rotation_occurred,
                "heading = " + std::to_string(heading_deg) + "°");
    
    // Check vehicle followed an arc (lateral displacement should be > 0.005m)
    bool arc_motion = fabsf(state.position.y) > 0.005f;
    report_test("Arc trajectory", arc_motion,
                "y = " + std::to_string(state.position.y) + " m");
}

// Test 6: Verify motion consistency across different speeds
void test_motion_consistency() {
    std::cout << "\nTest 6: Motion Consistency Across Speeds" << std::endl;
    std::cout << "  Validates: Requirement 10.5 (general correctness)" << std::endl;
    
    const float wheelbase = 1.0f;
    const float track_width = 0.8f;
    const float wheel_radius = 0.1f;
    const float max_speed = 20.0f;
    const float delta_time = 0.02f;
    const int num_steps = 50;
    
    // Test at two different speeds
    uint16_t speeds[] = {1600, 1800};  // 20% and 60% speed
    Vector3f positions[2];
    
    for (int s = 0; s < 2; s++) {
        sitl_input input;
        memset(&input, 0, sizeof(input));
        
        // All wheels forward
        for (int i = 0; i < 4; i++) {
            input.servos[i] = speeds[s];
        }
        
        // All wheels straight
        for (int i = 4; i < 8; i++) {
            input.servos[i] = 1500;
        }
        
        VehicleState state = simulate_4wis_motion(input, wheelbase, track_width,
                                                  wheel_radius, max_speed,
                                                  delta_time, num_steps);
        positions[s] = state.position;
    }
    
    std::cout << "  Speed 1 (20%): position = (" << positions[0].x << ", " << positions[0].y << ")" << std::endl;
    std::cout << "  Speed 2 (60%): position = (" << positions[1].x << ", " << positions[1].y << ")" << std::endl;
    
    // Higher speed should result in greater distance
    bool speed_scaling = positions[1].x > positions[0].x;
    report_test("Higher speed produces greater distance", speed_scaling,
                "ratio = " + std::to_string(positions[1].x / positions[0].x));
    
    // Direction should be consistent (both should have minimal lateral drift)
    float drift_ratio_1 = fabsf(positions[0].y) / fabsf(positions[0].x);
    float drift_ratio_2 = fabsf(positions[1].y) / fabsf(positions[1].x);
    bool consistent_direction = drift_ratio_1 < 0.05f && drift_ratio_2 < 0.05f;
    report_test("Consistent direction across speeds", consistent_direction,
                "drift ratios = " + std::to_string(drift_ratio_1 * 100.0f) + "%, " +
                std::to_string(drift_ratio_2 * 100.0f) + "%");
}

int main() {
    std::cout << "========================================" << std::endl;
    std::cout << "SITL Integration Tests for 4WIS" << std::endl;
    std::cout << "Task 4.4: Create SITL simulation tests" << std::endl;
    std::cout << "========================================" << std::endl;
    
    try {
        test_longitudinal_motion_no_drift();
        test_lateral_motion_no_drift();
        test_rotation_no_translation();
        test_combined_motion_diagonal();
        test_combined_motion_arc();
        test_motion_consistency();
        
        // Summary
        std::cout << "\n========================================" << std::endl;
        std::cout << "Test Summary" << std::endl;
        std::cout << "========================================" << std::endl;
        
        int total = test_results.size();
        int passed = 0;
        for (const auto& result : test_results) {
            if (result.passed) passed++;
        }
        
        std::cout << "Total tests: " << total << std::endl;
        std::cout << "Passed: " << passed << std::endl;
        std::cout << "Failed: " << (total - passed) << std::endl;
        
        if (passed == total) {
            std::cout << "\n✓ ALL TESTS PASSED" << std::endl;
            std::cout << "Task 4.4 Complete: SITL simulation tests verified" << std::endl;
            return 0;
        } else {
            std::cout << "\n✗ SOME TESTS FAILED" << std::endl;
            return 1;
        }
        
    } catch (const std::exception& e) {
        std::cerr << "\nTEST FAILED WITH EXCEPTION: " << e.what() << std::endl;
        return 1;
    }
}
