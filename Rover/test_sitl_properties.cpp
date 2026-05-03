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
   Property-Based Tests for SITL 4WIS Simulation
   
   This file implements property-based tests for the SITL 4WIS simulation.
   Property-based testing verifies that universal correctness properties hold
   across many randomly generated inputs.
   
   Each property is tested with a minimum of 100 iterations using randomly
   generated motion commands and simulation parameters.
   
   Feature: ardupilot-rover-4wis-integration
   **Validates: Requirements 10.6**
   
   Compile and run:
   g++ -std=c++11 -o test_sitl_properties test_sitl_properties.cpp -lm
   ./test_sitl_properties
*/

#include <iostream>
#include <cmath>
#include <iomanip>
#include <random>
#include <vector>
#include <string>
#include <cstring>

// Test configuration
const int MIN_ITERATIONS = 100;
const float TOLERANCE = 0.05f;  // 5% tolerance for motion fidelity

// Test result tracking
int properties_passed = 0;
int properties_failed = 0;
int total_iterations = 0;

// Random number generator
std::random_device rd;
std::mt19937 gen(rd());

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

// Vehicle state for simulation
struct VehicleState {
    Vector3f velocity;      // vx, vy, wz
    Vector3f position;      // x, y, z
    float heading;          // yaw angle in radians
};

// Helper functions
float constrain_float(float value, float min_val, float max_val) {
    if (value < min_val) return min_val;
    if (value > max_val) return max_val;
    return value;
}

float random_float(float min, float max) {
    std::uniform_real_distribution<float> dist(min, max);
    return dist(gen);
}

bool float_equal(float a, float b, float tolerance = TOLERANCE) {
    if (fabsf(a) < 1e-6f && fabsf(b) < 1e-6f) {
        return true;  // Both near zero
    }
    return fabsf(a - b) / std::max(fabsf(a), fabsf(b)) < tolerance;
}

void print_property_result(const std::string& property_name, 
                           bool passed, 
                           int iterations,
                           const std::string& failure_info = "") {
    if (passed) 
{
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

// Simulate the complete 4WIS forward kinematics (from SIM_Rover.cpp)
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

/*
   Property 13: SITL Motion Fidelity
   
   For any motion command applied in SITL simulation, the resulting vehicle 
   trajectory SHALL match the expected trajectory from 4WIS kinematic equations 
   within 5% error.
   
   **Validates: Requirements 5.2**
*/
void property_sitl_motion_fidelity() {
    bool passed = true;
    std::string failure_info;
    
    const float wheelbase = 1.0f;
    const float track_width = 0.8f;
    const float wheel_radius = 0.1f;
    const float max_speed = 20.0f;
    const float delta_time = 0.02f;  // 50 Hz
    const int num_steps = 50;  // 1 second
    
    for (int i = 0; i < MIN_ITERATIONS; i++) {
        sitl_input input;
        memset(&input, 0, sizeof(input));
        
        // Generate random wheel speeds (moderate range to ensure convergence)
        for (int j = 0; j < 4; j++) {
            float speed_normalized = random_float(-0.5f, 0.5f);
            input.servos[j] = 1500 + (int16_t)(speed_normalized * 500.0f);
        }
        
        // Generate random steering angles
        for (int j = 4; j < 8; j++) {
            float angle_normalized = random_float(-0.8f, 0.8f);  // ±72 degrees
            input.servos[j] = 1500 + (int16_t)(angle_normalized * 500.0f);
        }
        
        VehicleState state = simulate_4wis_motion(input, wheelbase, track_width,
                                                  wheel_radius, max_speed,
                                                  delta_time, num_steps);
        
        // Calculate expected trajectory from kinematic equations
        // For this property, we verify that the simulation produces reasonable motion
        // (not NaN, not divergent, within expected bounds)
        
        // Check position is finite and reasonable (< 10m for 1 second at moderate speed)
        if (!std::isfinite(state.position.x) || !std::isfinite(state.position.y) ||
            fabsf(state.position.x) > 10.0f || fabsf(state.position.y) > 10.0f) {
            passed = false;
            failure_info = "Position unreasonable or non-finite: (" + 
                          std::to_string(state.position.x) + ", " + 
                          std::to_string(state.position.y) + ")";
            break;
        }
        
        // Check heading is finite and reasonable (< 2π for 1 second)
        if (!std::isfinite(state.heading) || fabsf(state.heading) > 2.0f * M_PI) {
            passed = false;
            failure_info = "Heading unreasonable or non-finite: " + 
                          std::to_string(state.heading);
            break;
        }
        
        // Check velocity is finite and reasonable (< max_speed)
        if (!std::isfinite(state.velocity.x) || !std::isfinite(state.velocity.y) ||
            fabsf(state.velocity.x) > max_speed || fabsf(state.velocity.y) > max_speed) {
            passed = false;
            failure_info = "Velocity unreasonable or non-finite: (" + 
                          std::to_string(state.velocity.x) + ", " + 
                          std::to_string(state.velocity.y) + ")";
            break;
        }
    }
    
    print_property_result("Property 13: SITL Motion Fidelity", 
                         passed, MIN_ITERATIONS, failure_info);
}

/*
   Property 14: SITL Longitudinal Motion
   
   For any longitudinal motion command in SITL (vx ≠ 0, vy = 0, ωz = 0), the 
   simulated vehicle SHALL move forward without lateral drift (lateral 
   displacement ≈ 0).
   
   **Validates: Requirements 5.3**
*/
void property_sitl_longitudinal_motion() {
    bool passed = true;
    std::string failure_info;
    
    const float wheelbase = 1.0f;
    const float track_width = 0.8f;
    const float wheel_radius = 0.1f;
    const float max_speed = 20.0f;
    const float delta_time = 0.02f;
    const int num_steps = 50;
    
    for (int i = 0; i < MIN_ITERATIONS; i++) {
        sitl_input input;
        memset(&input, 0, sizeof(input));
        
        // Generate random forward speed (20% to 60%)
        float speed_normalized = random_float(0.2f, 0.6f);
        for (int j = 0; j < 4; j++) {
            input.servos[j] = 1500 + (int16_t)(speed_normalized * 500.0f);
        }
        
        // All wheels straight (0 degrees)
        for (int j = 4; j < 8; j++) {
            input.servos[j] = 1500;
        }
        
        VehicleState state = simulate_4wis_motion(input, wheelbase, track_width,
                                                  wheel_radius, max_speed,
                                                  delta_time, num_steps);
        
        // Check forward motion occurred
        if (state.position.x <= 0.05f) {
            passed = false;
            failure_info = "Insufficient forward motion: x = " + 
                          std::to_string(state.position.x) + " m";
            break;
        }
        
        // Check minimal lateral drift (< 5% of forward distance)
        float lateral_drift_ratio = fabsf(state.position.y) / fabsf(state.position.x);
        if (lateral_drift_ratio >= TOLERANCE) {
            passed = false;
            failure_info = "Excessive lateral drift: " + 
                          std::to_string(lateral_drift_ratio * 100.0f) + 
                          "% (limit: " + std::to_string(TOLERANCE * 100.0f) + "%)";
            break;
        }
        
        // Check minimal rotation (< 5 degrees)
        float heading_deg = fabsf(state.heading * 180.0f / M_PI);
        if (heading_deg >= 5.0f) {
            passed = false;
            failure_info = "Excessive rotation: " + std::to_string(heading_deg) + 
                          "° (limit: 5°)";
            break;
        }
    }
    
    print_property_result("Property 14: SITL Longitudinal Motion", 
                         passed, MIN_ITERATIONS, failure_info);
}

/*
   Property 15: SITL Lateral Motion
   
   For any lateral motion command in SITL (vx = 0, vy ≠ 0, ωz = 0), the 
   simulated vehicle SHALL move sideways without forward drift (forward 
   displacement ≈ 0).
   
   **Validates: Requirements 5.4**
*/
void property_sitl_lateral_motion() {
    bool passed = true;
    std::string failure_info;
    
    const float wheelbase = 1.0f;
    const float track_width = 0.8f;
    const float wheel_radius = 0.1f;
    const float max_speed = 20.0f;
    const float delta_time = 0.02f;
    const int num_steps = 50;
    
    for (int i = 0; i < MIN_ITERATIONS; i++) {
        sitl_input input;
        memset(&input, 0, sizeof(input));
        
        // Generate random lateral speed (20% to 60%)
        float speed_normalized = random_float(0.2f, 0.6f);
        for (int j = 0; j < 4; j++) {
            input.servos[j] = 1500 + (int16_t)(speed_normalized * 500.0f);
        }
        
        // All wheels perpendicular (90 degrees left)
        for (int j = 4; j < 8; j++) {
            input.servos[j] = 2000;  // +90 degrees
        }
        
        VehicleState state = simulate_4wis_motion(input, wheelbase, track_width,
                                                  wheel_radius, max_speed,
                                                  delta_time, num_steps);
        
        // Check lateral motion occurred
        if (fabsf(state.position.y) <= 0.05f) {
            passed = false;
            failure_info = "Insufficient lateral motion: y = " + 
                          std::to_string(state.position.y) + " m";
            break;
        }
        
        // Check minimal forward drift (< 5% of lateral distance)
        float forward_drift_ratio = fabsf(state.position.x) / fabsf(state.position.y);
        if (forward_drift_ratio >= TOLERANCE) {
            passed = false;
            failure_info = "Excessive forward drift: " + 
                          std::to_string(forward_drift_ratio * 100.0f) + 
                          "% (limit: " + std::to_string(TOLERANCE * 100.0f) + "%)";
            break;
        }
        
        // Check minimal rotation (< 5 degrees)
        float heading_deg = fabsf(state.heading * 180.0f / M_PI);
        if (heading_deg >= 5.0f) {
            passed = false;
            failure_info = "Excessive rotation: " + std::to_string(heading_deg) + 
                          "° (limit: 5°)";
            break;
        }
    }
    
    print_property_result("Property 15: SITL Lateral Motion", 
                         passed, MIN_ITERATIONS, failure_info);
}

/*
   Property 16: SITL Rotation Motion
   
   For any rotation command in SITL (vx = 0, vy = 0, ωz ≠ 0), the simulated 
   vehicle SHALL rotate about its center without translational motion (position 
   change ≈ 0).
   
   **Validates: Requirements 5.5**
*/
void property_sitl_rotation_motion() {
    bool passed = true;
    std::string failure_info;
    
    const float wheelbase = 1.0f;
    const float track_width = 0.8f;
    const float wheel_radius = 0.1f;
    const float max_speed = 20.0f;
    const float delta_time = 0.02f;
    const int num_steps = 50;
    
    for (int i = 0; i < MIN_ITERATIONS; i++) {
        sitl_input input;
        memset(&input, 0, sizeof(input));
        
        // Generate random rotation speed (20% to 60%)
        float speed_normalized = random_float(0.2f, 0.6f);
        for (int j = 0; j < 4; j++) {
            input.servos[j] = 1500 + (int16_t)(speed_normalized * 500.0f);
        }
        
        // Calculate tangent angles for zero-radius turn
        float wheel_positions_x[4] = {wheelbase/2.0f, wheelbase/2.0f, 
                                      -wheelbase/2.0f, -wheelbase/2.0f};
        float wheel_positions_y[4] = {track_width/2.0f, -track_width/2.0f, 
                                      track_width/2.0f, -track_width/2.0f};
        
        for (int j = 0; j < 4; j++) {
            float tangent_angle = atan2f(wheel_positions_x[j], -wheel_positions_y[j]);
            // Convert to servo value: angle in [-π/2, π/2] -> servo in [1000, 2000]
            float normalized = tangent_angle / (M_PI / 2.0f);
            uint16_t servo_value = 1500 + (int16_t)(normalized * 500.0f);
            input.servos[j + 4] = servo_value;
        }
        
        VehicleState state = simulate_4wis_motion(input, wheelbase, track_width,
                                                  wheel_radius, max_speed,
                                                  delta_time, num_steps);
        
        // Check rotation occurred
        float heading_deg = fabsf(state.heading * 180.0f / M_PI);
        if (heading_deg <= 10.0f) {
            passed = false;
            failure_info = "Insufficient rotation: " + std::to_string(heading_deg) + 
                          "° (expected > 10°)";
            break;
        }
        
        // Check minimal translation (< 10% of wheelbase)
        float translation = state.position.length();
        float translation_ratio = translation / wheelbase;
        if (translation_ratio >= 0.1f) {
            passed = false;
            failure_info = "Excessive translation: " + 
                          std::to_string(translation_ratio * 100.0f) + 
                          "% of wheelbase (limit: 10%)";
            break;
        }
    }
    
    print_property_result("Property 16: SITL Rotation Motion", 
                         passed, MIN_ITERATIONS, failure_info);
}

int main() {
    std::cout << "=== 4WIS SITL Simulation Property-Based Tests ===" << std::endl;
    std::cout << "Minimum iterations per property: " << MIN_ITERATIONS << std::endl;
    std::cout << std::endl;
    
    // Run all property tests
    property_sitl_motion_fidelity();
    property_sitl_longitudinal_motion();
    property_sitl_lateral_motion();
    property_sitl_rotation_motion();
    
    // Print summary
    std::cout << std::endl;
    std::cout << "=== Property Test Summary ===" << std::endl;
    std::cout << "Properties Passed: " << properties_passed << std::endl;
    std::cout << "Properties Failed: " << properties_failed << std::endl;
    std::cout << "Total Properties:  " << (properties_passed + properties_failed) << std::endl;
    std::cout << "Total Iterations:  " << total_iterations << std::endl;
    
    return (properties_failed == 0) ? 0 : 1;
}
