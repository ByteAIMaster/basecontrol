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
   4WIS (Four-Wheel Independent Steering) Data Structures
   
   This file defines the core data structures for the 4WIS integration:
   - MotionCommand: Represents desired vehicle motion (vx, vy, wz)
   - WheelCommands: Represents individual wheel commands (speeds and steering angles)
   - FourWISParams: Holds all 4WIS configuration parameters
   
   These structures support omnidirectional movement and zero-radius turns
   for agricultural robots with 4WID (Four-Wheel Independent Drive) capabilities.
*/

#pragma once

#include <cmath>
#include <stdint.h>

// MotionCommand: Represents desired vehicle motion in vehicle frame
struct MotionCommand {
    float vx;           // desired velocity x (m/s) - forward/backward
    float vy;           // desired velocity y (m/s) - left/right
    float wz;           // desired angular velocity (rad/s) - rotation
    uint32_t timestamp; // command timestamp (ms)
    
    // Constructor with default values
    MotionCommand() : vx(0.0f), vy(0.0f), wz(0.0f), timestamp(0) {}
    
    MotionCommand(float vx_val, float vy_val, float wz_val, uint32_t ts = 0)
        : vx(vx_val), vy(vy_val), wz(wz_val), timestamp(ts) {}
    
    // Validation method: Check if all values are finite (not NaN or Inf)
    bool is_valid() const {
        return std::isfinite(vx) && std::isfinite(vy) && std::isfinite(wz);
    }
    
    // Check if this is a zero command (no motion)
    bool is_zero() const {
        return (fabsf(vx) < 0.001f) && (fabsf(vy) < 0.001f) && (fabsf(wz) < 0.001f);
    }
    
    // Get the magnitude of the velocity vector
    float velocity_magnitude() const {
        return sqrtf(vx * vx + vy * vy);
    }
};

// WheelCommands: Represents individual wheel commands for all 4 wheels
// Wheel ordering: 0=front-left, 1=front-right, 2=rear-left, 3=rear-right
struct WheelCommands {
    float wheel_speeds[4];      // rad/s for wheels 0-3
    float steering_angles[4];   // radians for wheels 0-3
    
    // Constructor with default values (all zeros)
    WheelCommands() {
        for (int i = 0; i < 4; i++) {
            wheel_speeds[i] = 0.0f;
            steering_angles[i] = 0.0f;
        }
    }
    
    // Validation method: Check if all values are finite
    bool is_valid() const {
        for (int i = 0; i < 4; i++) {
            if (!std::isfinite(wheel_speeds[i]) || !std::isfinite(steering_angles[i])) {
                return false;
            }
        }
        return true;
    }
    
    // Check if steering angles are within specified limits
    bool steering_angles_within_limits(float max_angle_rad) const {
        for (int i = 0; i < 4; i++) {
            if (fabsf(steering_angles[i]) > max_angle_rad) {
                return false;
            }
        }
        return true;
    }
    
    // Check if wheel speeds are within specified limits
    bool wheel_speeds_within_limits(float max_speed_rad_s) const {
        for (int i = 0; i < 4; i++) {
            if (fabsf(wheel_speeds[i]) > max_speed_rad_s) {
                return false;
            }
        }
        return true;
    }
    
    // Set all commands to zero (safe state)
    void set_zero() {
        for (int i = 0; i < 4; i++) {
            wheel_speeds[i] = 0.0f;
            steering_angles[i] = 0.0f;
        }
    }
};

// FourWISParams: Holds all 4WIS configuration parameters
struct FourWISParams {
    float steering_angle_limit; // maximum steering angle (degrees), default 90
    float max_wheel_speed;      // maximum wheel speed (rad/s), default 50
    float wheelbase;            // distance between front/rear axles (meters), default 1.0
    float track_width;          // distance between left/right wheels (meters), default 0.8
    
    // Constructor with default values
    FourWISParams()
        : steering_angle_limit(90.0f),
          max_wheel_speed(50.0f),
          wheelbase(1.0f),
          track_width(0.8f) {}
    
    FourWISParams(float steer_limit, float speed_limit, float wb, float tw)
        : steering_angle_limit(steer_limit),
          max_wheel_speed(speed_limit),
          wheelbase(wb),
          track_width(tw) {}
    
    // Validation method: Check if all parameters are valid
    bool is_valid() const {
        // All values must be finite
        if (!std::isfinite(steering_angle_limit) || 
            !std::isfinite(max_wheel_speed) ||
            !std::isfinite(wheelbase) || 
            !std::isfinite(track_width)) {
            return false;
        }
        
        // Steering angle limit must be in valid range [0, 180] degrees
        if (steering_angle_limit < 0.0f || steering_angle_limit > 180.0f) {
            return false;
        }
        
        // Speed limit must be positive
        if (max_wheel_speed <= 0.0f) {
            return false;
        }
        
        // Wheelbase must be positive
        if (wheelbase <= 0.0f) {
            return false;
        }
        
        // Track width must be positive
        if (track_width <= 0.0f) {
            return false;
        }
        
        return true;
    }
    
    // Get steering angle limit in radians
    float steering_angle_limit_rad() const {
        return steering_angle_limit * (M_PI / 180.0f);
    }
    
    // Set steering angle limit from radians
    void set_steering_angle_limit_rad(float angle_rad) {
        steering_angle_limit = angle_rad * (180.0f / M_PI);
    }
};
