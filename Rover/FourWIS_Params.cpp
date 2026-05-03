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
 * Four-Wheel Independent Steering (4WIS) Parameter Validation
 * 
 * This file implements parameter validation infrastructure for 4WIS parameters
 * to ensure safe operation and prevent invalid configurations.
 * 
 * Validation Rules:
 * - Steering angle limit: [0°, 180°]
 * - Speed limit: positive values only
 * - Wheelbase: positive values only
 * - Track width: positive values only
 */

#include "Rover.h"

// Validate 4WIS steering angle limit parameter
// Returns true if valid, false otherwise
bool Rover::validate_4wis_steer_limit(float value) const
{
    // Steering angle limit must be between 0 and 180 degrees
    if (value < 0.0f || value > 180.0f) {
        gcs().send_text(MAV_SEVERITY_ERROR, "4WIS: Invalid steering limit %.1f (must be 0-180 deg)", (double)value);
        return false;
    }
    return true;
}

// Validate 4WIS speed limit parameter
// Returns true if valid, false otherwise
bool Rover::validate_4wis_speed_limit(float value) const
{
    // Speed limit must be positive
    if (value <= 0.0f) {
        gcs().send_text(MAV_SEVERITY_ERROR, "4WIS: Invalid speed limit %.1f (must be positive)", (double)value);
        return false;
    }
    return true;
}

// Validate 4WIS wheelbase parameter
// Returns true if valid, false otherwise
bool Rover::validate_4wis_wheelbase(float value) const
{
    // Wheelbase must be positive
    if (value <= 0.0f) {
        gcs().send_text(MAV_SEVERITY_ERROR, "4WIS: Invalid wheelbase %.2f (must be positive)", (double)value);
        return false;
    }
    return true;
}

// Validate 4WIS track width parameter
// Returns true if valid, false otherwise
bool Rover::validate_4wis_track_width(float value) const
{
    // Track width must be positive
    if (value <= 0.0f) {
        gcs().send_text(MAV_SEVERITY_ERROR, "4WIS: Invalid track width %.2f (must be positive)", (double)value);
        return false;
    }
    return true;
}

// Validate all 4WIS parameters
// Returns true if all parameters are valid, false otherwise
bool Rover::validate_4wis_params() const
{
    bool all_valid = true;
    
    // Validate steering limit
    if (!validate_4wis_steer_limit(g.sched_4wis_steer_limit)) {
        all_valid = false;
    }
    
    // Validate speed limit
    if (!validate_4wis_speed_limit(g.sched_4wis_speed_limit)) {
        all_valid = false;
    }
    
    // Validate wheelbase
    if (!validate_4wis_wheelbase(g.sched_4wis_wheelbase)) {
        all_valid = false;
    }
    
    // Validate track width
    if (!validate_4wis_track_width(g.sched_4wis_track_width)) {
        all_valid = false;
    }
    
    return all_valid;
}

// Parameter update callback for 4WIS steering limit
// Called when the parameter is changed via ground station
void Rover::update_4wis_steer_limit()
{
    // Validate the new value
    if (!validate_4wis_steer_limit(g.sched_4wis_steer_limit)) {
        // Invalid value - clamp to valid range
        if (g.sched_4wis_steer_limit < 0.0f) {
            g.sched_4wis_steer_limit.set_and_save(0.0f);
            gcs().send_text(MAV_SEVERITY_WARNING, "4WIS: Steering limit clamped to 0 deg");
        } else if (g.sched_4wis_steer_limit > 180.0f) {
            g.sched_4wis_steer_limit.set_and_save(180.0f);
            gcs().send_text(MAV_SEVERITY_WARNING, "4WIS: Steering limit clamped to 180 deg");
        }
    } else {
        gcs().send_text(MAV_SEVERITY_INFO, "4WIS: Steering limit updated to %.1f deg", (double)g.sched_4wis_steer_limit);
    }
}

// Parameter update callback for 4WIS speed limit
// Called when the parameter is changed via ground station
void Rover::update_4wis_speed_limit()
{
    // Validate the new value
    if (!validate_4wis_speed_limit(g.sched_4wis_speed_limit)) {
        // Invalid value - clamp to minimum valid value
        g.sched_4wis_speed_limit.set_and_save(1.0f);
        gcs().send_text(MAV_SEVERITY_WARNING, "4WIS: Speed limit clamped to 1.0 rad/s");
    } else {
        gcs().send_text(MAV_SEVERITY_INFO, "4WIS: Speed limit updated to %.1f rad/s", (double)g.sched_4wis_speed_limit);
    }
}

// Parameter update callback for 4WIS wheelbase
// Called when the parameter is changed via ground station
void Rover::update_4wis_wheelbase()
{
    // Validate the new value
    if (!validate_4wis_wheelbase(g.sched_4wis_wheelbase)) {
        // Invalid value - clamp to minimum valid value
        g.sched_4wis_wheelbase.set_and_save(0.1f);
        gcs().send_text(MAV_SEVERITY_WARNING, "4WIS: Wheelbase clamped to 0.1 m");
    } else {
        gcs().send_text(MAV_SEVERITY_INFO, "4WIS: Wheelbase updated to %.2f m", (double)g.sched_4wis_wheelbase);
    }
}

// Parameter update callback for 4WIS track width
// Called when the parameter is changed via ground station
void Rover::update_4wis_track_width()
{
    // Validate the new value
    if (!validate_4wis_track_width(g.sched_4wis_track_width)) {
        // Invalid value - clamp to minimum valid value
        g.sched_4wis_track_width.set_and_save(0.1f);
        gcs().send_text(MAV_SEVERITY_WARNING, "4WIS: Track width clamped to 0.1 m");
    } else {
        gcs().send_text(MAV_SEVERITY_INFO, "4WIS: Track width updated to %.2f m", (double)g.sched_4wis_track_width);
    }
}
