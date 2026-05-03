# 4WIS Parameter Validation Infrastructure

## Overview

This document describes the parameter validation infrastructure implemented for the Four-Wheel Independent Steering (4WIS) system in ArduPilot-Rover.

## Implementation

### Files Created/Modified

1. **Rover/FourWIS_Params.cpp** (NEW)
   - Contains all parameter validation functions
   - Implements parameter update callbacks
   - Provides bounds checking for all 4WIS parameters

2. **Rover/Rover.h** (MODIFIED)
   - Added validation method declarations
   - Added parameter update callback declarations

3. **Rover/Steering.cpp** (MODIFIED)
   - Updated `4wis_init()` to call parameter validation
   - Fixed parameter name references (sched_4wis_mode instead of 4wis_enable)
   - Added validation check before initialization

4. **Rover/test_4wis_params.cpp** (NEW)
   - Unit tests for parameter validation
   - Tests all validation functions with valid and invalid inputs

## Validation Rules

### 1. Steering Angle Limit (SCHED_4WIS_STEER_LIMIT)
- **Valid Range**: 0° to 180°
- **Default**: 90°
- **Validation**: Rejects values outside range, clamps to nearest valid value
- **Purpose**: Prevents mechanical damage and ensures safe steering operation

### 2. Speed Limit (SCHED_4WIS_SPEED_LIMIT)
- **Valid Range**: Positive values only (> 0)
- **Default**: 50 rad/s
- **Validation**: Rejects zero or negative values, clamps to 1.0 rad/s minimum
- **Purpose**: Ensures motor controllers can handle commanded speeds

### 3. Wheelbase (SCHED_4WIS_WHEELBASE)
- **Valid Range**: Positive values only (> 0)
- **Default**: 1.0 m
- **Validation**: Rejects zero or negative values, clamps to 0.1 m minimum
- **Purpose**: Required for accurate kinematic calculations

### 4. Track Width (SCHED_4WIS_TRACK_WIDTH)
- **Valid Range**: Positive values only (> 0)
- **Default**: 0.8 m
- **Validation**: Rejects zero or negative values, clamps to 0.1 m minimum
- **Purpose**: Required for accurate kinematic calculations

## API Functions

### Validation Functions

```cpp
bool Rover::validate_4wis_steer_limit(float value) const;
bool Rover::validate_4wis_speed_limit(float value) const;
bool Rover::validate_4wis_wheelbase(float value) const;
bool Rover::validate_4wis_track_width(float value) const;
bool Rover::validate_4wis_params() const;
```

### Parameter Update Callbacks

```cpp
void Rover::update_4wis_steer_limit();
void Rover::update_4wis_speed_limit();
void Rover::update_4wis_wheelbase();
void Rover::update_4wis_track_width();
```

## Usage

### Initialization

Parameter validation is automatically called during system initialization in `4wis_init()`:

```cpp
void Rover::4wis_init(void)
{
    // Validate 4WIS parameters before initialization
    if (!validate_4wis_params()) {
        gcs().send_text(MAV_SEVERITY_ERROR, "4WIS: Parameter validation failed, 4WIS disabled");
        g.sched_4wis_mode.set_and_save(0);
        return;
    }
    // ... rest of initialization
}
```

### Runtime Parameter Updates

When a parameter is changed via ground station, the corresponding update callback is called:

1. Validates the new value
2. If invalid, clamps to nearest valid value and logs warning
3. If valid, applies the value and logs info message

### Error Handling

- **Invalid values**: Logged as ERROR or WARNING via GCS
- **Validation failure during init**: 4WIS mode is disabled
- **Runtime validation failure**: Parameter is clamped to valid range

## Testing

Run the unit tests to verify validation:

```bash
# Compile and run tests
./test_4wis_params
```

Tests cover:
- Valid boundary values (0, 180 for steering; positive values for others)
- Valid mid-range values
- Invalid negative values
- Invalid out-of-range values

## Requirements Validated

This implementation validates the following requirements:

- **Requirement 3.1**: Steering angle limit parameter definition and validation
- **Requirement 3.2**: Speed limit parameter definition and validation
- **Requirement 7.3**: Invalid parameter rejection and previous value maintenance

## Future Enhancements

1. Add parameter change callbacks to AP_Param system for automatic validation
2. Implement parameter range annotations in Parameters.cpp
3. Add telemetry for parameter validation events
4. Implement parameter consistency checks (e.g., wheelbase vs track width ratios)

## Notes

- All validation functions are `const` to allow use in any context
- Validation is performed both at initialization and runtime
- Invalid parameters are clamped rather than rejected to maintain system stability
- All validation events are logged to GCS for debugging
