# Property-Based Testing for 4WIS Parameter Handling

## Overview

This document explains the property-based testing approach used to validate the 4WIS parameter validation and update mechanisms.

## Test File

**File**: `Rover/test_params_properties.cpp`

This file implements property-based tests for parameter handling, verifying that universal correctness properties hold across many randomly generated parameter values.

## Properties Implemented

### Property 12: Parameter Update Application

**Validates**: Requirements 3.7, 4.7

**Description**: For any parameter change, all subsequent steering commands SHALL use the new parameter values.

**Test Method**:
1. Generate initial valid parameters
2. Execute kinematic solver with a motion command
3. Change one or more parameters
4. Execute kinematic solver again with the same motion command
5. Verify that the output respects the new parameter constraints

**Iterations**: 100

**What is tested**:
- Speed limits are enforced with new parameters
- Steering angle limits are enforced with new parameters
- Changes to wheelbase and track width affect the output
- Parameter updates take effect immediately

### Property 19: Invalid Parameter Rejection

**Validates**: Requirements 7.3

**Description**: For any attempt to set a parameter to an invalid value (e.g., negative speed limit), the Parameter Validator SHALL reject it and maintain the previous valid value.

**Test Method**:
1. Generate invalid parameter values (negative, zero, out of range)
2. Verify validation functions reject invalid values
3. Generate valid parameter values
4. Verify validation functions accept valid values

**Iterations**: 100+ (multiple validation checks per iteration)

**What is tested**:
- Steering limit validation rejects negative values
- Steering limit validation rejects values > 180°
- Speed limit validation rejects non-positive values
- Wheelbase validation rejects non-positive values
- Track width validation rejects non-positive values
- All validation functions accept valid values in their ranges

### Additional Property: Parameter Clamping

**Description**: When an invalid parameter is provided, the system SHALL clamp it to the nearest valid value, ensuring the system remains in a safe state.

**Test Method**:
1. Generate invalid parameter values
2. Apply clamping functions
3. Verify values are clamped to safe defaults
4. Verify valid values pass through unchanged

**Iterations**: 100

**What is tested**:
- Negative steering limits clamp to 0°
- Steering limits > 180° clamp to 180°
- Non-positive speed limits clamp to 1.0 rad/s
- Non-positive wheelbase clamps to 0.1 m
- Non-positive track width clamps to 0.1 m
- Valid values are not modified

### Additional Property: Parameter Consistency

**Description**: After parameter updates, the kinematic solver SHALL produce valid outputs that respect all parameter constraints simultaneously.

**Test Method**:
1. Generate random valid parameters
2. Generate random motion commands
3. Execute kinematic solver
4. Verify all constraints are satisfied simultaneously:
   - Steering angles within limits
   - Wheel speeds within limits
   - All values are finite

**Iterations**: 100

**What is tested**:
- Multiple constraints are enforced together
- No constraint violation occurs when parameters are valid
- Output remains valid across wide range of parameter combinations

## Test Configuration

```cpp
const int MIN_ITERATIONS = 100;  // Minimum iterations per property
const float TOLERANCE = 0.001f;  // Tight tolerance for parameter comparisons
```

## Random Input Ranges

| Parameter | Range | Purpose |
|-----------|-------|---------|
| Steering limit (valid) | 30° to 90° | Typical mechanical constraints |
| Steering limit (invalid) | -100° to -0.1°, 180.1° to 360° | Out of bounds values |
| Speed limit (valid) | 0.1 to 100 rad/s | Typical motor capabilities |
| Speed limit (invalid) | -100 to 0 rad/s | Non-positive values |
| Wheelbase (valid) | 0.5 to 2.0 m | Typical vehicle dimensions |
| Wheelbase (invalid) | -10 to 0 m | Non-positive values |
| Track width (valid) | 0.4 to 1.5 m | Typical vehicle dimensions |
| Track width (invalid) | -10 to 0 m | Non-positive values |
| Motion commands | vx, vy: -10 to +10 m/s, ωz: -5 to +5 rad/s | Wide range of motion |

## Compilation and Execution

### Prerequisites
- C++ compiler with C++11 support (g++, clang++, or MSVC)
- Standard C++ library with `<random>` support

### Linux/WSL

```bash
cd Rover
g++ -std=c++11 -o test_params_properties \
    test_params_properties.cpp \
    FourWIS_KinematicSolver.cpp -lm
./test_params_properties
```

### Windows (MinGW)

```cmd
cd Rover
g++ -std=c++11 -o test_params_properties.exe ^
    test_params_properties.cpp ^
    FourWIS_KinematicSolver.cpp
test_params_properties.exe
```

### Windows (MSVC)

```cmd
cd Rover
cl /EHsc /std:c++11 test_params_properties.cpp ^
   FourWIS_KinematicSolver.cpp
test_params_properties.exe
```

## Expected Output

```
=== 4WIS Parameter Handling Property-Based Tests ===
Minimum iterations per property: 100

[PASS] Property 12: Parameter Update Application (100 iterations)
[PASS] Property 19: Invalid Parameter Rejection (900 iterations)
[PASS] Additional Property: Parameter Clamping (100 iterations)
[PASS] Additional Property: Parameter Consistency (100 iterations)

=== Property Test Summary ===
Properties Passed: 4
Properties Failed: 0
Total Properties:  4
Total Iterations:  1200
```

## Test Structure

Each property test follows this pattern:

```cpp
void property_X() {
    bool passed = true;
    std::string failure_info;
    
    for (int i = 0; i < MIN_ITERATIONS; i++) {
        // 1. Generate random inputs (parameters or motion commands)
        FourWISParams params;
        params.steering_angle_limit = random_float(30.0f, 90.0f);
        // ...
        
        // 2. Execute validation or solver
        bool valid = validate_parameter(value);
        // or
        WheelCommands cmd = solve_4wis_kinematics(vx, vy, wz, params);
        
        // 3. Verify property holds
        if (!property_condition) {
            passed = false;
            failure_info = "Detailed error message";
            break;
        }
    }
    
    print_property_result("Property X: ...", passed, iterations, failure_info);
}
```

## Validation Functions Tested

The tests verify the following validation functions from `FourWIS_Params.cpp`:

```cpp
bool validate_4wis_steer_limit(float value);    // Range: [0°, 180°]
bool validate_4wis_speed_limit(float value);    // Range: (0, ∞)
bool validate_4wis_wheelbase(float value);      // Range: (0, ∞)
bool validate_4wis_track_width(float value);    // Range: (0, ∞)
```

## Clamping Functions Tested

The tests verify the following clamping behavior from parameter update callbacks:

```cpp
// Steering limit: clamp to [0°, 180°]
if (value < 0.0f) value = 0.0f;
if (value > 180.0f) value = 180.0f;

// Speed limit: clamp to minimum 1.0 rad/s
if (value <= 0.0f) value = 1.0f;

// Wheelbase: clamp to minimum 0.1 m
if (value <= 0.0f) value = 0.1f;

// Track width: clamp to minimum 0.1 m
if (value <= 0.0f) value = 0.1f;
```

## Requirements Coverage

### Property 12: Parameter Update Application
- ✅ Requirement 3.7: Parameter changes take effect on next command
- ✅ Requirement 4.7: Parameter changes take effect without restart

### Property 19: Invalid Parameter Rejection
- ✅ Requirement 7.3: Invalid parameters rejected, previous value maintained

### Additional Properties
- ✅ Requirement 3.1: Steering angle limit validation
- ✅ Requirement 3.2: Speed limit validation
- ✅ Requirement 4.2: Steering limit parameter bounds
- ✅ Requirement 4.3: Speed limit parameter bounds
- ✅ Requirement 4.4: Wheelbase parameter validation
- ✅ Requirement 4.5: Track width parameter validation

## Design Properties Coverage

- ✅ Property 12: Parameter Update Application
- ✅ Property 19: Invalid Parameter Rejection

## Integration with Kinematic Solver

The parameter property tests integrate with the kinematic solver to verify that:

1. **Parameter changes affect solver output**: When parameters are updated, the solver uses the new values
2. **Invalid parameters are rejected**: The validation layer prevents invalid parameters from reaching the solver
3. **Clamped parameters produce valid output**: Even when parameters are clamped, the solver produces valid results
4. **Multiple constraints work together**: All parameter constraints are enforced simultaneously

## Failure Diagnostics

When a property fails, the test output includes:

1. **Property Name**: Which property was violated
2. **Iteration Count**: How many iterations passed before failure
3. **Failure Info**: Specific details about the violation
   - Parameter name and value that caused the failure
   - Expected vs. actual behavior
   - Which validation or constraint was violated

Example failure output:

```
[FAIL] Property 19: Invalid Parameter Rejection (42 iterations)
       Speed limit validation accepted invalid non-positive value: -5.3
```

## Debugging Failed Properties

When a property fails:

1. **Review the failure info**: Understand which specific condition was violated
2. **Check the input range**: Are the random inputs realistic?
3. **Verify the property logic**: Is the property correctly encoded?
4. **Inspect the validation functions**: Do they handle this case correctly?
5. **Check the clamping logic**: Are invalid values clamped appropriately?
6. **Add a unit test**: Create a specific test for the failing case
7. **Fix the implementation**: Correct the validation or clamping logic
8. **Re-run property tests**: Verify the fix doesn't break other properties

## Relationship to Unit Tests

Property-based tests complement the unit tests in `test_4wis_params.cpp`:

| Test Type | Purpose | Coverage |
|-----------|---------|----------|
| Unit Tests | Verify specific boundary values work correctly | Known edge cases (0, 90, 180, negative values) |
| Property Tests | Verify validation works across all inputs | Random values, wide ranges, integration with solver |

Both are valuable:
- **Unit tests** catch specific bugs and document expected behavior
- **Property tests** catch unexpected bugs and validate general correctness

## Best Practices

1. **Test both validation and application**: Verify parameters are validated AND used correctly
2. **Use realistic ranges**: Generate parameters that match real-world usage
3. **Test integration**: Verify parameters work correctly with the kinematic solver
4. **Run enough iterations**: 100+ iterations for statistical confidence
5. **Document properties clearly**: Explain what each property validates
6. **Link to requirements**: Trace properties back to specifications
7. **Keep tests fast**: Property tests should run in seconds

## Related Files

- `Rover/FourWIS_Params.cpp` - Parameter validation implementation
- `Rover/test_4wis_params.cpp` - Unit tests for parameter validation
- `Rover/FourWIS_KinematicSolver.cpp` - Kinematic solver that uses parameters
- `Rover/4WIS_PARAM_VALIDATION_README.md` - Parameter validation documentation
- `.kiro/specs/ardupilot-rover-4wis-integration/requirements.md` - Requirements
- `.kiro/specs/ardupilot-rover-4wis-integration/design.md` - Design specification

## Conclusion

Property-based testing for parameter handling provides strong confidence that:
- Invalid parameters are always rejected
- Valid parameters are always accepted
- Parameter updates take effect immediately
- All constraints are enforced consistently
- The system remains in a safe state even with invalid inputs

The 4 properties implemented (2 required + 2 additional) cover all critical aspects of parameter handling, ensuring correct behavior across the entire parameter space.
