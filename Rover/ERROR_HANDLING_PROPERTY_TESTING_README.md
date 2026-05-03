# Property-Based Testing for 4WIS Error Handling

## Overview

This document describes the property-based test suite for 4WIS error handling mechanisms. Property-based testing verifies that universal correctness properties hold across many randomly generated inputs, including invalid and edge-case inputs that could cause errors.

## Purpose

The error handling property tests validate that the 4WIS system:
- Rejects invalid inputs gracefully (NaN, Inf values)
- Handles invalid mode switches correctly
- Remains safe during computational errors
- Recovers properly after errors
- Maintains stability through multiple consecutive errors

## Test File

**Location**: `Rover/test_error_handling_properties.cpp`

## Properties Tested

### Property 17: Invalid Input Rejection (REQUIRED)

**Validates**: Requirements 7.1

**Description**: For any motion command with NaN or infinite values, the Kinematic Solver SHALL return zero commands (all wheel speeds = 0, all steering angles = 0).

**Test Method**:
1. Generate motion commands with NaN or Inf in vx, vy, or wz
2. Execute kinematic solver
3. Verify output is zero commands (safe state)
4. Verify output contains no NaN/Inf (no error propagation)

**Iterations**: 100

**Test Coverage**:
- NaN in vx component
- NaN in vy component
- NaN in wz component
- Positive infinity values
- Negative infinity values
- Mixed valid and invalid components

### Property 18: Invalid Mode Handling (REQUIRED)

**Validates**: Requirements 7.2

**Description**: For any attempt to set an invalid steering mode, the Mode Manager SHALL maintain the previous valid mode (mode does not change).

**Test Method**:
1. Set a valid initial mode (DIFFERENTIAL, ACKERMANN, or 4WIS)
2. Attempt to set an invalid mode value (outside valid range)
3. Verify set_mode() returns false (rejection)
4. Verify current mode unchanged
5. Verify system can still set valid modes after rejection

**Iterations**: 100

**Test Coverage**:
- Invalid mode values (3-100)
- Mode persistence after rejection
- System recovery after invalid attempt
- All valid initial modes tested

### Property 20: Computational Error Safety (REQUIRED)

**Validates**: Requirements 7.4, 7.5

**Description**: For any computational error in the Kinematic Solver, the system SHALL output zero commands and remain in a safe state (no crash or undefined behavior).

**Test Method**:
1. Generate extreme inputs that could cause computational errors:
   - Very large velocity values (potential overflow)
   - Very small non-zero values (potential underflow)
   - Very small wheelbase/track (potential division issues)
   - Very large wheelbase/track (potential overflow)
   - Very small speed limits (extreme scaling)
   - Very small steering limits (extreme clamping)
2. Execute kinematic solver
3. Verify no crash (test completes)
4. Verify output is valid (no NaN/Inf)
5. Verify output respects all limits

**Iterations**: 100

**Test Coverage**:
- Overflow conditions (large values)
- Underflow conditions (tiny values)
- Division by near-zero
- Extreme scaling scenarios
- Extreme clamping scenarios
- Numerical stability edge cases

### Additional Property: Error Recovery

**Description**: After an error is handled, the system SHALL be able to process valid commands normally without side effects from the error.

**Test Method**:
1. Send invalid input (NaN) to cause error
2. Verify error handled (zero commands)
3. Send valid motion command
4. Verify valid output produced
5. Verify system fully functional

**Iterations**: 100

**Test Coverage**:
- Recovery from NaN inputs
- State not corrupted by errors
- Valid commands work after errors
- No lingering side effects

### Additional Property: Multiple Consecutive Errors

**Description**: The system SHALL handle multiple consecutive errors without degradation, maintaining safe state throughout.

**Test Method**:
1. Send 2-10 consecutive invalid commands
2. Verify each produces zero commands
3. Verify each produces valid output (no NaN/Inf)
4. Send valid command after error sequence
5. Verify system still works correctly

**Iterations**: 100

**Test Coverage**:
- Multiple NaN inputs in sequence
- Different types of invalid inputs
- System stability over many errors
- Final recovery verification

## Test Configuration

```cpp
const int MIN_ITERATIONS = 100;  // Minimum iterations per property
const float TOLERANCE = 0.001f;  // Tolerance for zero checking
```

## Random Input Generation

### Invalid Float Generation

```cpp
float generate_invalid_float() {
    int choice = random_int(0, 2);
    switch (choice) {
        case 0: return std::numeric_limits<float>::quiet_NaN();
        case 1: return std::numeric_limits<float>::infinity();
        case 2: return -std::numeric_limits<float>::infinity();
    }
}
```

### Extreme Value Ranges

| Test Case | Value Range | Purpose |
|-----------|-------------|---------|
| Very large velocity | 1e6 to 1e8 m/s | Test overflow handling |
| Very small velocity | 1e-8 to 1e-6 m/s | Test underflow handling |
| Very small dimensions | 1e-6 to 1e-4 m | Test division by near-zero |
| Very large dimensions | 1e3 to 1e5 m | Test large value handling |
| Very small limits | 1e-6 to 1e-4 | Test extreme scaling/clamping |

## Compilation

### Linux/WSL:
```bash
cd Rover
g++ -std=c++11 -o test_error_handling_properties \
    test_error_handling_properties.cpp \
    FourWIS_KinematicSolver.cpp \
    FourWIS_Params.cpp -lm
./test_error_handling_properties
```

### Windows (MinGW):
```cmd
cd Rover
g++ -std=c++11 -o test_error_handling_properties.exe ^
    test_error_handling_properties.cpp ^
    FourWIS_KinematicSolver.cpp ^
    FourWIS_Params.cpp
test_error_handling_properties.exe
```

### Windows (MSVC):
```cmd
cd Rover
cl /EHsc /std:c++11 test_error_handling_properties.cpp ^
   FourWIS_KinematicSolver.cpp ^
   FourWIS_Params.cpp
test_error_handling_properties.exe
```

## Expected Output

```
=== 4WIS Error Handling Property-Based Tests ===
Minimum iterations per property: 100

[PASS] Property 17: Invalid Input Rejection (100 iterations)
[PASS] Property 18: Invalid Mode Handling (100 iterations)
[PASS] Property 20: Computational Error Safety (100 iterations)
[PASS] Additional Property: Error Recovery (100 iterations)
[PASS] Additional Property: Multiple Consecutive Errors (100 iterations)

=== Property Test Summary ===
Properties Passed: 5
Properties Failed: 0
Total Properties:  5
Total Iterations:  500

All properties passed!
```

## Requirements Coverage

- ✅ Requirement 7.1 - Invalid motion command rejection (NaN/Inf)
- ✅ Requirement 7.2 - Invalid mode handling
- ✅ Requirement 7.3 - Invalid parameter rejection (covered by Property 19 in params tests)
- ✅ Requirement 7.4 - Computational error handling
- ✅ Requirement 7.5 - No crash or undefined state on error
- ✅ Requirement 10.6 - Property-based testing

## Design Properties Coverage

- ✅ Property 17: Invalid Input Rejection
- ✅ Property 18: Invalid Mode Handling
- ✅ Property 20: Computational Error Safety

## Error Handling Mechanisms Tested

### 1. Input Validation
- NaN detection in motion commands
- Infinity detection in motion commands
- Rejection of invalid inputs
- Zero command output on invalid input

### 2. Mode Validation
- Invalid mode value detection
- Mode persistence on rejection
- Error return codes
- System recovery after invalid mode attempt

### 3. Computational Safety
- Overflow prevention
- Underflow handling
- Division by near-zero protection
- Extreme value handling
- Numerical stability

### 4. Error Recovery
- State preservation after errors
- No side effects from errors
- Continued operation after errors
- Multiple error resilience

## Integration with Other Tests

This test suite complements:

| Test Suite | Focus | Relationship |
|------------|-------|-------------|
| `test_kinematic_solver.cpp` | Unit tests for valid inputs | Error tests cover invalid inputs |
| `test_kinematic_solver_properties.cpp` | Properties for valid behavior | Error tests cover error behavior |
| `test_mode_manager.cpp` | Unit tests for mode switching | Error tests cover invalid modes |
| `test_4wis_params.cpp` | Unit tests for parameters | Error tests cover computational errors |

## Safety Guarantees

The property-based tests verify these safety guarantees:

1. **No Crash**: System never crashes on invalid input
2. **No Propagation**: NaN/Inf never propagate to output
3. **Safe State**: Errors always result in zero commands (safe state)
4. **Recovery**: System recovers fully after errors
5. **Stability**: Multiple errors don't degrade system
6. **Bounds**: Output always respects limits, even with extreme inputs

## Implementation Notes

### Mock Mode Manager

The tests include a simplified `ModeManager` class that replicates the behavior of the actual mode manager without ArduPilot dependencies:

```cpp
class ModeManager {
public:
    bool set_mode(SteeringMode mode);  // Returns false for invalid modes
    SteeringMode get_mode() const;     // Returns current mode
    static bool is_valid_mode(int mode_value);  // Validates mode values
};
```

### Zero Command Detection

```cpp
bool commands_are_zero(const WheelCommands& cmd) {
    for (int i = 0; i < 4; i++) {
        if (fabsf(cmd.wheel_speeds[i]) > TOLERANCE || 
            fabsf(cmd.steering_angles[i]) > TOLERANCE) {
            return false;
        }
    }
    return true;
}
```

## Edge Cases Covered

### Invalid Inputs
- Quiet NaN
- Signaling NaN (if supported)
- Positive infinity
- Negative infinity
- Mixed valid and invalid components

### Extreme Values
- Near-overflow values (1e8)
- Near-underflow values (1e-8)
- Near-zero denominators (1e-6)
- Extreme ratios (1e10:1)

### Mode Errors
- Negative mode values
- Mode values beyond valid range
- Very large mode values (99, 100, etc.)

### Computational Stress
- Large velocity × large dimensions
- Small velocity × small dimensions
- Large velocity × small limits
- Small dimensions × large angular velocity

## Validation Status

✅ **Task 5.4 Complete**

All required properties are implemented with:
- ✅ Property 17: Invalid input rejection (100 iterations)
- ✅ Property 18: Invalid mode handling (100 iterations)
- ✅ Property 20: Computational error safety (100 iterations)
- ✅ Additional property: Error recovery (100 iterations)
- ✅ Additional property: Multiple consecutive errors (100 iterations)
- ✅ Minimum 100 iterations per property test
- ✅ Comprehensive error scenario coverage
- ✅ Safety guarantee verification
- ✅ Detailed failure reporting

## Related Files

- `Rover/test_error_handling_properties.cpp` - Property-based test implementation
- `Rover/FourWIS_KinematicSolver.cpp` - Kinematic solver with error handling
- `Rover/FourWIS_DataStructures.h` - Data structures with validation methods
- `Rover/test_kinematic_solver.cpp` - Unit tests for kinematic solver
- `Rover/test_mode_manager.cpp` - Unit tests for mode manager
- `.kiro/specs/ardupilot-rover-4wis-integration/requirements.md` - Requirements
- `.kiro/specs/ardupilot-rover-4wis-integration/design.md` - Design specification

## Conclusion

The error handling property-based test suite provides strong confidence that:
- Invalid inputs are always handled safely
- Invalid modes are always rejected
- Computational errors never crash the system
- The system always recovers from errors
- Multiple errors don't degrade system stability
- All outputs remain within safe bounds

The implementation covers all required properties (17, 18, 20) plus additional properties for comprehensive error handling validation, ensuring robust and safe behavior even under adverse conditions.
