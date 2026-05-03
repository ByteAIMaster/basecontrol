# Property-Based Testing for 4WIS Mode Manager

## Overview

This document explains the property-based testing approach used to validate the 4WIS Mode Manager implementation. The mode manager is responsible for selecting and switching between steering modes (DIFFERENTIAL, ACKERMANN, 4WIS) and routing motion commands to the appropriate kinematic solver.

## What is Property-Based Testing?

Property-based testing is a testing methodology that verifies universal correctness properties hold across many randomly generated inputs, rather than testing specific examples. Instead of writing:

```cpp
// Example-based test
manager.set_mode(STEERING_MODE_4WIS);
assert(manager.get_mode() == STEERING_MODE_4WIS);
```

We write:

```cpp
// Property-based test
for (int i = 0; i < 100; i++) {
    SteeringMode mode = random_mode();
    manager.set_mode(mode);
    assert(manager.get_mode() == mode);  // Property that should always hold
}
```

## Benefits

1. **Broader Coverage**: Tests hundreds of mode switch combinations automatically
2. **Edge Case Discovery**: Random generation finds transition scenarios you might not think of
3. **Specification Validation**: Properties directly encode requirements
4. **Regression Detection**: Changes that break properties are caught immediately

## Mode Manager Properties

### Property 8: Mode Activation
**Invariant**: When 4WIS mode is activated, the 4WIS kinematic solver is used for all subsequent commands.

```cpp
∀ motion_command:
    manager.set_mode(STEERING_MODE_4WIS)
    ⇒ manager.solve(motion_command) uses 4WIS solver
```

**Test Strategy**:
- Switch to 4WIS mode
- Generate random non-zero motion commands
- Verify non-zero wheel commands are produced (proving 4WIS solver was called)
- Verify commands are valid (no NaN/Inf)

### Property 9: Mode Deactivation
**Invariant**: When switching away from 4WIS mode, the 4WIS solver is not invoked.

```cpp
∀ mode ∈ {DIFFERENTIAL, ACKERMANN}:
    manager.set_mode(STEERING_MODE_4WIS)
    manager.set_mode(mode)
    ⇒ manager.solve(motion_command) does NOT use 4WIS solver
```

**Test Strategy**:
- Start in 4WIS mode
- Switch to DIFFERENTIAL or ACKERMANN
- Verify zero commands are returned (proving 4WIS solver was NOT called)

### Property 10: Mode State Consistency
**Invariant**: The mode manager always returns the most recently set mode.

```cpp
∀ mode_sequence:
    for each mode in mode_sequence:
        manager.set_mode(mode)
        assert(manager.get_mode() == mode)
        manager.solve(...)  // Should not affect mode
        assert(manager.get_mode() == mode)
```

**Test Strategy**:
- Perform random sequences of 1-10 mode switches
- After each switch, verify get_mode() returns expected mode
- Call solve() and verify mode remains unchanged
- Verify final mode matches last set mode

### Property 11: Mode Transition Smoothness
**Invariant**: Mode transitions don't cause invalid states or discontinuities.

```cpp
∀ mode1, mode2, motion_command:
    manager.set_mode(mode1)
    cmd1 = manager.solve(motion_command)
    manager.set_mode(mode2)
    cmd2 = manager.solve(motion_command)
    ⇒ cmd1.is_valid() ∧ cmd2.is_valid()
```

**Test Strategy**:
- Start in random mode
- Get commands before mode switch
- Switch to different mode
- Get commands after mode switch with same motion command
- Verify both commands are valid (no NaN/Inf)

## Test Implementation

### Random Input Generation

The test suite generates random inputs using C++ `<random>` library:

```cpp
std::random_device rd;
std::mt19937 gen(rd());

SteeringMode random_mode() {
    return static_cast<SteeringMode>(random_int(0, 2));
}

float random_float(float min, float max) {
    std::uniform_real_distribution<float> dist(min, max);
    return dist(gen);
}
```

### Input Ranges

| Parameter | Range | Rationale |
|-----------|-------|-----------|
| vx, vy | -5 to +5 m/s | Covers typical robot speeds |
| wz | -2 to +2 rad/s | Covers typical rotation rates |
| mode | DIFFERENTIAL, ACKERMANN, 4WIS | All valid modes |
| mode_sequence_length | 1 to 10 | Tests various transition patterns |

### Iteration Count

Each property is tested with **minimum 100 iterations** to ensure:
- Statistical confidence in property validity
- Coverage of diverse mode switch combinations
- Detection of rare edge cases

### Tolerance Values

Floating-point comparisons use appropriate tolerances:

```cpp
const float TOLERANCE = 0.01f;  // 1% for general comparisons
const float SMOOTHNESS_TOLERANCE = 0.2f;  // 20% for speed changes
const float ANGLE_DISCONTINUITY = M_PI / 4.0f;  // 45° threshold
```

## Running the Tests

### Prerequisites
- C++ compiler with C++11 support (g++, clang++, or MSVC)
- Standard C++ library with `<random>` support

### Quick Start (Linux/WSL)

```bash
cd Rover
chmod +x run_mode_manager_properties.sh
./run_mode_manager_properties.sh
```

### Quick Start (Windows)

```cmd
cd Rover
run_mode_manager_properties.bat
```

### Manual Compilation

#### Linux/WSL:
```bash
cd Rover
g++ -std=c++11 -o test_mode_manager_properties \
    test_mode_manager_properties.cpp \
    FourWIS_KinematicSolver.cpp -lm
./test_mode_manager_properties
```

#### Windows (MinGW):
```cmd
cd Rover
g++ -std=c++11 -o test_mode_manager_properties.exe ^
    test_mode_manager_properties.cpp ^
    FourWIS_KinematicSolver.cpp
test_mode_manager_properties.exe
```

### Expected Output

```
=== 4WIS Mode Manager Property-Based Tests ===
Minimum iterations per property: 100

[PASS] Property 8: Mode Activation (100 iterations)
[PASS] Property 9: Mode Deactivation (100 iterations)
[PASS] Property 10: Mode State Consistency (100 iterations)
[PASS] Property 11: Mode Transition Smoothness (100 iterations)

=== Property Test Summary ===
Properties Passed: 4
Properties Failed: 0
Total Properties:  4
Total Iterations:  400

All properties passed!
```

## Interpreting Failures

When a property fails, the test output includes:

1. **Property Name**: Which property was violated
2. **Iteration Count**: How many iterations passed before failure
3. **Failure Info**: Specific details about the violation

Example failure output:

```
[FAIL] Property 10: Mode State Consistency (42 iterations)
       Mode changed after solve() call
```

This indicates:
- Property 10 failed after 42 successful iterations
- The mode state changed unexpectedly during a solve() call
- This violates the consistency requirement

## Debugging Failed Properties

When a property fails:

1. **Note the failure info**: Understand which specific condition was violated
2. **Check the iteration count**: Was it an early failure or after many iterations?
3. **Verify the property logic**: Is the property correctly encoded?
4. **Inspect the implementation**: Does the mode manager handle this case correctly?
5. **Add a unit test**: Create a specific test for the failing case
6. **Fix the implementation**: Correct the mode manager logic
7. **Re-run property tests**: Verify the fix doesn't break other properties

## Relationship to Unit Tests

Property-based tests complement unit tests:

| Test Type | Purpose | When to Use |
|-----------|---------|-------------|
| Unit Tests | Verify specific examples work correctly | Known scenarios, regression tests |
| Property Tests | Verify universal properties hold | General correctness, broad coverage |

The mode manager has both:
- **Unit tests** (`test_mode_manager.cpp`): 12 specific tests for known scenarios
- **Property tests** (`test_mode_manager_properties.cpp`): 4 properties × 100 iterations

Both are valuable:
- **Unit tests** catch specific bugs and document expected behavior
- **Property tests** catch unexpected bugs and validate general correctness

## Test Coverage Comparison

### Unit Tests Coverage
- ✅ Enum values
- ✅ Initialization
- ✅ Mode setting/getting
- ✅ Mode validation
- ✅ Invalid mode handling
- ✅ Mode idempotence
- ✅ Mode to string conversion
- ✅ Solver routing for each mode
- ✅ Missing parameters handling
- ✅ Mode persistence

### Property Tests Coverage
- ✅ Mode activation (100 random scenarios)
- ✅ Mode deactivation (100 random scenarios)
- ✅ Mode state consistency (100 random sequences)
- ✅ Mode transition smoothness (100 random transitions)

### Combined Coverage
Together, the unit tests and property tests provide:
- **Specific scenario validation**: Known edge cases are tested
- **Universal property validation**: Properties hold across all inputs
- **Regression protection**: Changes that break either test type are caught
- **Documentation**: Unit tests document expected behavior, properties document invariants

## Best Practices

1. **Start with simple properties**: Test basic invariants first
2. **Use appropriate tolerances**: Account for floating-point precision
3. **Generate realistic inputs**: Match real-world usage patterns
4. **Run enough iterations**: 100+ iterations for statistical confidence
5. **Document properties clearly**: Explain what each property validates
6. **Link to requirements**: Trace properties back to specifications
7. **Keep tests fast**: Property tests should run in seconds, not minutes

## Implementation Details

### Helper Functions

The test suite includes several helper functions:

```cpp
// Random generation
SteeringMode random_mode();
float random_float(float min, float max);
int random_int(int min, int max);

// Command validation
bool commands_are_zero(const WheelCommands& cmd);
bool commands_are_nonzero(const WheelCommands& cmd);
bool commands_are_smooth(const WheelCommands& cmd1, const WheelCommands& cmd2);

// Comparison
bool float_equal(float a, float b, float tolerance);
```

### Test Structure

Each property test follows a consistent pattern:

```cpp
void property_X() {
    bool passed = true;
    std::string failure_info;
    
    // Setup parameters
    FourWISParams params;
    params.wheelbase = 1.0f;
    params.track_width = 0.8f;
    params.steering_angle_limit = 90.0f;
    params.max_wheel_speed = 50.0f;
    
    // Run iterations
    for (int i = 0; i < MIN_ITERATIONS; i++) {
        // 1. Generate random inputs
        // 2. Execute operations
        // 3. Verify property holds
        // 4. Break on failure with diagnostic info
    }
    
    // Report results
    print_property_result("Property X: ...", passed, MIN_ITERATIONS, failure_info);
}
```

## Requirements Traceability

Each property is linked to specific requirements:

| Property | Requirements | Description |
|----------|-------------|-------------|
| Property 8 | 2.2, 2.4 | Mode activation and 4WIS solver invocation |
| Property 9 | 2.5, 8.2 | Mode deactivation and solver routing |
| Property 10 | 2.6 | Mode state queryability and consistency |
| Property 11 | 2.3, 8.5 | Mode transition smoothness and stability |

All properties validate **Requirement 10.6**: Property-based testing.

## Future Enhancements

Potential improvements to the property-based test suite:

1. **Shrinking**: When a property fails, automatically find the minimal failing input
2. **Stateful Testing**: Test longer sequences of mode switches and commands
3. **Metamorphic Properties**: Test relationships between different mode sequences
4. **Performance Properties**: Verify mode switches complete within time bounds
5. **Integration Properties**: Test mode manager with actual SITL simulation

## Conclusion

Property-based testing provides strong confidence in the 4WIS Mode Manager's correctness by:
- Testing hundreds of mode switch combinations automatically
- Validating universal properties from the specification
- Catching edge cases that manual testing might miss
- Providing clear failure diagnostics for debugging

The 4 properties implemented cover all critical aspects of mode management, ensuring it behaves correctly across all possible mode transitions and motion commands.

## References

- Design Document: `.kiro/specs/ardupilot-rover-4wis-integration/design.md`
- Requirements: `.kiro/specs/ardupilot-rover-4wis-integration/requirements.md`
- Mode Manager Implementation: `Rover/FourWIS_ModeManager.cpp`
- Mode Manager Header: `Rover/FourWIS_ModeManager.h`
- Unit Tests: `Rover/test_mode_manager.cpp`
- Property Tests: `Rover/test_mode_manager_properties.cpp`
- Verification Document: `Rover/TASK_5_2_VERIFICATION.md`
- Kinematic Solver Property Tests: `Rover/test_kinematic_solver_properties.cpp`

## Related Documentation

- [Property-Based Testing for Kinematic Solver](PROPERTY_BASED_TESTING_README.md)
- [Mode Manager Unit Tests](test_mode_manager.cpp)
- [Kinematic Solver Property Tests](test_kinematic_solver_properties.cpp)
- [Task 5.2 Verification](TASK_5_2_VERIFICATION.md)
