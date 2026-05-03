# Property-Based Testing for 4WIS Kinematic Solver

## Overview

This document explains the property-based testing approach used to validate the 4WIS kinematic solver implementation.

## What is Property-Based Testing?

Property-based testing is a testing methodology that verifies universal correctness properties hold across many randomly generated inputs, rather than testing specific examples. Instead of writing:

```cpp
// Example-based test
assert(solve(1.0, 0.0, 0.0) == expected_output);
```

We write:

```cpp
// Property-based test
for (int i = 0; i < 100; i++) {
    float vx = random_float(-5.0, 5.0);
    WheelCommands cmd = solve(vx, 0.0, 0.0);
    assert(all_wheels_aligned_forward(cmd));  // Property that should always hold
}
```

## Benefits

1. **Broader Coverage**: Tests thousands of input combinations automatically
2. **Edge Case Discovery**: Random generation finds cases you might not think of
3. **Specification Validation**: Properties directly encode requirements
4. **Regression Detection**: Changes that break properties are caught immediately

## Properties vs. Examples

| Aspect | Example-Based Tests | Property-Based Tests |
|--------|-------------------|---------------------|
| Input | Fixed, hand-picked | Random, generated |
| Coverage | Specific cases | Broad input space |
| Maintenance | Update for each case | Update property logic |
| Failure Info | "Test X failed" | "Property violated at input Y" |

## 4WIS Kinematic Solver Properties

### Property 1: Output Completeness
**Invariant**: Every valid input produces exactly 4 wheel speeds and 4 steering angles.

```cpp
∀ (vx, vy, wz) ∈ valid_inputs:
    output = solve(vx, vy, wz)
    ⇒ |output.wheel_speeds| = 4 ∧ |output.steering_angles| = 4
```

### Property 2: Longitudinal Motion Alignment
**Alignment Property**: Pure forward/backward motion aligns all wheels forward.

```cpp
∀ vx ≠ 0:
    output = solve(vx, 0, 0)
    ⇒ ∀i ∈ [0,3]: output.steering_angles[i] ≈ 0° ∨ ±180°
    ∧ ∀i,j ∈ [0,3]: output.wheel_speeds[i] ≈ output.wheel_speeds[j]
```

### Property 3: Lateral Motion Alignment
**Alignment Property**: Pure sideways motion aligns all wheels perpendicular.

```cpp
∀ vy ≠ 0:
    output = solve(0, vy, 0)
    ⇒ ∀i ∈ [0,3]: output.steering_angles[i] ≈ ±90°
    ∧ ∀i,j ∈ [0,3]: output.wheel_speeds[i] ≈ output.wheel_speeds[j]
```

### Property 4: Zero-Radius Turn Alignment
**Geometric Property**: Rotation aligns wheels tangentially with proportional speeds.

```cpp
∀ wz ≠ 0:
    output = solve(0, 0, wz)
    ⇒ ∀i ∈ [0,3]: output.wheel_speeds[i] ∝ distance_from_center[i]
    ∧ wheels_tangent_to_rotation_circles(output.steering_angles)
```

### Property 5: Speed Limit Enforcement
**Constraint Property**: All wheel speeds respect the maximum speed limit.

```cpp
∀ (vx, vy, wz), max_speed:
    output = solve(vx, vy, wz, params{max_speed})
    ⇒ ∀i ∈ [0,3]: |output.wheel_speeds[i]| ≤ max_speed
```

### Property 6: Steering Angle Limit Enforcement
**Constraint Property**: All steering angles respect the maximum angle limit.

```cpp
∀ (vx, vy, wz), max_angle:
    output = solve(vx, vy, wz, params{max_angle})
    ⇒ ∀i ∈ [0,3]: |output.steering_angles[i]| ≤ max_angle
```

### Property 7: Output Bounds Invariant
**Invariant**: All outputs are within configured bounds.

```cpp
∀ (vx, vy, wz), params:
    output = solve(vx, vy, wz, params)
    ⇒ (∀i: |output.steering_angles[i]| ≤ params.max_angle)
    ∧ (∀i: |output.wheel_speeds[i]| ≤ params.max_speed)
```

## Test Implementation

### Random Input Generation

The test suite generates random inputs using C++ `<random>` library:

```cpp
std::random_device rd;
std::mt19937 gen(rd());

float random_float(float min, float max) {
    std::uniform_real_distribution<float> dist(min, max);
    return dist(gen);
}
```

### Input Ranges

| Parameter | Range | Rationale |
|-----------|-------|-----------|
| vx, vy | -10 to +10 m/s | Covers typical robot speeds and extremes |
| wz | -5 to +5 rad/s | Covers typical rotation rates |
| max_wheel_speed | 0.5 to 50 rad/s | Tests various motor capabilities |
| steering_angle_limit | 30° to 90° | Tests various mechanical constraints |

### Iteration Count

Each property is tested with **minimum 100 iterations** to ensure:
- Statistical confidence in property validity
- Coverage of diverse input combinations
- Detection of rare edge cases

### Tolerance Values

Floating-point comparisons use appropriate tolerances:

```cpp
const float TOLERANCE = 0.01f;  // 1% for general comparisons
const float ANGLE_TOLERANCE = 5.0f;  // 5° for angle alignment
const float SPEED_TOLERANCE = 0.05f;  // 5% for speed equality
```

## Running the Tests

### Compilation

```bash
g++ -std=c++11 -o test_kinematic_solver_properties \
    test_kinematic_solver_properties.cpp \
    FourWIS_KinematicSolver.cpp -lm
```

### Execution

```bash
./test_kinematic_solver_properties
```

### Expected Output

```
=== 4WIS Kinematic Solver Property-Based Tests ===
Minimum iterations per property: 100

[PASS] Property 1: Output Completeness (100 iterations)
[PASS] Property 2: Longitudinal Motion Alignment (100 iterations)
[PASS] Property 3: Lateral Motion Alignment (100 iterations)
[PASS] Property 4: Zero-Radius Turn Alignment (100 iterations)
[PASS] Property 5: Speed Limit Enforcement (100 iterations)
[PASS] Property 6: Steering Angle Limit Enforcement (100 iterations)
[PASS] Property 7: Output Bounds Invariant (100 iterations)

=== Property Test Summary ===
Properties Passed: 7
Properties Failed: 0
Total Properties:  7
Total Iterations:  700
```

## Interpreting Failures

When a property fails, the test output includes:

1. **Property Name**: Which property was violated
2. **Iteration Count**: How many iterations passed before failure
3. **Failure Info**: Specific details about the violation
4. **Input Values**: The random inputs that caused the failure (in detailed mode)

Example failure output:

```
[FAIL] Property 5: Speed Limit Enforcement (42 iterations)
       Wheel 2 speed = 52.3 exceeds limit 50.0
```

This indicates:
- Property 5 failed after 42 successful iterations
- Wheel 2 exceeded the speed limit
- The specific values that caused the failure

## Debugging Failed Properties

When a property fails:

1. **Note the failure info**: Understand which specific condition was violated
2. **Check the input range**: Are the random inputs realistic?
3. **Verify the property logic**: Is the property correctly encoded?
4. **Inspect the implementation**: Does the solver handle this case correctly?
5. **Add a unit test**: Create a specific test for the failing case
6. **Fix the implementation**: Correct the solver logic
7. **Re-run property tests**: Verify the fix doesn't break other properties

## Relationship to Unit Tests

Property-based tests complement unit tests:

| Test Type | Purpose | When to Use |
|-----------|---------|-------------|
| Unit Tests | Verify specific examples work correctly | Known edge cases, regression tests |
| Property Tests | Verify universal properties hold | General correctness, broad coverage |

Both are valuable:
- **Unit tests** catch specific bugs and document expected behavior
- **Property tests** catch unexpected bugs and validate general correctness

## Best Practices

1. **Start with simple properties**: Test basic invariants first
2. **Use appropriate tolerances**: Account for floating-point precision
3. **Generate realistic inputs**: Match real-world usage patterns
4. **Run enough iterations**: 100+ iterations for statistical confidence
5. **Document properties clearly**: Explain what each property validates
6. **Link to requirements**: Trace properties back to specifications
7. **Keep tests fast**: Property tests should run in seconds, not minutes

## References

- Design Document: `.kiro/specs/ardupilot-rover-4wis-integration/design.md`
- Requirements: `.kiro/specs/ardupilot-rover-4wis-integration/requirements.md`
- Implementation: `Rover/FourWIS_KinematicSolver.cpp`
- Unit Tests: `Rover/test_kinematic_solver.cpp`
- Property Tests: `Rover/test_kinematic_solver_properties.cpp`

## Future Enhancements

Potential improvements to the property-based test suite:

1. **Shrinking**: When a property fails, automatically find the minimal failing input
2. **Stateful Testing**: Test sequences of commands (mode switches, parameter changes)
3. **Metamorphic Properties**: Test relationships between different inputs
4. **Performance Properties**: Verify solver runs within time bounds
5. **Integration Properties**: Test SITL simulation matches kinematic model

## Conclusion

Property-based testing provides strong confidence in the 4WIS kinematic solver's correctness by:
- Testing thousands of input combinations automatically
- Validating universal properties from the specification
- Catching edge cases that manual testing might miss
- Providing clear failure diagnostics for debugging

The 7 properties implemented cover all critical aspects of the kinematic solver, ensuring it behaves correctly across the entire input space.
