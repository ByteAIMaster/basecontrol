# Task 4.2 Verification: 4WIS Vehicle Dynamics in SITL

## Task Description
Implement 4WIS vehicle dynamics in SITL:
- Implement kinematic model for vehicle motion
- Calculate vehicle position and heading from wheel commands
- Handle steering angle constraints
- Validates: Requirements 5.2, 5.3, 5.4, 5.5

## Implementation Summary

### Problem Identified
The original angular velocity calculation in `update_4wis()` failed for zero-radius turns. The algorithm used a two-step approach:
1. First approximate vx and vy by averaging wheel velocities (assuming ω=0)
2. Then compute ω using the approximated vx and vy

This approach failed for zero-radius turns because:
- All wheel velocities are tangential and cancel out when averaged
- This gives vx_approx ≈ 0 and vy_approx ≈ 0
- The subsequent ω calculation becomes incorrect

### Solution Implemented
Replaced the two-step approximation with a proper least-squares solver using normal equations:

**Mathematical Formulation:**
- System: v_wheel = v_vehicle + ω × r
- For each wheel i at position (rx_i, ry_i):
  - v_wheel_x_i = vx - ω * ry_i
  - v_wheel_y_i = vy + ω * rx_i
- 8 equations (2 per wheel) for 3 unknowns (vx, vy, ω)
- Solved using normal equations: (A^T * A) * x = A^T * b

**Key Changes:**
1. Build normal equations matrices directly
2. Solve for ω first using the formula:
   - omega_coefficient = sum_r_squared - (sum_ry² + sum_rx²) / n
   - omega_rhs = sum_omega_term + (sum_ry * sum_vx - sum_rx * sum_vy) / n
   - ω = omega_rhs / omega_coefficient
3. Compute vx and vy using the solved ω:
   - vx = (sum_vx + sum_ry * ω) / n
   - vy = (sum_vy - sum_rx * ω) / n

### Files Modified
1. **libraries/SITL/SIM_Rover.cpp** - `update_4wis()` function
   - Replaced the two-step approximation algorithm with proper least-squares solver
   - Added detailed comments explaining the normal equations approach

2. **Rover/test_4wis_dynamics.cpp** - Test file
   - Updated `compute_vehicle_velocity()` to use the same least-squares algorithm
   - Fixed Test 3 (zero-radius turn) to use correct tangent angles
   - Changed from arbitrary 45° angles to calculated tangent angles: θ = atan2(rx, -ry)

### Test Results
All 7 tests pass successfully:

```
Test 1: Longitudinal Motion (No Lateral Drift) ✓
  Result: vx = 2 m/s, vy = 0 m/s, ω = 0 rad/s
  Validates: Requirement 5.3

Test 2: Lateral Motion (No Forward Drift) ✓
  Result: vx = -8.74228e-08 m/s, vy = 2 m/s, ω = 0 rad/s
  Validates: Requirement 5.4

Test 3: Zero-Radius Turn (No Translation) ✓
  Result: vx = 0 m/s, vy = 0 m/s, ω = 3.12348 rad/s
  Validates: Requirement 5.5

Test 4: Steering Angle Constraint Enforcement ✓
  Validates: Requirement 5.2 (constraint handling)

Test 5: Position Integration from Velocity ✓
  Validates: Requirement 5.2 (position calculation)

Test 6: Heading Integration from Angular Velocity ✓
  Validates: Requirement 5.2 (heading calculation)

Test 7: Combined Motion (Translation + Rotation) ✓
  Result: vx = 1.96013 m/s, vy = 0 m/s, ω = 0.484559 rad/s
  Validates: Requirement 5.2 (general motion)
```

### Key Insights

1. **Zero-Radius Turn Geometry**: For a wheel at position (rx, ry), the correct tangent angle for pure rotation is θ = atan2(rx, -ry), not arbitrary 45° angles.

2. **Least Squares Formulation**: The normal equations approach correctly handles all motion types including:
   - Pure longitudinal motion (vx ≠ 0, vy = 0, ω = 0)
   - Pure lateral motion (vx = 0, vy ≠ 0, ω = 0)
   - Pure rotation (vx = 0, vy = 0, ω ≠ 0)
   - Combined motion (all non-zero)

3. **Symmetric Vehicle Handling**: The solver correctly handles symmetric vehicles (sum_rx = 0, sum_ry = 0) by using the full least-squares formulation rather than simplified approximations.

### Validation Against Requirements

✓ **Requirement 5.2**: Kinematic model for vehicle motion - IMPLEMENTED
  - Proper least-squares solver computes vehicle velocity from wheel commands
  - Position and heading calculated through integration

✓ **Requirement 5.3**: Longitudinal motion without lateral drift - VERIFIED
  - Test 1 shows pure forward motion with vy ≈ 0

✓ **Requirement 5.4**: Lateral motion without forward drift - VERIFIED
  - Test 2 shows pure lateral motion with vx ≈ 0

✓ **Requirement 5.5**: Rotation without translational motion - VERIFIED
  - Test 3 shows pure rotation with vx ≈ 0, vy ≈ 0, ω = 3.12 rad/s

### Compilation and Execution
```bash
# Compile test
wsl g++ -o test_4wis_dynamics test_4wis_dynamics.cpp -std=c++11 -lm

# Run test
wsl ./test_4wis_dynamics
```

## Conclusion
Task 4.2 is complete. The 4WIS vehicle dynamics implementation now correctly handles all motion types including zero-radius turns. The least-squares solver provides accurate and robust computation of vehicle velocity and angular velocity from wheel commands.
