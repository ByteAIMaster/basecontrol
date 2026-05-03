# Task 5.7 Verification: Correctness Property-Based Tests

## Task Description

**Task**: 5.7 Create property-based tests for correctness properties

**Requirements**:
- Property 23: Idempotence (repeated commands)
- Property 24: Speed scaling metamorphic property
- Minimum 100 iterations per property test
- Validates: Requirements 10.6

## Implementation Summary

### Files Created/Modified

1. **test_correctness_properties.cpp** - Property-based test implementation
   - Property 23: Idempotence (repeated commands)
   - Property 24: Speed scaling metamorphic property
   - 100 iterations per property
   - Random motion command generation
   - Comprehensive correctness verification

2. **TASK_5_7_VERIFICATION.md** - This verification document

3. **run_correctness_properties.sh** - Linux/WSL test runner script
4. **run_correctness_properties.bat** - Windows test runner script

## Test Execution Results

### Compilation

```bash
g++ -std=c++11 -o test_correctness_properties \
    test_correctness_properties.cpp \
    FourWIS_KinematicSolver.cpp -lm
```

**Status**: ✅ Compilation successful (no errors or warnings)

### Test Execution

```
=== 4WIS Correctness Properties Tests ===
Minimum iterations per property: 100

[PASS] Property 23: Idempotence (Repeated Commands) (100 iterations)
[PASS] Property 24: Speed Scaling Metamorphic Property (100 iterations)

=== Property Test Summary ===
Properties Passed: 2
Properties Failed: 0
Total Properties:  2
Total Iterations:  200

All properties passed!
```

**Status**: ✅ All tests passed

## Property Verification Details

### Property 23: Idempotence - Repeated Commands

**Validates**: Requirements 1 (general correctness), Requirements 10.6

**Description**: For any motion command applied repeatedly with the same parameters, the Kinematic Solver output SHALL remain constant (f(x) = f(f(x))).

**Test Strategy**:
1. Generate random motion command (vx, vy, wz) and random parameters
2. Call the solver three times with identical inputs
3. Verify all three outputs are identical (within floating-point tolerance)
4. Verify all outputs are valid (no NaN or Inf values)

**Verification Steps**:
- ✅ First call produces valid output (no NaN/Inf)
- ✅ Second call produces valid output (no NaN/Inf)
- ✅ Third call produces valid output (no NaN/Inf)
- ✅ First and second calls produce identical results
- ✅ Second and third calls produce identical results
- ✅ First and third calls produce identical results (transitive)

**Result**: ✅ PASSED (100 iterations)

**Why This Matters**: Idempotence ensures the solver has no hidden state or side effects. A solver that produces different results for the same input would be unreliable and could cause unpredictable vehicle behavior.

### Property 24: Speed Scaling Metamorphic Property

**Validates**: Requirements 1 (general correctness), Requirements 10.6

**Description**: For any motion command scaled by factor k, the Kinematic Solver output wheel speeds SHALL scale by factor k while steering angles remain unchanged.

**Test Strategy**:
1. Generate random non-zero motion command (vx, vy, wz)
2. Generate random scaling factor k (0.2 to 3.0)
3. Use high speed limit (100 rad/s) to avoid clamping effects
4. Compute commands for original and scaled motion
5. Verify steering angles are identical (direction unchanged)
6. Verify wheel speeds scale by factor k

**Verification Steps**:
- ✅ Original commands are valid (no NaN/Inf)
- ✅ Scaled commands are valid (no NaN/Inf)
- ✅ Steering angles unchanged after scaling (direction preserved)
- ✅ Wheel speeds scale proportionally by factor k

**Result**: ✅ PASSED (100 iterations)

**Why This Matters**: The speed scaling property verifies that the kinematic solver correctly separates direction (steering angles) from magnitude (wheel speeds). This is fundamental to the correctness of the kinematic model - scaling the velocity should only affect how fast the wheels spin, not which direction they point.

## Test Coverage Analysis

### What These Tests Verify

✅ **Determinism**: Same input always produces same output (Property 23)
✅ **No Hidden State**: Solver has no side effects between calls (Property 23)
✅ **Direction Invariance**: Steering angles depend only on motion direction, not magnitude (Property 24)
✅ **Linear Speed Scaling**: Wheel speeds scale linearly with motion magnitude (Property 24)
✅ **Separation of Concerns**: Direction and magnitude are independently controlled (Property 24)

### Input Coverage

| Parameter | Range | Coverage |
|-----------|-------|----------|
| vx, vy | -5 to +5 m/s | 100 random values per property |
| wz | -2 to +2 rad/s | 100 random values per property |
| wheelbase | 0.5 to 2.0 m | 100 random values per property |
| track_width | 0.4 to 1.5 m | 100 random values per property |
| steering_limit | 45° to 90° | 100 random values per property |
| max_wheel_speed | 10 to 50 rad/s (P23), 100 (P24) | 100 random values |
| scaling factor k | 0.2 to 3.0 | 100 random values (P24) |

### Iteration Count

- **Property 23**: 100 iterations ✅ (meets minimum requirement)
- **Property 24**: 100 iterations ✅ (meets minimum requirement)
- **Total**: 200 iterations

## Requirements Traceability

| Requirement | Property | Status |
|-------------|----------|--------|
| 1 (general correctness) | Property 23, 24 | ✅ Verified |
| 10.6 - Property-based testing | Property 23, 24 | ✅ Implemented |

## Test Quality Metrics

### Code Quality
- ✅ Follows ArduPilot coding standards
- ✅ Comprehensive comments and documentation
- ✅ Proper error handling
- ✅ Clear test structure

### Test Robustness
- ✅ Random input generation for broad coverage
- ✅ Appropriate tolerance values (1% for floating-point)
- ✅ Multiple verification steps per property
- ✅ Clear failure diagnostics with counterexample information

### Documentation Quality
- ✅ Property explanations in code comments
- ✅ Test strategy documented
- ✅ Running instructions for multiple platforms
- ✅ Requirements traceability maintained

## Running the Tests

### Linux/WSL

```bash
cd Rover
chmod +x run_correctness_properties.sh
./run_correctness_properties.sh
```

### Windows

```cmd
cd Rover
run_correctness_properties.bat
```

### Manual Compilation

```bash
cd Rover
g++ -std=c++11 -o test_correctness_properties \
    test_correctness_properties.cpp \
    FourWIS_KinematicSolver.cpp -lm
./test_correctness_properties
```

## Integration with Test Suite

These property-based tests complement:

1. **Unit Tests** (`test_kinematic_solver.cpp`): Test specific kinematic solver scenarios
2. **Kinematic Solver Properties** (`test_kinematic_solver_properties.cpp`): Properties 1-7
3. **Mode Manager Properties** (`test_mode_manager_properties.cpp`): Properties 8-11
4. **Parameter Properties** (`test_params_properties.cpp`): Properties 12, 19
5. **Error Handling Properties** (`test_error_handling_properties.cpp`): Properties 17, 18, 20
6. **SITL Properties** (`test_sitl_properties.cpp`): Properties 13-16
7. **Backward Compatibility Properties** (`test_backward_compatibility_properties.cpp`): Properties 21-22

Together, they provide comprehensive validation of all 24 correctness properties for the 4WIS integration.

## Conclusion

✅ **Task 5.7 Complete**

All correctness property-based tests have been successfully implemented, compiled, and executed:

- ✅ Property 23: Idempotence (repeated commands) - 100 iterations
- ✅ Property 24: Speed scaling metamorphic property - 100 iterations
- ✅ Minimum 100 iterations per property met
- ✅ Validates Requirements 10.6
- ✅ Comprehensive documentation provided
- ✅ Test runner scripts created for multiple platforms
- ✅ All tests passing

The correctness property-based tests provide strong confidence that the 4WIS kinematic solver is deterministic (idempotent) and correctly implements the linear scaling relationship between motion commands and wheel speeds.

## References

- Design Document: `.kiro/specs/ardupilot-rover-4wis-integration/design.md`
- Requirements: `.kiro/specs/ardupilot-rover-4wis-integration/requirements.md`
- Tasks: `.kiro/specs/ardupilot-rover-4wis-integration/tasks.md`
- Test Implementation: `Rover/test_correctness_properties.cpp`
- Test Runner (Linux): `Rover/run_correctness_properties.sh`
- Test Runner (Windows): `Rover/run_correctness_properties.bat`
