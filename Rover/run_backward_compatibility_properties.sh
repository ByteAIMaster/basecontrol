#!/bin/bash

# Script to compile and run backward compatibility property-based tests
# Feature: ardupilot-rover-4wis-integration
# Task: 5.6 Create property-based tests for backward compatibility

echo "=== Compiling Backward Compatibility Property Tests ==="
g++ -std=c++11 -o test_backward_compatibility_properties \
    test_backward_compatibility_properties.cpp \
    FourWIS_KinematicSolver.cpp -lm

if [ $? -ne 0 ]; then
    echo "Compilation failed!"
    exit 1
fi

echo ""
echo "=== Running Backward Compatibility Property Tests ==="
./test_backward_compatibility_properties

exit_code=$?

echo ""
if [ $exit_code -eq 0 ]; then
    echo "✓ All backward compatibility property tests passed!"
else
    echo "✗ Some backward compatibility property tests failed!"
fi

exit $exit_code
