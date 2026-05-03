#!/bin/bash

# Script to compile and run correctness property-based tests
# Feature: ardupilot-rover-4wis-integration
# Task: 5.7 Create property-based tests for correctness properties

echo "=== Compiling Correctness Property Tests ==="
g++ -std=c++11 -o test_correctness_properties \
    test_correctness_properties.cpp \
    FourWIS_KinematicSolver.cpp -lm

if [ $? -ne 0 ]; then
    echo "Compilation failed!"
    exit 1
fi

echo ""
echo "=== Running Correctness Property Tests ==="
./test_correctness_properties

exit_code=$?

echo ""
if [ $exit_code -eq 0 ]; then
    echo "✓ All correctness property tests passed!"
else
    echo "✗ Some correctness property tests failed!"
fi

exit $exit_code
