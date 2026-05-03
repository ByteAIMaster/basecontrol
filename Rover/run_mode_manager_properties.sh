#!/bin/bash
# Script to compile and run mode manager property-based tests

echo "=== Compiling Mode Manager Property-Based Tests ==="
g++ -std=c++11 -o test_mode_manager_properties \
    test_mode_manager_properties.cpp \
    FourWIS_KinematicSolver.cpp -lm

if [ $? -eq 0 ]; then
    echo "Compilation successful!"
    echo ""
    echo "=== Running Tests ==="
    ./test_mode_manager_properties
    exit_code=$?
    echo ""
    if [ $exit_code -eq 0 ]; then
        echo "✅ All tests passed!"
    else
        echo "❌ Some tests failed!"
    fi
    exit $exit_code
else
    echo "❌ Compilation failed!"
    exit 1
fi
