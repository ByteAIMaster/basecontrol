#!/bin/bash
# Script to compile and run SITL property-based tests

echo "=== Compiling SITL Property Tests ==="
g++ -std=c++11 -o test_sitl_properties test_sitl_properties.cpp -lm

if [ $? -ne 0 ]; then
    echo "Compilation failed!"
    exit 1
fi

echo ""
echo "=== Running SITL Property Tests ==="
./test_sitl_properties

exit $?
