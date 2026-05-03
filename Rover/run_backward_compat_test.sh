#!/bin/bash
cd "$(dirname "$0")"
g++ -std=c++11 -o test_backward_compatibility_properties test_backward_compatibility_properties.cpp FourWIS_KinematicSolver.cpp -lm
./test_backward_compatibility_properties
