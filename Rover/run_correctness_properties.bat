@echo off
REM Script to compile and run correctness property-based tests
REM Feature: ardupilot-rover-4wis-integration
REM Task: 5.7 Create property-based tests for correctness properties

echo === Compiling Correctness Property Tests ===
g++ -std=c++11 -o test_correctness_properties.exe test_correctness_properties.cpp FourWIS_KinematicSolver.cpp -lm

if %ERRORLEVEL% NEQ 0 (
    echo Compilation failed!
    exit /b 1
)

echo.
echo === Running Correctness Property Tests ===
test_correctness_properties.exe

set EXIT_CODE=%ERRORLEVEL%

echo.
if %EXIT_CODE% EQU 0 (
    echo All correctness property tests passed!
) else (
    echo Some correctness property tests failed!
)

exit /b %EXIT_CODE%
