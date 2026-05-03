@echo off
REM Script to compile and run backward compatibility property-based tests
REM Feature: ardupilot-rover-4wis-integration
REM Task: 5.6 Create property-based tests for backward compatibility

echo === Compiling Backward Compatibility Property Tests ===
g++ -std=c++11 -o test_backward_compatibility_properties.exe ^
    test_backward_compatibility_properties.cpp ^
    FourWIS_KinematicSolver.cpp

if %ERRORLEVEL% neq 0 (
    echo Compilation failed!
    exit /b 1
)

echo.
echo === Running Backward Compatibility Property Tests ===
test_backward_compatibility_properties.exe

set EXIT_CODE=%ERRORLEVEL%

echo.
if %EXIT_CODE% equ 0 (
    echo All backward compatibility property tests passed!
) else (
    echo Some backward compatibility property tests failed!
)

exit /b %EXIT_CODE%
