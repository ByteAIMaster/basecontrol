@echo off
REM Script to compile and run mode manager property-based tests using WSL

echo === Compiling Mode Manager Property-Based Tests ===
wsl g++ -std=c++11 -o test_mode_manager_properties test_mode_manager_properties.cpp FourWIS_KinematicSolver.cpp -lm

if %ERRORLEVEL% EQU 0 (
    echo Compilation successful!
    echo.
    echo === Running Tests ===
    wsl ./test_mode_manager_properties
    if %ERRORLEVEL% EQU 0 (
        echo.
        echo All tests passed!
    ) else (
        echo.
        echo Some tests failed!
    )
) else (
    echo Compilation failed!
    exit /b 1
)
