/*
   This program is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.

   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
   GNU General Public License for more details.

   You should have received a copy of the GNU General Public License
   along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

/*
 * Unit tests for 4WIS parameter validation
 * 
 * This file contains basic unit tests to verify that parameter validation
 * works correctly for 4WIS parameters.
 * 
 * To run these tests, compile with the test framework and execute.
 */

#include "Rover.h"

// Test steering limit validation
void test_steering_limit_validation()
{
    Rover rover;
    
    // Test valid values
    assert(rover.validate_4wis_steer_limit(0.0f) == true);
    assert(rover.validate_4wis_steer_limit(90.0f) == true);
    assert(rover.validate_4wis_steer_limit(180.0f) == true);
    assert(rover.validate_4wis_steer_limit(45.0f) == true);
    
    // Test invalid values
    assert(rover.validate_4wis_steer_limit(-1.0f) == false);
    assert(rover.validate_4wis_steer_limit(181.0f) == false);
    assert(rover.validate_4wis_steer_limit(-90.0f) == false);
    assert(rover.validate_4wis_steer_limit(360.0f) == false);
}

// Test speed limit validation
void test_speed_limit_validation()
{
    Rover rover;
    
    // Test valid values
    assert(rover.validate_4wis_speed_limit(1.0f) == true);
    assert(rover.validate_4wis_speed_limit(50.0f) == true);
    assert(rover.validate_4wis_speed_limit(100.0f) == true);
    assert(rover.validate_4wis_speed_limit(0.1f) == true);
    
    // Test invalid values
    assert(rover.validate_4wis_speed_limit(0.0f) == false);
    assert(rover.validate_4wis_speed_limit(-1.0f) == false);
    assert(rover.validate_4wis_speed_limit(-50.0f) == false);
}

// Test wheelbase validation
void test_wheelbase_validation()
{
    Rover rover;
    
    // Test valid values
    assert(rover.validate_4wis_wheelbase(0.1f) == true);
    assert(rover.validate_4wis_wheelbase(1.0f) == true);
    assert(rover.validate_4wis_wheelbase(5.0f) == true);
    assert(rover.validate_4wis_wheelbase(2.5f) == true);
    
    // Test invalid values
    assert(rover.validate_4wis_wheelbase(0.0f) == false);
    assert(rover.validate_4wis_wheelbase(-1.0f) == false);
    assert(rover.validate_4wis_wheelbase(-0.5f) == false);
}

// Test track width validation
void test_track_width_validation()
{
    Rover rover;
    
    // Test valid values
    assert(rover.validate_4wis_track_width(0.1f) == true);
    assert(rover.validate_4wis_track_width(0.8f) == true);
    assert(rover.validate_4wis_track_width(5.0f) == true);
    assert(rover.validate_4wis_track_width(1.5f) == true);
    
    // Test invalid values
    assert(rover.validate_4wis_track_width(0.0f) == false);
    assert(rover.validate_4wis_track_width(-1.0f) == false);
    assert(rover.validate_4wis_track_width(-0.8f) == false);
}

// Main test runner
int main()
{
    test_steering_limit_validation();
    test_speed_limit_validation();
    test_wheelbase_validation();
    test_track_width_validation();
    
    printf("All 4WIS parameter validation tests passed!\n");
    return 0;
}
