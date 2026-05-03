#include "Rover.h"

#include <AP_HAL/AP_HAL.h>
#include <SRV_Channel/SRV_Channel.h>

namespace {

SRV_Channel::Aux_servo_function_t fourwis_speed_function(uint8_t wheel_id)
{
    return SRV_Channels::get_motor_function(wheel_id);
}

SRV_Channel::Aux_servo_function_t fourwis_steering_function(uint8_t wheel_id)
{
    return SRV_Channels::get_motor_function(wheel_id + 4);
}

SRV_Channel::Aux_servo_function_t fourwis_seed_function(uint8_t motor_id)
{
    return SRV_Channels::get_motor_function(motor_id + 8);
}

SRV_Channel::Aux_servo_function_t fourwis_implement_function()
{
    return SRV_Channels::get_motor_function(12);
}

SRV_Channel::Aux_servo_function_t fourwis_marker_function()
{
    return SRV_Channels::get_motor_function(13);
}

constexpr uint8_t kFourWISDriveModeHold = 0;
constexpr uint8_t kFourWISDriveModeCrab = 3;
constexpr uint8_t kFourWISDriveModeAutoPath = 4;
constexpr uint8_t kFourWISDriveModeHeadlandTurn = 5;
constexpr uint8_t kFourWISWorkModeNone = 0;
constexpr uint8_t kFourWISHeadlandTurnNone = 0;
constexpr uint8_t kFourWISHeadlandTurnPivot180ThenShift = 1;
constexpr uint8_t kFourWISHeadlandTurnUTurn = 2;
constexpr uint8_t kFourWISHeadlandTurnCrabShiftOnly = 3;
constexpr uint8_t kFourWISAutoIdle = 0;
constexpr uint8_t kFourWISAutoRowWorking = 1;
constexpr uint8_t kFourWISAutoImplementRaise = 2;
constexpr uint8_t kFourWISAutoHeadlandTurn = 3;
constexpr uint8_t kFourWISAutoLineShift = 4;
constexpr uint8_t kFourWISAutoImplementLower = 5;
constexpr uint8_t kFourWISAutoCompleted = 6;
constexpr uint8_t kFourWISAutoPaused = 7;
constexpr uint8_t kFourWISAutoFaultHold = 8;
constexpr uint8_t kFourWISImplementRaise = 1;
constexpr uint8_t kFourWISImplementLower = 2;
constexpr uint8_t kFourWISImplementHoldPosition = 3;
constexpr uint32_t kFourWISEstopBit = 1U << 2;
constexpr uint32_t kFourWISControlTimeoutBit = 1U << 6;
constexpr uint32_t kFourWISNavigationFaultBit = 1U << 8;
constexpr uint32_t kFourWISAutoCompleteBit = 1U << 9;
constexpr float kFourWISRequiredAutoAccuracyM = 0.02f;
constexpr float kFourWISDefaultRowLengthM = 10.0f;
constexpr float kFourWISDefaultShiftSpeedMps = 0.4f;
constexpr float kFourWISDefaultTurnRateRadps = 0.8f;
constexpr float kFourWISMaxAutoSpeedMps = 1.67f;
constexpr float kFourWISTurnYawToleranceRad = radians(5.0f);
constexpr float kFourWISTurnMinFeedbackProgressRad = static_cast<float>(M_PI) * 0.5f;
constexpr float kFourWISTurnFallbackProgressRad = static_cast<float>(M_PI) * 1.25f;
constexpr float kFourWISDefaultRowEndToleranceM = 0.10f;

bool fourwis_headland_turns_vehicle(uint8_t headland_turn)
{
    return headland_turn == kFourWISHeadlandTurnPivot180ThenShift ||
           headland_turn == kFourWISHeadlandTurnUTurn;
}

float fourwis_row_vx_sign(uint8_t headland_turn, uint16_t current_pass)
{
    if (fourwis_headland_turns_vehicle(headland_turn)) {
        return 1.0f;
    }
    return (current_pass % 2U) == 0U ? 1.0f : -1.0f;
}

float fourwis_row_heading_rad(const FourWISRuntimeState &state, float fallback_yaw_rad, float row_vx_sign)
{
    if (state.auto_use_planned_heading) {
        return wrap_PI(state.auto_base_row_heading_rad + ((state.auto_current_pass % 2U) == 0U ? 0.0f : static_cast<float>(M_PI)));
    }
    return wrap_PI(fallback_yaw_rad + (row_vx_sign < 0.0f ? static_cast<float>(M_PI) : 0.0f));
}

float fourwis_gps_row_progress_m(const Location &current_loc, const FourWISRuntimeState &state)
{
    if (!state.auto_row_origin_valid || !current_loc.initialised()) {
        return -1.0f;
    }

    Location row_start;
    row_start.lat = state.auto_row_start_lat;
    row_start.lng = state.auto_row_start_lng;

    const Vector2f ne = row_start.get_distance_NE(current_loc);
    return ne.x * cosf(state.auto_row_heading_rad) + ne.y * sinf(state.auto_row_heading_rad);
}

} // namespace

/*****************************************
    Set the flight control servos based on the current calculated values
*****************************************/
void Rover::set_servos(void)
{
    // Check if 4WIS mode is enabled
    if (g.sched_4wis_mode) {
        fourwis_update_steering();
        fourwis_update_work_outputs();
        return;
    }

    // send output signals to motors
    if (motor_test) {
        motor_test_output();
    } else {
        // get ground speed
        float speed = 0.0f;
        g2.attitude_control.get_forward_speed(speed);

        g2.motors.output(arming.is_armed(), speed, G_Dt);
    }
}

void Rover::fourwis_update_work_outputs(void)
{
    if (!g.sched_4wis_mode) {
        return;
    }

    const uint32_t now_ms = AP_HAL::millis();

    if ((custom_protocol_state.fault_bits & kFourWISEstopBit) != 0) {
        for (uint8_t i = 0; i < 4; i++) {
            fourwis_set_seed_motor(i, 0.0f);
        }
        fourwis_set_implement_output(0.0f);
        fourwis_set_marker_output(0.0f);
        return;
    }

    float seed_output = 0.0f;
    if (custom_protocol_state.work_mode == 1 && custom_protocol_state.seed_motor_count > 0) {
        seed_output = custom_protocol_state.seed_motor_rate;
        if (custom_protocol_state.seed_sync_with_speed != 0 && custom_protocol_state.seed_target_speed > 0.01f) {
            const float speed_ratio = constrain_float(
                fabsf(fourwis_state.desired_vx) / custom_protocol_state.seed_target_speed,
                0.0f,
                1.5f);
            seed_output *= speed_ratio;
        }
    }

    for (uint8_t i = 0; i < 4; i++) {
        fourwis_set_seed_motor(i, i < custom_protocol_state.seed_motor_count ? seed_output : 0.0f);
    }

    float implement_output = 0.0f;
    switch (custom_protocol_state.implement_action) {
    case 1: // RAISE
        implement_output = 1000.0f;
        custom_protocol_state.implement_position_pct = 100.0f;
        break;
    case 2: // LOWER
        implement_output = -1000.0f;
        custom_protocol_state.implement_position_pct = constrain_float(
            custom_protocol_state.implement_position_pct,
            0.0f,
            100.0f);
        break;
    case 3: // HOLD_POSITION
        implement_output = 0.0f;
        break;
    default:
        implement_output = 0.0f;
        break;
    }
    fourwis_set_implement_output(implement_output);

    if (custom_protocol_state.marker_active && now_ms > custom_protocol_state.marker_until_ms) {
        custom_protocol_state.marker_active = false;
        custom_protocol_state.marker_output_pct = 0.0f;
    }
    fourwis_set_marker_output(custom_protocol_state.marker_active ? custom_protocol_state.marker_output_pct : 0.0f);
}

/*****************************************
    4WIS (Four-Wheel Independent Steering) Implementation
*****************************************/

// Initialize 4WIS system
void Rover::fourwis_init(void)
{
    // Validate 4WIS parameters before initialization
    if (!validate_4wis_params()) {
        gcs().send_text(MAV_SEVERITY_ERROR, "4WIS: Parameter validation failed, 4WIS disabled");
        g.sched_4wis_mode.set_and_save(0);
        return;
    }

    if (!g.sched_4wis_mode) {
        // 4WIS mode is disabled, set Mode Manager to DIFFERENTIAL (default)
        steering_mode_manager.set_mode(STEERING_MODE_DIFFERENTIAL);
        return;
    }

    // Calculate wheel positions relative to vehicle center
    // Assuming standard 4-wheel configuration:
    // FL (Front-Left), FR (Front-Right), RL (Rear-Left), RR (Rear-Right)
    
    float half_wheelbase = g.sched_4wis_wheelbase / 2.0f;
    float half_track = g.sched_4wis_track_width / 2.0f;

    // Front-Left wheel
    fourwis_state.positions[0].x = half_wheelbase;
    fourwis_state.positions[0].y = half_track;

    // Front-Right wheel
    fourwis_state.positions[1].x = half_wheelbase;
    fourwis_state.positions[1].y = -half_track;

    // Rear-Left wheel
    fourwis_state.positions[2].x = -half_wheelbase;
    fourwis_state.positions[2].y = half_track;

    // Rear-Right wheel
    fourwis_state.positions[3].x = -half_wheelbase;
    fourwis_state.positions[3].y = -half_track;

    // Initialize wheel commands
    for (int i = 0; i < 4; i++) {
        fourwis_state.wheels[i].speed = 0.0f;
        fourwis_state.wheels[i].steering_angle = 0.0f;

        const SRV_Channel::Aux_servo_function_t speed_fn = fourwis_speed_function(i);
        const SRV_Channel::Aux_servo_function_t steering_fn = fourwis_steering_function(i);

        SRV_Channels::set_range(speed_fn, 1000);
        SRV_Channels::set_angle(steering_fn, static_cast<uint16_t>(g.sched_4wis_steer_limit * 100.0f));
        SRV_Channels::set_output_scaled(speed_fn, 0.0f);
        SRV_Channels::set_output_scaled(steering_fn, 0.0f);

        if (!SRV_Channels::function_assigned(speed_fn)) {
            gcs().send_text(MAV_SEVERITY_WARNING, "4WIS: SERVOx_FUNCTION Motor%d not assigned for wheel speed", i + 1);
        }
        if (!SRV_Channels::function_assigned(steering_fn)) {
            gcs().send_text(MAV_SEVERITY_WARNING, "4WIS: SERVOx_FUNCTION Motor%d not assigned for wheel steering", i + 5);
        }
    }

    fourwis_state.desired_vx = 0.0f;
    fourwis_state.desired_vy = 0.0f;
    fourwis_state.desired_omega = 0.0f;
    fourwis_state.initialized = true;

    // Set Mode Manager to 4WIS mode
    steering_mode_manager.set_mode(STEERING_MODE_4WIS);

    gcs().send_text(MAV_SEVERITY_INFO, "4WIS: Initialized successfully");
}

// Calculate wheel commands based on desired velocities
// Uses 4WIS kinematics: v_xi = v_x - omega * y_i, v_yi = v_y + omega * x_i
void Rover::fourwis_calculate_wheel_commands(float desired_vx, float desired_vy, float desired_omega)
{
    if (!g.sched_4wis_mode || !fourwis_state.initialized) {
        return;
    }

    // Store desired velocities
    fourwis_state.desired_vx = desired_vx;
    fourwis_state.desired_vy = desired_vy;
    fourwis_state.desired_omega = desired_omega;

    // Calculate wheel velocities using 4WIS kinematics
    for (int i = 0; i < 4; i++) {
        float wheel_x = fourwis_state.positions[i].x;
        float wheel_y = fourwis_state.positions[i].y;

        // Velocity components at wheel position
        float v_xi = desired_vx - desired_omega * wheel_y;
        float v_yi = desired_vy + desired_omega * wheel_x;

        // Calculate wheel speed (magnitude of velocity vector)
        float wheel_speed = sqrtf(v_xi * v_xi + v_yi * v_yi);

        // Apply speed limit. Wheel speed is signed when reversing the wheel
        // avoids steering angles beyond the mechanical travel.

        // Calculate steering angle (atan2 gives angle in radians)
        float steering_angle = atan2f(v_yi, v_xi);

        if (steering_angle > M_PI_2) {
            steering_angle -= M_PI;
            wheel_speed = -wheel_speed;
        } else if (steering_angle < -M_PI_2) {
            steering_angle += M_PI;
            wheel_speed = -wheel_speed;
        }

        wheel_speed = constrain_float(wheel_speed, -g.sched_4wis_speed_limit, g.sched_4wis_speed_limit);

        // Apply steering angle limit
        steering_angle = constrain_float(steering_angle, -radians(g.sched_4wis_steer_limit), radians(g.sched_4wis_steer_limit));

        // Store wheel commands
        fourwis_state.wheels[i].speed = wheel_speed;
        fourwis_state.wheels[i].steering_angle = steering_angle;
    }
}

// Update steering based on current steering mode
// This function routes motion commands to the appropriate kinematic solver
// based on the current steering mode (DIFFERENTIAL, ACKERMANN, or 4WIS)
void Rover::fourwis_update_steering(void)
{
    if (!g.sched_4wis_mode || !fourwis_state.initialized) {
        return;
    }

    const uint32_t now_ms = AP_HAL::millis();
    fourwis_update_auto_work(now_ms);

    float desired_vx = custom_protocol_state.target_vx;
    float desired_vy = custom_protocol_state.target_vy;
    float desired_omega = custom_protocol_state.target_wz;

    SteeringMode current_mode = steering_mode_manager.get_mode();
    const bool has_active_velocity_target =
        custom_protocol_state.last_velocity_ms != 0 &&
        (now_ms - custom_protocol_state.last_velocity_ms) <= custom_protocol_state.control_ttl_ms;
    const bool estop_active = (custom_protocol_state.fault_bits & kFourWISEstopBit) != 0;
    const bool has_active_direct_wheel_target =
        custom_protocol_state.direct_wheel_active &&
        custom_protocol_state.last_wheel_ms != 0 &&
        (now_ms - custom_protocol_state.last_wheel_ms) <= custom_protocol_state.wheel_ttl_ms;

    if (current_mode == STEERING_MODE_4WIS && has_active_direct_wheel_target && !estop_active) {
        for (int i = 0; i < 4; i++) {
            fourwis_set_wheel_speed(i, custom_protocol_state.wheel_speed_radps[i]);
            fourwis_set_steering_angle(i, custom_protocol_state.wheel_steer_angle_rad[i]);
        }
        custom_protocol_state.fault_bits &= ~kFourWISControlTimeoutBit;
        return;
    }

    if (custom_protocol_state.direct_wheel_active && !has_active_direct_wheel_target) {
        custom_protocol_state.direct_wheel_active = false;
        if (custom_protocol_state.last_wheel_ms != 0) {
            custom_protocol_state.fault_bits |= kFourWISControlTimeoutBit;
        }
    }

    if (!has_active_velocity_target || estop_active || custom_protocol_state.drive_mode == kFourWISDriveModeHold) {
        desired_vx = 0.0f;
        desired_vy = 0.0f;
        desired_omega = 0.0f;
        if (!has_active_velocity_target && custom_protocol_state.last_velocity_ms != 0) {
            custom_protocol_state.fault_bits |= kFourWISControlTimeoutBit;
        }
    } else {
        custom_protocol_state.fault_bits &= ~kFourWISControlTimeoutBit;
    }

    if (custom_protocol_state.speed_limit > 0.0f) {
        const float linear_speed = sqrtf(desired_vx * desired_vx + desired_vy * desired_vy);
        if (linear_speed > custom_protocol_state.speed_limit) {
            const float scale = custom_protocol_state.speed_limit / linear_speed;
            desired_vx *= scale;
            desired_vy *= scale;
        }
    }

    fourwis_state.desired_vx = desired_vx;
    fourwis_state.desired_vy = desired_vy;
    fourwis_state.desired_omega = desired_omega;

    // Get current steering mode from Mode Manager
    // Route motion commands to appropriate solver based on mode
    switch (current_mode) {
        case STEERING_MODE_4WIS:
        {
            // 4WIS mode: Use the 4WIS kinematic solver via Mode Manager
            // Prepare 4WIS parameters from global parameters
            FourWISParams params(
                g.sched_4wis_steer_limit,    // steering angle limit (degrees)
                g.sched_4wis_speed_limit,    // max wheel speed (rad/s)
                g.sched_4wis_wheelbase,      // wheelbase (meters)
                g.sched_4wis_track_width     // track width (meters)
            );
            
            // Validate parameters before solving
            if (!params.is_valid()) {
                gcs().send_text(MAV_SEVERITY_ERROR, "4WIS: Invalid parameters, outputting zero commands");
                // Output zero commands for safety
                for (int i = 0; i < 4; i++) {
                    fourwis_set_wheel_speed(i, 0.0f);
                    fourwis_set_steering_angle(i, 0.0f);
                }
                return;
            }
            
            // Solve 4WIS kinematics using Mode Manager
            WheelCommands commands = steering_mode_manager.solve(desired_vx, desired_vy, desired_omega, &params);
            
            // Validate output commands
            if (!commands.is_valid()) {
                gcs().send_text(MAV_SEVERITY_ERROR, "4WIS: Invalid wheel commands, outputting zero commands");
                // Output zero commands for safety
                for (int i = 0; i < 4; i++) {
                    fourwis_set_wheel_speed(i, 0.0f);
                    fourwis_set_steering_angle(i, 0.0f);
                }
                return;
            }
            
            // Apply wheel commands to motors and servos
            for (int i = 0; i < 4; i++) {
                fourwis_set_wheel_speed(i, commands.wheel_speeds[i]);
                fourwis_set_steering_angle(i, commands.steering_angles[i]);
            }
            break;
        }
        
        case STEERING_MODE_DIFFERENTIAL:
        {
            // DIFFERENTIAL mode: Use existing differential steering logic
            // This mode is unchanged from before 4WIS integration
            // The existing differential steering code would be called here
            // For now, output zero commands as placeholder
            for (int i = 0; i < 4; i++) {
                fourwis_set_wheel_speed(i, 0.0f);
                fourwis_set_steering_angle(i, 0.0f);
            }
            break;
        }
        
        case STEERING_MODE_ACKERMANN:
        {
            // ACKERMANN mode: Use existing Ackermann steering logic
            // This mode is unchanged from before 4WIS integration
            // The existing Ackermann steering code would be called here
            // For now, output zero commands as placeholder
            for (int i = 0; i < 4; i++) {
                fourwis_set_wheel_speed(i, 0.0f);
                fourwis_set_steering_angle(i, 0.0f);
            }
            break;
        }
        
        default:
        {
            // Unknown mode: Output zero commands for safety
            gcs().send_text(MAV_SEVERITY_ERROR, "Steering: Unknown mode %d, outputting zero commands", (int)current_mode);
            for (int i = 0; i < 4; i++) {
            fourwis_set_wheel_speed(i, 0.0f);
            fourwis_set_steering_angle(i, 0.0f);
            }
            break;
        }
    }
}

bool Rover::fourwis_navigation_allows_auto_work()
{
    if (gps.status() < AP_GPS::GPS_OK_FIX_3D_RTK_FIXED) {
        return false;
    }

    float horizontal_accuracy_m = 0.0f;
    if (!gps.horizontal_accuracy(horizontal_accuracy_m)) {
        return false;
    }

    return horizontal_accuracy_m <= kFourWISRequiredAutoAccuracyM;
}

void Rover::fourwis_stop_auto_work(bool completed)
{
    custom_protocol_state.auto_work_active = false;
    custom_protocol_state.auto_state = completed ? kFourWISAutoCompleted : kFourWISAutoIdle;
    custom_protocol_state.auto_resume_state = kFourWISAutoIdle;
    custom_protocol_state.target_vx = 0.0f;
    custom_protocol_state.target_vy = 0.0f;
    custom_protocol_state.target_wz = 0.0f;
    custom_protocol_state.target_speed = 0.0f;
    custom_protocol_state.drive_mode = kFourWISDriveModeHold;
    custom_protocol_state.implement_action = kFourWISImplementRaise;
    custom_protocol_state.direct_wheel_active = false;
    custom_protocol_state.auto_row_origin_valid = false;
    custom_protocol_state.auto_turn_target_valid = false;
    custom_protocol_state.last_velocity_ms = AP_HAL::millis();
    if (completed) {
        custom_protocol_state.work_mode = kFourWISWorkModeNone;
        custom_protocol_state.seed_motor_rate = 0.0f;
        custom_protocol_state.fault_bits |= kFourWISAutoCompleteBit;
    }
}

void Rover::fourwis_update_auto_work(uint32_t now_ms)
{
    if (!custom_protocol_state.auto_work_active) {
        return;
    }

    if ((custom_protocol_state.fault_bits & kFourWISEstopBit) != 0) {
        custom_protocol_state.auto_resume_state = custom_protocol_state.auto_state;
        custom_protocol_state.auto_state = kFourWISAutoFaultHold;
        custom_protocol_state.target_vx = 0.0f;
        custom_protocol_state.target_vy = 0.0f;
        custom_protocol_state.target_wz = 0.0f;
        custom_protocol_state.drive_mode = kFourWISDriveModeHold;
        return;
    }

    if (!fourwis_navigation_allows_auto_work()) {
        custom_protocol_state.auto_resume_state = custom_protocol_state.auto_state;
        custom_protocol_state.auto_state = kFourWISAutoFaultHold;
        custom_protocol_state.target_vx = 0.0f;
        custom_protocol_state.target_vy = 0.0f;
        custom_protocol_state.target_wz = 0.0f;
        custom_protocol_state.drive_mode = kFourWISDriveModeHold;
        custom_protocol_state.implement_action = kFourWISImplementRaise;
        custom_protocol_state.fault_bits |= kFourWISNavigationFaultBit;
        custom_protocol_state.last_velocity_ms = now_ms;
        return;
    }

    custom_protocol_state.fault_bits &= ~kFourWISNavigationFaultBit;

    const uint32_t dt_ms = custom_protocol_state.auto_last_update_ms == 0 ?
        0U :
        now_ms - custom_protocol_state.auto_last_update_ms;
    const float dt_s = dt_ms * 0.001f;
    custom_protocol_state.auto_last_update_ms = now_ms;

    const float row_length_m = MAX(custom_protocol_state.auto_row_length_m, kFourWISDefaultRowLengthM);
    const float target_speed_mps = constrain_float(
        custom_protocol_state.target_speed > 0.01f ? custom_protocol_state.target_speed : 0.6f,
        0.0f,
        kFourWISMaxAutoSpeedMps);
    const float shift_distance_m = MAX(custom_protocol_state.auto_working_width_m, custom_protocol_state.auto_row_spacing_m);
    const float shift_speed_mps = MIN(MAX(target_speed_mps * 0.5f, 0.2f), kFourWISDefaultShiftSpeedMps);
    const int8_t direction = (custom_protocol_state.auto_current_pass % 2U) == 0U ? 1 : -1;
    const uint8_t headland_turn = custom_protocol_state.auto_headland_turn;
    const float row_vx_sign = fourwis_row_vx_sign(headland_turn, custom_protocol_state.auto_current_pass);

    switch (custom_protocol_state.auto_state) {
    case kFourWISAutoImplementLower:
        custom_protocol_state.target_vx = 0.0f;
        custom_protocol_state.target_vy = 0.0f;
        custom_protocol_state.target_wz = 0.0f;
        custom_protocol_state.drive_mode = kFourWISDriveModeHold;
        custom_protocol_state.implement_action = kFourWISImplementLower;
        if (now_ms - custom_protocol_state.auto_state_start_ms >= custom_protocol_state.implement_transition_ms) {
            custom_protocol_state.auto_state = kFourWISAutoRowWorking;
            custom_protocol_state.auto_state_start_ms = now_ms;
            custom_protocol_state.auto_row_progress_m = 0.0f;
            custom_protocol_state.auto_row_heading_rad = fourwis_row_heading_rad(
                custom_protocol_state,
                ahrs.get_yaw(),
                row_vx_sign);
            if (current_loc.initialised()) {
                custom_protocol_state.auto_row_start_lat = current_loc.lat;
                custom_protocol_state.auto_row_start_lng = current_loc.lng;
                custom_protocol_state.auto_row_origin_valid = true;
            } else {
                custom_protocol_state.auto_row_origin_valid = false;
            }
            custom_protocol_state.implement_action = kFourWISImplementHoldPosition;
        }
        break;

    case kFourWISAutoRowWorking:
        custom_protocol_state.target_vx = target_speed_mps * row_vx_sign;
        custom_protocol_state.target_vy = 0.0f;
        custom_protocol_state.target_wz = 0.0f;
        custom_protocol_state.drive_mode = kFourWISDriveModeAutoPath;
        custom_protocol_state.implement_action = kFourWISImplementHoldPosition;
        custom_protocol_state.auto_row_progress_m += fabsf(custom_protocol_state.target_vx) * dt_s;
        {
            const float gps_progress_m = fourwis_gps_row_progress_m(current_loc, custom_protocol_state);
            if (gps_progress_m >= 0.0f) {
                custom_protocol_state.auto_row_progress_m = MAX(custom_protocol_state.auto_row_progress_m, gps_progress_m);
            }
        }
        {
            const float row_end_tolerance_m =
                custom_protocol_state.auto_row_end_tolerance_m > 0.0f ?
                custom_protocol_state.auto_row_end_tolerance_m :
                kFourWISDefaultRowEndToleranceM;
            if (custom_protocol_state.auto_row_progress_m < MAX(row_length_m - row_end_tolerance_m, 0.1f)) {
                break;
            }
        }
        {
            custom_protocol_state.auto_state = kFourWISAutoImplementRaise;
            custom_protocol_state.auto_state_start_ms = now_ms;
            custom_protocol_state.auto_row_progress_m = 0.0f;
            custom_protocol_state.target_vx = 0.0f;
            custom_protocol_state.implement_action = kFourWISImplementRaise;
        }
        break;

    case kFourWISAutoImplementRaise:
        custom_protocol_state.target_vx = 0.0f;
        custom_protocol_state.target_vy = 0.0f;
        custom_protocol_state.target_wz = 0.0f;
        custom_protocol_state.drive_mode = kFourWISDriveModeHold;
        custom_protocol_state.implement_action = kFourWISImplementRaise;
        if (now_ms - custom_protocol_state.auto_state_start_ms >= custom_protocol_state.implement_transition_ms) {
            const uint16_t pass_count = custom_protocol_state.auto_pass_count == 0 ? 1 : custom_protocol_state.auto_pass_count;
            if (custom_protocol_state.auto_current_pass + 1U >= pass_count) {
                fourwis_stop_auto_work(true);
                return;
            }
            custom_protocol_state.auto_turn_progress_rad = 0.0f;
            custom_protocol_state.auto_shift_progress_m = 0.0f;
            custom_protocol_state.auto_state_start_ms = now_ms;
            if (headland_turn == kFourWISHeadlandTurnNone) {
                fourwis_stop_auto_work(false);
                return;
            }
            custom_protocol_state.auto_turn_start_yaw_rad = ahrs.get_yaw();
            custom_protocol_state.auto_turn_target_yaw_rad = wrap_PI(custom_protocol_state.auto_turn_start_yaw_rad + static_cast<float>(M_PI));
            custom_protocol_state.auto_turn_target_valid = fourwis_headland_turns_vehicle(headland_turn);
            custom_protocol_state.auto_state =
                headland_turn == kFourWISHeadlandTurnCrabShiftOnly ?
                kFourWISAutoLineShift :
                kFourWISAutoHeadlandTurn;
        }
        break;

    case kFourWISAutoHeadlandTurn:
        if (headland_turn == kFourWISHeadlandTurnUTurn) {
            custom_protocol_state.target_vx = target_speed_mps * 0.35f;
            custom_protocol_state.target_vy = shift_speed_mps;
        } else {
            custom_protocol_state.target_vx = 0.0f;
            custom_protocol_state.target_vy = 0.0f;
        }
        custom_protocol_state.target_wz = kFourWISDefaultTurnRateRadps * direction;
        custom_protocol_state.drive_mode = kFourWISDriveModeHeadlandTurn;
        custom_protocol_state.implement_action = kFourWISImplementRaise;
        custom_protocol_state.auto_turn_progress_rad += fabsf(custom_protocol_state.target_wz) * dt_s;
        custom_protocol_state.auto_shift_progress_m += fabsf(custom_protocol_state.target_vy) * dt_s;
        {
            const float yaw_error_rad = custom_protocol_state.auto_turn_target_valid ?
                fabsf(wrap_PI(custom_protocol_state.auto_turn_target_yaw_rad - ahrs.get_yaw())) :
                static_cast<float>(M_PI);
            const bool heading_reached =
                custom_protocol_state.auto_turn_target_valid &&
                custom_protocol_state.auto_turn_progress_rad >= kFourWISTurnMinFeedbackProgressRad &&
                yaw_error_rad <= kFourWISTurnYawToleranceRad;
            const bool fallback_reached =
                custom_protocol_state.auto_turn_progress_rad >=
                (custom_protocol_state.auto_turn_target_valid ? kFourWISTurnFallbackProgressRad : static_cast<float>(M_PI));

            if (!heading_reached && !fallback_reached) {
                break;
            }
        }
        custom_protocol_state.auto_turn_target_valid = false;
        {
            if (headland_turn == kFourWISHeadlandTurnUTurn &&
                custom_protocol_state.auto_shift_progress_m >= shift_distance_m) {
                custom_protocol_state.auto_current_pass++;
                custom_protocol_state.auto_state = kFourWISAutoImplementLower;
            } else {
                custom_protocol_state.auto_state = kFourWISAutoLineShift;
            }
            custom_protocol_state.auto_state_start_ms = now_ms;
            if (headland_turn != kFourWISHeadlandTurnUTurn) {
                custom_protocol_state.auto_shift_progress_m = 0.0f;
            }
        }
        break;

    case kFourWISAutoLineShift:
        custom_protocol_state.target_vx =
            headland_turn == kFourWISHeadlandTurnUTurn ?
            target_speed_mps * 0.35f :
            0.0f;
        custom_protocol_state.target_vy = shift_speed_mps;
        custom_protocol_state.target_wz = 0.0f;
        custom_protocol_state.drive_mode = kFourWISDriveModeCrab;
        custom_protocol_state.implement_action = kFourWISImplementRaise;
        custom_protocol_state.auto_shift_progress_m += fabsf(custom_protocol_state.target_vy) * dt_s;
        if (custom_protocol_state.auto_shift_progress_m >= shift_distance_m) {
            custom_protocol_state.auto_current_pass++;
            custom_protocol_state.auto_state = kFourWISAutoImplementLower;
            custom_protocol_state.auto_state_start_ms = now_ms;
            custom_protocol_state.auto_shift_progress_m = 0.0f;
        }
        break;

    case kFourWISAutoPaused:
    case kFourWISAutoFaultHold:
        custom_protocol_state.target_vx = 0.0f;
        custom_protocol_state.target_vy = 0.0f;
        custom_protocol_state.target_wz = 0.0f;
        custom_protocol_state.drive_mode = kFourWISDriveModeHold;
        break;

    default:
        fourwis_stop_auto_work(false);
        return;
    }

    custom_protocol_state.last_velocity_ms = now_ms;
}

// Set wheel speed (0-3: FL, FR, RL, RR)
void Rover::fourwis_set_wheel_speed(uint8_t wheel_id, float speed)
{
    if (wheel_id >= 4) {
        return;
    }

    const SRV_Channel::Aux_servo_function_t function = fourwis_speed_function(wheel_id);
    const float max_speed = MAX(static_cast<float>(g.sched_4wis_speed_limit), 0.001f);
    const float output = arming.is_armed() ? constrain_float((speed / max_speed) * 1000.0f, -1000.0f, 1000.0f) : 0.0f;

    SRV_Channels::set_output_scaled(function, output);
}

// Set steering angle (0-3: FL, FR, RL, RR)
void Rover::fourwis_set_steering_angle(uint8_t wheel_id, float angle)
{
    if (wheel_id >= 4) {
        return;
    }

    const SRV_Channel::Aux_servo_function_t function = fourwis_steering_function(wheel_id);
    const float max_angle_cd = MAX(static_cast<float>(g.sched_4wis_steer_limit) * 100.0f, 1.0f);
    const float angle_cd = constrain_float(degrees(angle) * 100.0f, -max_angle_cd, max_angle_cd);

    SRV_Channels::set_output_scaled(function, angle_cd);
}

void Rover::fourwis_set_seed_motor(uint8_t motor_id, float output)
{
    if (motor_id >= 4) {
        return;
    }

    const SRV_Channel::Aux_servo_function_t function = fourwis_seed_function(motor_id);
    const float scaled = arming.is_armed() ? constrain_float(output, 0.0f, 1000.0f) : 0.0f;
    SRV_Channels::set_range(function, 1000);
    SRV_Channels::set_output_scaled(function, scaled);
}

void Rover::fourwis_set_implement_output(float output)
{
    const SRV_Channel::Aux_servo_function_t function = fourwis_implement_function();
    const float scaled = arming.is_armed() ? constrain_float(output, -1000.0f, 1000.0f) : 0.0f;
    SRV_Channels::set_range(function, 1000);
    SRV_Channels::set_output_scaled(function, scaled);
}

void Rover::fourwis_set_marker_output(float output)
{
    const SRV_Channel::Aux_servo_function_t function = fourwis_marker_function();
    const float scaled = arming.is_armed() ? constrain_float(output, 0.0f, 1000.0f) : 0.0f;
    SRV_Channels::set_range(function, 1000);
    SRV_Channels::set_output_scaled(function, scaled);
}


// Set the steering mode (DIFFERENTIAL, ACKERMANN, or 4WIS)
// This function allows runtime mode switching via the Mode Manager
bool Rover::set_steering_mode(SteeringMode mode)
{
    // Validate and set the mode using Mode Manager
    bool success = steering_mode_manager.set_mode(mode);
    
    if (success) {
        gcs().send_text(MAV_SEVERITY_INFO, "Steering mode set to %s", 
                       ModeManager::mode_to_string(mode));
    } else {
        gcs().send_text(MAV_SEVERITY_ERROR, "Failed to set steering mode to %d", (int)mode);
    }
    
    return success;
}

// Get the current steering mode
SteeringMode Rover::get_steering_mode() const
{
    return steering_mode_manager.get_mode();
}
