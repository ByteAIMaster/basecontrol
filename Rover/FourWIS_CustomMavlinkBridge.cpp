#include "FourWIS_CustomMavlinkBridge.h"
#include "Rover.h"

#include <AP_HAL/AP_HAL.h>
#include <cmath>

namespace {
constexpr uint16_t kCustomFourWISCommandBase = 31000;
constexpr uint16_t kCustomFourWISSetDriveMode = kCustomFourWISCommandBase + 1;
constexpr uint16_t kCustomFourWISSetVelocity = kCustomFourWISCommandBase + 2;
constexpr uint16_t kCustomFourWISSetWheel = kCustomFourWISCommandBase + 3;
constexpr uint16_t kCustomFourWISEmergencyStop = kCustomFourWISCommandBase + 4;
constexpr uint16_t kCustomFourWISAcquireControl = kCustomFourWISCommandBase + 5;
constexpr uint16_t kCustomFourWISReleaseControl = kCustomFourWISCommandBase + 6;
constexpr uint16_t kCustomFourWISSetSeedRate = kCustomFourWISCommandBase + 16;
constexpr uint16_t kCustomFourWISSetCultivationDepth = kCustomFourWISCommandBase + 17;
constexpr uint16_t kCustomFourWISSetImplement = kCustomFourWISCommandBase + 18;
constexpr uint16_t kCustomFourWISMarkPoint = kCustomFourWISCommandBase + 19;

constexpr uint16_t kCustomFourWISStartAutoWork = kCustomFourWISCommandBase + 32;
constexpr uint16_t kCustomFourWISPauseAutoWork = kCustomFourWISCommandBase + 33;
constexpr uint16_t kCustomFourWISResumeAutoWork = kCustomFourWISCommandBase + 34;
constexpr uint16_t kCustomFourWISStopAutoWork = kCustomFourWISCommandBase + 35;
constexpr uint16_t kCustomFourWISSetWorkParam = kCustomFourWISCommandBase + 36;

constexpr uint8_t kFourWISDriveModeHold = 0;
constexpr uint8_t kFourWISWorkModeNone = 0;
constexpr uint8_t kFourWISControlSourceNone = 0;
constexpr uint8_t kFourWISControlSourceAppDirect = 1;
constexpr uint32_t kFourWISEstopBit = 1U << 2;
constexpr uint32_t kFourWISControlTimeoutBit = 1U << 6;

constexpr uint8_t kFourWISWorkParamSeedRate = 1;
constexpr uint8_t kFourWISWorkParamCultivationDepth = 2;
constexpr uint8_t kFourWISWorkParamSpeedLimit = 3;
constexpr uint8_t kFourWISWorkParamImplementPosition = 4;
constexpr uint8_t kFourWISWorkParamWorkingWidth = 5;
constexpr uint8_t kFourWISWorkParamRowLength = 6;
constexpr uint8_t kFourWISWorkParamPassCount = 7;
constexpr uint8_t kFourWISWorkParamImplementTime = 8;
constexpr uint8_t kFourWISWorkParamRowHeading = 9;

constexpr uint8_t kFourWISAutoIdle = 0;
constexpr uint8_t kFourWISAutoImplementLower = 5;
constexpr uint8_t kFourWISAutoPaused = 7;
constexpr uint8_t kFourWISAutoFaultHold = 8;
constexpr uint8_t kFourWISImplementRaise = 1;
constexpr uint8_t kFourWISImplementLower = 2;
constexpr uint8_t kFourWISHeadlandTurnPivot180ThenShift = 1;
constexpr uint8_t kFourWISHeadlandTurnCrabShiftOnly = 3;
constexpr uint32_t kFourWISNavigationFaultBit = 1U << 8;
constexpr float kFourWISMaxAutoSpeedMps = 1.67f;

bool is_valid_control_source(uint8_t source)
{
    return source >= kFourWISControlSourceAppDirect && source <= 5;
}

bool command_source_matches(const Rover &rover, uint8_t source)
{
    return rover.custom_protocol_state.control_source == source ||
           rover.custom_protocol_state.control_source == kFourWISControlSourceNone;
}

bool is_estop_active(const Rover &rover)
{
    return (rover.custom_protocol_state.fault_bits & kFourWISEstopBit) != 0;
}

float finite_or_zero(float value)
{
    return std::isfinite(value) ? value : 0.0f;
}

uint8_t normalise_headland_turn(float value)
{
    const uint8_t code = static_cast<uint8_t>(value);
    return code <= kFourWISHeadlandTurnCrabShiftOnly ? code : kFourWISHeadlandTurnPivot180ThenShift;
}
}

bool FourWISCustomMavlinkBridge::is_fourwis_command(uint16_t command)
{
    switch (command) {
    case kCustomFourWISSetDriveMode:
    case kCustomFourWISSetVelocity:
    case kCustomFourWISSetWheel:
    case kCustomFourWISEmergencyStop:
    case kCustomFourWISAcquireControl:
    case kCustomFourWISReleaseControl:
    case kCustomFourWISSetSeedRate:
    case kCustomFourWISSetCultivationDepth:
    case kCustomFourWISSetImplement:
    case kCustomFourWISMarkPoint:
    case kCustomFourWISStartAutoWork:
    case kCustomFourWISPauseAutoWork:
    case kCustomFourWISResumeAutoWork:
    case kCustomFourWISStopAutoWork:
    case kCustomFourWISSetWorkParam:
        return true;
    default:
        return false;
    }
}

MAV_RESULT FourWISCustomMavlinkBridge::handle_command_long(Rover &rover, const mavlink_command_long_t &packet, const mavlink_message_t &msg)
{
    (void)msg;
    switch (packet.command) {
    case kCustomFourWISEmergencyStop:
        if (packet.param1 <= 0.5f) {
            rover.custom_protocol_state.fault_bits &= ~kFourWISEstopBit;
            return MAV_RESULT_ACCEPTED;
        }
        rover.custom_protocol_state.target_speed = 0.0f;
        rover.custom_protocol_state.target_steering = 0.0f;
        rover.custom_protocol_state.target_vx = 0.0f;
        rover.custom_protocol_state.target_vy = 0.0f;
        rover.custom_protocol_state.target_wz = 0.0f;
        rover.custom_protocol_state.direct_wheel_active = false;
        rover.custom_protocol_state.drive_mode = kFourWISDriveModeHold;
        rover.custom_protocol_state.fault_bits |= kFourWISEstopBit;
        rover.set_mode(rover.mode_hold, ModeReason::GCS_COMMAND);
        rover.motor_test_stop();
        return MAV_RESULT_ACCEPTED;
    case kCustomFourWISSetDriveMode:
        if (is_estop_active(rover)) {
            return MAV_RESULT_DENIED;
        }
        if (!is_valid_control_source(static_cast<uint8_t>(packet.param2)) ||
            !command_source_matches(rover, static_cast<uint8_t>(packet.param2))) {
            return MAV_RESULT_DENIED;
        }
        rover.custom_protocol_state.drive_mode = static_cast<uint8_t>(packet.param1);
        rover.custom_protocol_state.control_source = static_cast<uint8_t>(packet.param2);
        rover.custom_protocol_state.speed_limit = finite_or_zero(packet.param3);
        if (rover.custom_protocol_state.drive_mode == kFourWISDriveModeHold) {
            rover.custom_protocol_state.target_speed = 0.0f;
            rover.custom_protocol_state.target_steering = 0.0f;
            rover.custom_protocol_state.direct_wheel_active = false;
            rover.set_mode(rover.mode_hold, ModeReason::GCS_COMMAND);
        } else {
            rover.set_steering_mode(STEERING_MODE_4WIS);
        }
        return MAV_RESULT_ACCEPTED;
    case kCustomFourWISSetVelocity:
        // Protocol v2 mapping:
        // param1=vx(m/s), param2=vy(m/s), param3=wz(rad/s), param4=speed_limit(m/s),
        // param5=drive_mode, param6=ttl_ms, param7=control_source.
        if (is_estop_active(rover)) {
            return MAV_RESULT_DENIED;
        }
        if (!is_valid_control_source(static_cast<uint8_t>(packet.param7)) ||
            !command_source_matches(rover, static_cast<uint8_t>(packet.param7))) {
            return MAV_RESULT_DENIED;
        }
        rover.custom_protocol_state.target_vx = finite_or_zero(packet.param1);
        rover.custom_protocol_state.target_vy = finite_or_zero(packet.param2);
        rover.custom_protocol_state.target_wz = finite_or_zero(packet.param3);
        rover.custom_protocol_state.speed_limit = finite_or_zero(packet.param4);
        rover.custom_protocol_state.drive_mode = static_cast<uint8_t>(packet.param5);
        rover.custom_protocol_state.control_source = static_cast<uint8_t>(packet.param7);
        rover.custom_protocol_state.control_ttl_ms = packet.param6 > 0.0f ? static_cast<uint32_t>(packet.param6) : 300U;
        rover.custom_protocol_state.last_velocity_ms = AP_HAL::millis();
        rover.custom_protocol_state.direct_wheel_active = false;
        rover.custom_protocol_state.fault_bits &= ~kFourWISControlTimeoutBit;
        rover.custom_protocol_state.target_speed = rover.custom_protocol_state.target_vx;
        rover.custom_protocol_state.target_steering = rover.custom_protocol_state.target_wz;
        rover.set_steering_mode(STEERING_MODE_4WIS);
        (void)rover.set_desired_turn_rate_and_speed(degrees(rover.custom_protocol_state.target_wz), rover.custom_protocol_state.target_vx);
        return MAV_RESULT_ACCEPTED;
    case kCustomFourWISSetWheel:
    {
        // COMMAND_LONG cannot hold all 8 wheel values, so SET_WHEEL is a per-wheel
        // debug command: param1=index(0..3), param2=speed(rad/s), param3=angle(rad),
        // param4=ttl_ms, param5=control_source.
        if (is_estop_active(rover)) {
            return MAV_RESULT_DENIED;
        }
        const uint8_t source = static_cast<uint8_t>(packet.param5);
        if (!is_valid_control_source(source) || !command_source_matches(rover, source)) {
            return MAV_RESULT_DENIED;
        }
        const int8_t wheel_index = static_cast<int8_t>(packet.param1);
        if (wheel_index < 0 || wheel_index >= 4 || !std::isfinite(packet.param2) || !std::isfinite(packet.param3)) {
            return MAV_RESULT_FAILED;
        }
        rover.custom_protocol_state.wheel_speed_radps[wheel_index] = packet.param2;
        rover.custom_protocol_state.wheel_steer_angle_rad[wheel_index] = packet.param3;
        rover.custom_protocol_state.wheel_ttl_ms = packet.param4 > 0.0f ? static_cast<uint32_t>(packet.param4) : 300U;
        rover.custom_protocol_state.last_wheel_ms = AP_HAL::millis();
        rover.custom_protocol_state.direct_wheel_active = true;
        rover.custom_protocol_state.control_source = source;
        rover.custom_protocol_state.drive_mode = static_cast<uint8_t>(packet.param6);
        rover.custom_protocol_state.fault_bits &= ~kFourWISControlTimeoutBit;
        rover.set_steering_mode(STEERING_MODE_4WIS);
        return MAV_RESULT_ACCEPTED;
    }
    case kCustomFourWISAcquireControl:
        if (is_estop_active(rover)) {
            return MAV_RESULT_DENIED;
        }
        if (!is_valid_control_source(static_cast<uint8_t>(packet.param1))) {
            return MAV_RESULT_FAILED;
        }
        if (rover.custom_protocol_state.control_source != kFourWISControlSourceNone &&
            rover.custom_protocol_state.control_source != static_cast<uint8_t>(packet.param1)) {
            return MAV_RESULT_TEMPORARILY_REJECTED;
        }
        rover.custom_protocol_state.control_source = static_cast<uint8_t>(packet.param1);
        rover.custom_protocol_state.speed_limit = finite_or_zero(packet.param2);
        rover.custom_protocol_state.control_ttl_ms = packet.param3 > 0.0f ? static_cast<uint32_t>(packet.param3) : 1000U;
        rover.custom_protocol_state.fault_bits &= ~kFourWISControlTimeoutBit;
        return MAV_RESULT_ACCEPTED;
    case kCustomFourWISReleaseControl:
        if (packet.param1 > 0.5f &&
            rover.custom_protocol_state.control_source != static_cast<uint8_t>(packet.param1)) {
            return MAV_RESULT_DENIED;
        }
        rover.custom_protocol_state.control_source = kFourWISControlSourceNone;
        rover.custom_protocol_state.target_speed = 0.0f;
        rover.custom_protocol_state.target_steering = 0.0f;
        rover.custom_protocol_state.target_vx = 0.0f;
        rover.custom_protocol_state.target_vy = 0.0f;
        rover.custom_protocol_state.target_wz = 0.0f;
        rover.custom_protocol_state.direct_wheel_active = false;
        rover.custom_protocol_state.last_velocity_ms = 0;
        rover.custom_protocol_state.last_wheel_ms = 0;
        return MAV_RESULT_ACCEPTED;
    case kCustomFourWISSetSeedRate:
        if (is_estop_active(rover)) {
            return MAV_RESULT_DENIED;
        }
        rover.custom_protocol_state.implement_rate = finite_or_zero(packet.param1);
        rover.custom_protocol_state.seed_motor_rate = finite_or_zero(packet.param1);
        rover.custom_protocol_state.seed_motor_count = static_cast<uint8_t>(packet.param2 > 0.0f ? packet.param2 : 4.0f);
        rover.custom_protocol_state.seed_sync_with_speed = packet.param3 > 0.5f ? 1 : 0;
        rover.custom_protocol_state.seed_target_speed = finite_or_zero(packet.param4);
        return MAV_RESULT_ACCEPTED;
    case kCustomFourWISSetCultivationDepth:
        if (is_estop_active(rover)) {
            return MAV_RESULT_DENIED;
        }
        rover.custom_protocol_state.implement_depth = finite_or_zero(packet.param1);
        rover.custom_protocol_state.auto_working_width_m = finite_or_zero(packet.param2);
        rover.custom_protocol_state.auto_rows_per_pass = static_cast<uint8_t>(packet.param3);
        return MAV_RESULT_ACCEPTED;
    case kCustomFourWISSetImplement:
        if (is_estop_active(rover)) {
            return MAV_RESULT_DENIED;
        }
        rover.custom_protocol_state.implement_action = static_cast<uint8_t>(packet.param1);
        rover.custom_protocol_state.implement_position_pct = finite_or_zero(packet.param2);
        rover.custom_protocol_state.implement_depth = finite_or_zero(packet.param3);
        return MAV_RESULT_ACCEPTED;
    case kCustomFourWISMarkPoint:
        if (is_estop_active(rover)) {
            return MAV_RESULT_DENIED;
        }
        rover.custom_protocol_state.marker_active = true;
        rover.custom_protocol_state.marker_output_pct = constrain_float(
            packet.param3 > 0.0f ? packet.param3 : 1000.0f,
            0.0f,
            1000.0f);
        rover.custom_protocol_state.marker_until_ms =
            AP_HAL::millis() + static_cast<uint32_t>(packet.param2 > 0.0f ? packet.param2 : 500.0f);
        return MAV_RESULT_ACCEPTED;
    case kCustomFourWISStartAutoWork:
        if (is_estop_active(rover)) {
            return MAV_RESULT_DENIED;
        }
        if (!rover.fourwis_navigation_allows_auto_work()) {
            rover.custom_protocol_state.auto_state = kFourWISAutoFaultHold;
            rover.custom_protocol_state.fault_bits |= kFourWISNavigationFaultBit;
            rover.custom_protocol_state.implement_action = kFourWISImplementRaise;
            return MAV_RESULT_TEMPORARILY_REJECTED;
        }
        rover.custom_protocol_state.work_mode = static_cast<uint8_t>(packet.param1);
        rover.custom_protocol_state.active_task_id = static_cast<uint32_t>(packet.param2);
        rover.custom_protocol_state.target_speed = constrain_float(finite_or_zero(packet.param3), 0.0f, kFourWISMaxAutoSpeedMps);
        rover.custom_protocol_state.target_vx = 0.0f;
        rover.custom_protocol_state.target_vy = 0.0f;
        rover.custom_protocol_state.target_wz = 0.0f;
        rover.custom_protocol_state.last_velocity_ms = AP_HAL::millis();
        rover.custom_protocol_state.control_ttl_ms = 500U;
        rover.custom_protocol_state.auto_row_spacing_m = finite_or_zero(packet.param4);
        rover.custom_protocol_state.auto_rows_per_pass = static_cast<uint8_t>(packet.param5);
        rover.custom_protocol_state.auto_working_width_m = finite_or_zero(packet.param6);
        rover.custom_protocol_state.auto_headland_turn = normalise_headland_turn(packet.param7);
        rover.custom_protocol_state.drive_mode = 4; // AUTO_PATH
        rover.custom_protocol_state.implement_action = kFourWISImplementLower;
        rover.custom_protocol_state.auto_work_active = true;
        rover.custom_protocol_state.auto_state = kFourWISAutoImplementLower;
        rover.custom_protocol_state.auto_resume_state = kFourWISAutoIdle;
        rover.custom_protocol_state.auto_state_start_ms = AP_HAL::millis();
        rover.custom_protocol_state.auto_last_update_ms = AP_HAL::millis();
        rover.custom_protocol_state.auto_row_progress_m = 0.0f;
        rover.custom_protocol_state.auto_shift_progress_m = 0.0f;
        rover.custom_protocol_state.auto_turn_progress_rad = 0.0f;
        rover.custom_protocol_state.auto_row_origin_valid = false;
        rover.custom_protocol_state.auto_turn_target_valid = false;
        rover.custom_protocol_state.auto_current_pass = 0;
        rover.custom_protocol_state.auto_pass_count = rover.custom_protocol_state.auto_pass_count == 0 ? 1 : rover.custom_protocol_state.auto_pass_count;
        rover.custom_protocol_state.fault_bits &= ~(kFourWISNavigationFaultBit | kFourWISControlTimeoutBit);
        if (rover.custom_protocol_state.work_mode == 1) {
            rover.custom_protocol_state.seed_motor_count = rover.custom_protocol_state.seed_motor_count == 0 ? 4 : rover.custom_protocol_state.seed_motor_count;
            rover.custom_protocol_state.seed_target_speed = rover.custom_protocol_state.seed_target_speed > 0.01f ?
                rover.custom_protocol_state.seed_target_speed :
                rover.custom_protocol_state.target_speed;
            rover.custom_protocol_state.seed_sync_with_speed = 1;
        }
        rover.set_steering_mode(STEERING_MODE_4WIS);
        return MAV_RESULT_ACCEPTED;
    case kCustomFourWISPauseAutoWork:
        rover.custom_protocol_state.auto_resume_state =
            rover.custom_protocol_state.auto_state == kFourWISAutoPaused ? rover.custom_protocol_state.auto_resume_state : rover.custom_protocol_state.auto_state;
        rover.custom_protocol_state.auto_state = kFourWISAutoPaused;
        rover.custom_protocol_state.target_vx = 0.0f;
        rover.custom_protocol_state.target_vy = 0.0f;
        rover.custom_protocol_state.target_wz = 0.0f;
        rover.custom_protocol_state.direct_wheel_active = false;
        rover.custom_protocol_state.implement_action = kFourWISImplementRaise;
        rover.set_mode(rover.mode_hold, ModeReason::GCS_COMMAND);
        return MAV_RESULT_ACCEPTED;
    case kCustomFourWISResumeAutoWork:
        if (is_estop_active(rover)) {
            return MAV_RESULT_DENIED;
        }
        if (!rover.fourwis_navigation_allows_auto_work()) {
            rover.custom_protocol_state.auto_state = kFourWISAutoFaultHold;
            rover.custom_protocol_state.fault_bits |= kFourWISNavigationFaultBit;
            return MAV_RESULT_TEMPORARILY_REJECTED;
        }
        rover.custom_protocol_state.active_task_id = static_cast<uint32_t>(packet.param1);
        rover.custom_protocol_state.auto_work_active = true;
        rover.custom_protocol_state.auto_state =
            rover.custom_protocol_state.auto_resume_state == kFourWISAutoIdle ?
            kFourWISAutoImplementLower :
            rover.custom_protocol_state.auto_resume_state;
        rover.custom_protocol_state.auto_state_start_ms = AP_HAL::millis();
        rover.custom_protocol_state.auto_last_update_ms = AP_HAL::millis();
        rover.custom_protocol_state.fault_bits &= ~kFourWISNavigationFaultBit;
        rover.set_steering_mode(STEERING_MODE_4WIS);
        return MAV_RESULT_ACCEPTED;
    case kCustomFourWISStopAutoWork:
        rover.fourwis_stop_auto_work(false);
        rover.custom_protocol_state.work_mode = kFourWISWorkModeNone;
        rover.custom_protocol_state.active_task_id = 0;
        rover.custom_protocol_state.auto_state = kFourWISAutoIdle;
        rover.custom_protocol_state.implement_action = kFourWISImplementRaise;
        rover.custom_protocol_state.seed_motor_rate = 0.0f;
        rover.set_mode(rover.mode_hold, ModeReason::GCS_COMMAND);
        return MAV_RESULT_ACCEPTED;
    case kCustomFourWISSetWorkParam:
    {
        if (is_estop_active(rover)) {
            return MAV_RESULT_DENIED;
        }
        const uint8_t source = static_cast<uint8_t>(packet.param5);
        if (!is_valid_control_source(source) || !command_source_matches(rover, source)) {
            return MAV_RESULT_DENIED;
        }
        switch (static_cast<uint8_t>(packet.param1)) {
        case kFourWISWorkParamSeedRate:
            rover.custom_protocol_state.implement_rate = finite_or_zero(packet.param2);
            rover.custom_protocol_state.seed_motor_rate = finite_or_zero(packet.param2);
            if (packet.param3 > 0.0f) {
                rover.custom_protocol_state.target_speed = finite_or_zero(packet.param3);
                rover.custom_protocol_state.seed_target_speed = finite_or_zero(packet.param3);
            }
            return MAV_RESULT_ACCEPTED;
        case kFourWISWorkParamCultivationDepth:
            rover.custom_protocol_state.implement_depth = finite_or_zero(packet.param2);
            return MAV_RESULT_ACCEPTED;
        case kFourWISWorkParamSpeedLimit:
            rover.custom_protocol_state.speed_limit = finite_or_zero(packet.param2);
            return MAV_RESULT_ACCEPTED;
        case kFourWISWorkParamImplementPosition:
            rover.custom_protocol_state.implement_depth = finite_or_zero(packet.param2);
            rover.custom_protocol_state.implement_position_pct = finite_or_zero(packet.param2);
            rover.custom_protocol_state.implement_action = 3; // HOLD_POSITION
            return MAV_RESULT_ACCEPTED;
        case kFourWISWorkParamWorkingWidth:
            rover.custom_protocol_state.auto_working_width_m = finite_or_zero(packet.param2);
            if (packet.param3 > 0.0f) {
                rover.custom_protocol_state.auto_rows_per_pass = static_cast<uint8_t>(packet.param3);
            }
            return MAV_RESULT_ACCEPTED;
        case kFourWISWorkParamRowLength:
            rover.custom_protocol_state.auto_row_length_m = finite_or_zero(packet.param2);
            return MAV_RESULT_ACCEPTED;
        case kFourWISWorkParamPassCount:
            rover.custom_protocol_state.auto_pass_count = static_cast<uint16_t>(MAX(packet.param2, 1.0f));
            return MAV_RESULT_ACCEPTED;
        case kFourWISWorkParamImplementTime:
            rover.custom_protocol_state.implement_transition_ms =
                static_cast<uint32_t>(constrain_float(packet.param2, 500.0f, 10000.0f));
            return MAV_RESULT_ACCEPTED;
        case kFourWISWorkParamRowHeading:
            rover.custom_protocol_state.auto_base_row_heading_rad = wrap_PI(radians(finite_or_zero(packet.param2)));
            rover.custom_protocol_state.auto_use_planned_heading = true;
            if (packet.param3 > 0.0f) {
                rover.custom_protocol_state.auto_row_end_tolerance_m = constrain_float(packet.param3, 0.02f, 1.0f);
            }
            return MAV_RESULT_ACCEPTED;
        default:
            return MAV_RESULT_FAILED;
        }
    }
    default:
        return MAV_RESULT_FAILED;
    }
}

void FourWISCustomMavlinkBridge::send_status_text(Rover &rover, const char *text, mavlink_severity_t severity)
{
    rover.gcs().send_text(severity, "%s", text);
}
