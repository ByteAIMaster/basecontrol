#include "FourWIS_CustomProtocolAdapter.h"

#if AP_EXTERNAL_CONTROL_ENABLED
#include "Rover.h"
#include <AP_HAL/AP_HAL.h>
#endif

#include <cmath>

namespace {

constexpr uint8_t kFourWISDriveModeAutoPath = 4;
constexpr uint8_t kFourWISHeadlandTurnPivot180ThenShift = 1;
constexpr uint8_t kFourWISAutoIdle = 0;
constexpr uint8_t kFourWISAutoImplementLower = 5;
constexpr uint8_t kFourWISAutoPaused = 7;
constexpr uint8_t kFourWISAutoFaultHold = 8;
constexpr uint8_t kFourWISImplementRaise = 1;
constexpr uint8_t kFourWISImplementLower = 2;
constexpr uint8_t kFourWISImplementHoldPosition = 3;
constexpr uint32_t kFourWISEstopBit = 1U << 2;
constexpr uint32_t kFourWISControlTimeoutBit = 1U << 6;
constexpr uint32_t kFourWISNavigationFaultBit = 1U << 8;
constexpr float kFourWISMaxAutoSpeedMps = 1.67f;
constexpr uint8_t kFourWISWorkParamSeedRate = 1;
constexpr uint8_t kFourWISWorkParamCultivationDepth = 2;
constexpr uint8_t kFourWISWorkParamSpeedLimit = 3;
constexpr uint8_t kFourWISWorkParamImplementPosition = 4;
constexpr uint8_t kFourWISWorkParamWorkingWidth = 5;
constexpr uint8_t kFourWISWorkParamRowLength = 6;
constexpr uint8_t kFourWISWorkParamPassCount = 7;
constexpr uint8_t kFourWISWorkParamImplementTime = 8;
constexpr uint8_t kFourWISWorkParamRowHeading = 9;

float finite_or_zero(float value)
{
    return std::isfinite(value) ? value : 0.0f;
}

} // namespace

bool FourWISCustomProtocolAdapter::isCommandFrame(const FourWISProtocolFrame &frame) const
{
    return frame.message_type == 0x10;
}

bool FourWISCustomProtocolAdapter::decodeCommand(const FourWISProtocolFrame &frame, FourWISCommandPayload &cmd) const
{
    if (!isCommandFrame(frame) || frame.payload.size() < 22) {
        return false;
    }
    cmd.command_id = frame.payload[0];
    cmd.flags = frame.payload[1];
    std::memcpy(&cmd.f1, &frame.payload[2], sizeof(float));
    std::memcpy(&cmd.f2, &frame.payload[6], sizeof(float));
    std::memcpy(&cmd.f3, &frame.payload[10], sizeof(float));
    std::memcpy(&cmd.f4, &frame.payload[14], sizeof(float));
    std::memcpy(&cmd.u1, &frame.payload[18], sizeof(uint32_t));
    return true;
}

bool FourWISCustomProtocolAdapter::handleFrame(const FourWISProtocolFrame &frame)
{
#if AP_EXTERNAL_CONTROL_ENABLED
    if (!isCommandFrame(frame)) {
        return false;
    }

    FourWISCommandPayload cmd{};
    if (!decodeCommand(frame, cmd)) {
        return false;
    }

    switch (cmd.command_id) {
    case FOURWIS_CMD_EMERGENCY_STOP:
        rover.custom_protocol_state.target_vx = 0.0f;
        rover.custom_protocol_state.target_vy = 0.0f;
        rover.custom_protocol_state.target_wz = 0.0f;
        rover.custom_protocol_state.auto_work_active = false;
        rover.custom_protocol_state.direct_wheel_active = false;
        rover.custom_protocol_state.fault_bits |= kFourWISEstopBit;
        rover.set_mode(Mode::Number::Hold, ModeReason::GCS_COMMAND);
        rover.motor_test_stop();
        return true;
    case FOURWIS_CMD_SET_VELOCITY:
        rover.custom_protocol_state.target_vx = cmd.f1;
        rover.custom_protocol_state.target_vy = cmd.f3;
        rover.custom_protocol_state.target_wz = cmd.f2;
        rover.custom_protocol_state.speed_limit = cmd.f4;
        rover.custom_protocol_state.control_ttl_ms = cmd.u1 > 0 ? cmd.u1 : 300U;
        rover.custom_protocol_state.last_velocity_ms = AP_HAL::millis();
        rover.custom_protocol_state.target_speed = cmd.f1;
        rover.custom_protocol_state.target_steering = cmd.f2;
        rover.custom_protocol_state.direct_wheel_active = false;
        rover.custom_protocol_state.fault_bits &= ~kFourWISControlTimeoutBit;
        rover.set_steering_mode(STEERING_MODE_4WIS);
        (void)rover.set_desired_turn_rate_and_speed(degrees(cmd.f2), cmd.f1);
        return true;
    case FOURWIS_CMD_SET_MODE:
        rover.custom_protocol_state.drive_mode = static_cast<uint8_t>(cmd.f1);
        rover.custom_protocol_state.work_mode = static_cast<uint8_t>(cmd.f2);
        rover.custom_protocol_state.control_ttl_ms = cmd.u1 > 0 ? cmd.u1 : rover.custom_protocol_state.control_ttl_ms;
        return true;
    case FOURWIS_CMD_SET_SEED_RATE:
        rover.custom_protocol_state.implement_rate = cmd.f1;
        rover.custom_protocol_state.seed_motor_rate = cmd.f1;
        rover.custom_protocol_state.seed_motor_count = cmd.f2 > 0.0f ? static_cast<uint8_t>(cmd.f2) : 4;
        rover.custom_protocol_state.seed_sync_with_speed = cmd.f3 > 0.5f ? 1 : 0;
        rover.custom_protocol_state.seed_target_speed = cmd.f4;
        return true;
    case FOURWIS_CMD_SET_CULTIVATION_DEPTH:
        rover.custom_protocol_state.implement_depth = cmd.f1;
        rover.custom_protocol_state.auto_working_width_m = cmd.f2;
        rover.custom_protocol_state.auto_rows_per_pass = static_cast<uint8_t>(cmd.f3);
        return true;
    case FOURWIS_CMD_SET_IMPLEMENT:
        rover.custom_protocol_state.implement_action = static_cast<uint8_t>(cmd.f1);
        rover.custom_protocol_state.implement_depth = cmd.f2;
        rover.custom_protocol_state.implement_position_pct = cmd.f2;
        return true;
    case FOURWIS_CMD_ACQUIRE_CONTROL:
        rover.custom_protocol_state.control_source = static_cast<uint8_t>(cmd.f1);
        rover.custom_protocol_state.speed_limit = cmd.f2;
        rover.custom_protocol_state.control_ttl_ms = cmd.u1 > 0 ? cmd.u1 : 1000U;
        rover.custom_protocol_state.fault_bits &= ~kFourWISControlTimeoutBit;
        return true;
    case FOURWIS_CMD_RELEASE_CONTROL:
        rover.custom_protocol_state.control_source = 0;
        rover.custom_protocol_state.target_vx = 0.0f;
        rover.custom_protocol_state.target_vy = 0.0f;
        rover.custom_protocol_state.target_wz = 0.0f;
        rover.custom_protocol_state.direct_wheel_active = false;
        rover.custom_protocol_state.last_velocity_ms = 0;
        rover.custom_protocol_state.last_wheel_ms = 0;
        return true;
    case FOURWIS_CMD_START_AUTO_WORK:
        if ((rover.custom_protocol_state.fault_bits & kFourWISEstopBit) != 0) {
            return false;
        }
        if (!rover.fourwis_navigation_allows_auto_work()) {
            rover.custom_protocol_state.auto_state = kFourWISAutoFaultHold;
            rover.custom_protocol_state.fault_bits |= kFourWISNavigationFaultBit;
            rover.custom_protocol_state.implement_action = kFourWISImplementRaise;
            return false;
        }
        rover.custom_protocol_state.work_mode = static_cast<uint8_t>(cmd.f1);
        rover.custom_protocol_state.target_speed = constrain_float(finite_or_zero(cmd.f2), 0.0f, kFourWISMaxAutoSpeedMps);
        rover.custom_protocol_state.active_task_id = cmd.u1;
        rover.custom_protocol_state.target_vx = 0.0f;
        rover.custom_protocol_state.target_vy = 0.0f;
        rover.custom_protocol_state.target_wz = 0.0f;
        rover.custom_protocol_state.last_velocity_ms = AP_HAL::millis();
        rover.custom_protocol_state.control_ttl_ms = 500U;
        rover.custom_protocol_state.auto_working_width_m = finite_or_zero(cmd.f3);
        rover.custom_protocol_state.implement_depth = finite_or_zero(cmd.f4);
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
        rover.custom_protocol_state.auto_headland_turn = kFourWISHeadlandTurnPivot180ThenShift;
        rover.custom_protocol_state.fault_bits &= ~(kFourWISNavigationFaultBit | kFourWISControlTimeoutBit);
        if (rover.custom_protocol_state.work_mode == 1) {
            rover.custom_protocol_state.seed_motor_count = rover.custom_protocol_state.seed_motor_count == 0 ? 4 : rover.custom_protocol_state.seed_motor_count;
            rover.custom_protocol_state.seed_target_speed = rover.custom_protocol_state.target_speed;
            rover.custom_protocol_state.seed_sync_with_speed = 1;
        }
        rover.custom_protocol_state.drive_mode = kFourWISDriveModeAutoPath;
        rover.set_steering_mode(STEERING_MODE_4WIS);
        return true;
    case FOURWIS_CMD_PAUSE_AUTO_WORK:
        rover.custom_protocol_state.auto_resume_state =
            rover.custom_protocol_state.auto_state == kFourWISAutoPaused ? rover.custom_protocol_state.auto_resume_state : rover.custom_protocol_state.auto_state;
        rover.custom_protocol_state.auto_state = kFourWISAutoPaused;
        rover.custom_protocol_state.target_vx = 0.0f;
        rover.custom_protocol_state.target_vy = 0.0f;
        rover.custom_protocol_state.target_wz = 0.0f;
        rover.custom_protocol_state.direct_wheel_active = false;
        rover.custom_protocol_state.implement_action = kFourWISImplementRaise;
        rover.set_mode(Mode::Number::Hold, ModeReason::GCS_COMMAND);
        return true;
    case FOURWIS_CMD_RESUME_AUTO_WORK:
        if ((rover.custom_protocol_state.fault_bits & kFourWISEstopBit) != 0) {
            return false;
        }
        if (!rover.fourwis_navigation_allows_auto_work()) {
            rover.custom_protocol_state.auto_state = kFourWISAutoFaultHold;
            rover.custom_protocol_state.fault_bits |= kFourWISNavigationFaultBit;
            return false;
        }
        rover.custom_protocol_state.active_task_id = cmd.u1;
        rover.custom_protocol_state.auto_work_active = true;
        rover.custom_protocol_state.auto_state =
            rover.custom_protocol_state.auto_resume_state == kFourWISAutoIdle ?
            kFourWISAutoImplementLower :
            rover.custom_protocol_state.auto_resume_state;
        rover.custom_protocol_state.auto_state_start_ms = AP_HAL::millis();
        rover.custom_protocol_state.auto_last_update_ms = AP_HAL::millis();
        rover.custom_protocol_state.fault_bits &= ~kFourWISNavigationFaultBit;
        return true;
    case FOURWIS_CMD_STOP_AUTO_WORK:
        rover.fourwis_stop_auto_work(false);
        rover.custom_protocol_state.work_mode = 0;
        rover.custom_protocol_state.active_task_id = 0;
        rover.custom_protocol_state.seed_motor_rate = 0.0f;
        rover.set_mode(Mode::Number::Hold, ModeReason::GCS_COMMAND);
        return true;
    case FOURWIS_CMD_SET_WHEEL:
    {
        const uint8_t wheel_index = static_cast<uint8_t>(cmd.f1);
        if (wheel_index >= 4) {
            return false;
        }
        rover.custom_protocol_state.wheel_speed_radps[wheel_index] = cmd.f2;
        rover.custom_protocol_state.wheel_steer_angle_rad[wheel_index] = cmd.f3;
        rover.custom_protocol_state.wheel_ttl_ms = cmd.u1 > 0 ? cmd.u1 : 300U;
        rover.custom_protocol_state.last_wheel_ms = AP_HAL::millis();
        rover.custom_protocol_state.direct_wheel_active = true;
        rover.custom_protocol_state.fault_bits &= ~kFourWISControlTimeoutBit;
        rover.set_steering_mode(STEERING_MODE_4WIS);
        return true;
    }
    case FOURWIS_CMD_MARK_POINT:
        if ((rover.custom_protocol_state.fault_bits & kFourWISEstopBit) != 0) {
            return false;
        }
        rover.custom_protocol_state.marker_active = true;
        rover.custom_protocol_state.marker_output_pct = constrain_float(
            cmd.f3 > 0.0f ? cmd.f3 : 1000.0f,
            0.0f,
            1000.0f);
        rover.custom_protocol_state.marker_until_ms =
            AP_HAL::millis() + static_cast<uint32_t>(cmd.f2 > 0.0f ? cmd.f2 : 500.0f);
        return true;
    case FOURWIS_CMD_SET_WORK_PARAM:
        if ((rover.custom_protocol_state.fault_bits & kFourWISEstopBit) != 0) {
            return false;
        }
        switch (static_cast<uint8_t>(cmd.f1)) {
        case kFourWISWorkParamSeedRate:
            rover.custom_protocol_state.implement_rate = finite_or_zero(cmd.f2);
            rover.custom_protocol_state.seed_motor_rate = finite_or_zero(cmd.f2);
            if (cmd.f3 > 0.0f) {
                rover.custom_protocol_state.target_speed = finite_or_zero(cmd.f3);
                rover.custom_protocol_state.seed_target_speed = finite_or_zero(cmd.f3);
            }
            return true;
        case kFourWISWorkParamCultivationDepth:
            rover.custom_protocol_state.implement_depth = finite_or_zero(cmd.f2);
            return true;
        case kFourWISWorkParamSpeedLimit:
            rover.custom_protocol_state.speed_limit = finite_or_zero(cmd.f2);
            return true;
        case kFourWISWorkParamImplementPosition:
            rover.custom_protocol_state.implement_depth = finite_or_zero(cmd.f2);
            rover.custom_protocol_state.implement_position_pct = finite_or_zero(cmd.f2);
            rover.custom_protocol_state.implement_action = kFourWISImplementHoldPosition;
            return true;
        case kFourWISWorkParamWorkingWidth:
            rover.custom_protocol_state.auto_working_width_m = finite_or_zero(cmd.f2);
            if (cmd.f3 > 0.0f) {
                rover.custom_protocol_state.auto_rows_per_pass = static_cast<uint8_t>(cmd.f3);
            }
            return true;
        case kFourWISWorkParamRowLength:
            rover.custom_protocol_state.auto_row_length_m = finite_or_zero(cmd.f2);
            return true;
        case kFourWISWorkParamPassCount:
            rover.custom_protocol_state.auto_pass_count = static_cast<uint16_t>(MAX(cmd.f2, 1.0f));
            return true;
        case kFourWISWorkParamImplementTime:
            rover.custom_protocol_state.implement_transition_ms =
                static_cast<uint32_t>(constrain_float(cmd.f2, 500.0f, 10000.0f));
            return true;
        case kFourWISWorkParamRowHeading:
            rover.custom_protocol_state.auto_base_row_heading_rad = wrap_PI(radians(finite_or_zero(cmd.f2)));
            rover.custom_protocol_state.auto_use_planned_heading = true;
            if (cmd.f3 > 0.0f) {
                rover.custom_protocol_state.auto_row_end_tolerance_m = constrain_float(cmd.f3, 0.02f, 1.0f);
            }
            return true;
        default:
            return false;
        }
    default:
        return false;
    }
#else
    (void)frame;
    return false;
#endif
}

bool FourWISCustomProtocolAdapter::handleFrameWithAck(const FourWISProtocolFrame &frame, FourWISAckPayload &ack)
{
    ack.ack_seq = frame.seq;
#if AP_EXTERNAL_CONTROL_ENABLED
    ack.timestamp_ms = AP_HAL::millis();
#else
    ack.timestamp_ms = 0;
#endif

    FourWISCommandPayload cmd{};
    if (!decodeCommand(frame, cmd)) {
        ack.command_id = 0;
        ack.result = FOURWIS_ACK_BAD_PARAM;
        ack.reason = 1;
        return false;
    }

    ack.command_id = cmd.command_id;
    const bool accepted = handleFrame(frame);
    ack.result = accepted ? FOURWIS_ACK_ACCEPTED : FOURWIS_ACK_REJECTED;
    ack.reason = accepted ? 0 : 1;
    return accepted;
}

FourWISStatusPayload FourWISCustomProtocolAdapter::buildStatus() const
{
    FourWISStatusPayload status{};
#if AP_EXTERNAL_CONTROL_ENABLED
    status.mode = rover.get_mode();
    status.work_mode = rover.custom_protocol_state.work_mode;
    status.target_speed = rover.custom_protocol_state.target_speed;
    status.target_steering = rover.custom_protocol_state.target_steering;
    status.implement_depth = rover.custom_protocol_state.implement_depth;
    status.implement_rate = rover.custom_protocol_state.implement_rate;
    status.flags = rover.custom_protocol_state.fault_bits;
    status.timestamp_ms = millis();
    status.auto_state = rover.custom_protocol_state.auto_state;
    status.auto_current_pass = rover.custom_protocol_state.auto_current_pass;
    status.auto_pass_count = rover.custom_protocol_state.auto_pass_count;
#endif
    return status;
}
