#include "Rover.h"

#include <cstdio>

void Rover::send_custom_protocol_status()
{
    custom_protocol_state.mode = get_mode();

    FourWISStatusPayload status{};
    status.mode = custom_protocol_state.mode;
    status.work_mode = custom_protocol_state.work_mode;
    status.target_speed = custom_protocol_state.target_speed;
    status.target_steering = custom_protocol_state.target_steering;
    status.implement_depth = custom_protocol_state.implement_depth;
    status.implement_rate = custom_protocol_state.implement_rate;
    status.flags = custom_protocol_state.fault_bits;
    status.timestamp_ms = millis();
    status.auto_state = custom_protocol_state.auto_state;
    status.auto_current_pass = custom_protocol_state.auto_current_pass;
    status.auto_pass_count = custom_protocol_state.auto_pass_count;

    const std::vector<uint8_t> payload = fourwis_encode_status(status);
    (void)payload;
    send_custom_protocol_status_text();
}

void Rover::send_custom_protocol_status_text()
{
    const uint32_t now_ms = millis();
    if (now_ms - custom_protocol_state.last_status_text_ms < 200U) {
        return;
    }
    custom_protocol_state.last_status_text_ms = now_ms;

    char text[128];
    std::snprintf(
        text,
        sizeof(text),
        "FWSTAT,%u,%u,%u,%.1f,%.1f,%.1f,%.1f,%lx,%lx,%u,%u",
        static_cast<unsigned>(custom_protocol_state.drive_mode),
        static_cast<unsigned>(custom_protocol_state.work_mode),
        static_cast<unsigned>(custom_protocol_state.control_source),
        static_cast<double>(custom_protocol_state.target_vx),
        static_cast<double>(custom_protocol_state.target_vy),
        static_cast<double>(custom_protocol_state.target_wz),
        static_cast<double>(custom_protocol_state.speed_limit),
        static_cast<unsigned long>(custom_protocol_state.fault_bits),
        static_cast<unsigned long>(custom_protocol_state.active_task_id),
        static_cast<unsigned>(custom_protocol_state.auto_state),
        static_cast<unsigned>(custom_protocol_state.auto_current_pass));
    gcs().send_text(MAV_SEVERITY_INFO, "%s", text);
}
