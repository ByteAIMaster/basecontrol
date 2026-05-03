#pragma once

#include <GCS_MAVLink/GCS.h>

class Rover;

class FourWISCustomMavlinkBridge {
public:
    static bool is_fourwis_command(uint16_t command);
    static MAV_RESULT handle_command_long(Rover &rover, const mavlink_command_long_t &packet, const mavlink_message_t &msg);
    static void send_status_text(Rover &rover, const char *text, mavlink_severity_t severity = MAV_SEVERITY_INFO);
};
