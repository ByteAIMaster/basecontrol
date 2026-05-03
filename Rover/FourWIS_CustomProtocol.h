#pragma once

#include <stdint.h>
#include <vector>

struct FourWISProtocolFrame {
    static constexpr uint8_t kHeader1 = 0xAA;
    static constexpr uint8_t kHeader2 = 0x55;

    uint8_t version = 1;
    uint8_t message_type = 0;
    uint8_t seq = 0;
    uint16_t payload_size = 0;
    std::vector<uint8_t> payload;
    uint16_t crc = 0;
};

struct FourWISCommandPayload {
    uint8_t command_id = 0;
    uint8_t flags = 0;
    float f1 = 0.0f;
    float f2 = 0.0f;
    float f3 = 0.0f;
    float f4 = 0.0f;
    uint32_t u1 = 0;
};

struct FourWISTelemetryPayload {
    float battery = 0.0f;
    float speed = 0.0f;
    float steering = 0.0f;
    float latitude = 0.0f;
    float longitude = 0.0f;
    float heading = 0.0f;
    uint32_t fault_bits = 0;
    uint32_t timestamp_ms = 0;
};

struct FourWISStatusPayload {
    uint8_t mode = 0;
    uint8_t work_mode = 0;
    float target_speed = 0.0f;
    float target_steering = 0.0f;
    float implement_depth = 0.0f;
    float implement_rate = 0.0f;
    uint32_t flags = 0;
    uint32_t timestamp_ms = 0;
    uint8_t auto_state = 0;
    uint16_t auto_current_pass = 0;
    uint16_t auto_pass_count = 0;
};

struct FourWISAckPayload {
    uint8_t ack_seq = 0;
    uint8_t command_id = 0;
    uint8_t result = 0;
    uint8_t reason = 0;
    uint32_t timestamp_ms = 0;
};

enum FourWISCommandId : uint8_t {
    FOURWIS_CMD_SET_MODE = 0x01,
    FOURWIS_CMD_SET_VELOCITY = 0x02,
    FOURWIS_CMD_SET_WHEEL = 0x03,
    FOURWIS_CMD_EMERGENCY_STOP = 0x04,
    FOURWIS_CMD_SET_SEED_RATE = 0x10,
    FOURWIS_CMD_SET_CULTIVATION_DEPTH = 0x11,
    FOURWIS_CMD_SET_IMPLEMENT = 0x12,
    FOURWIS_CMD_MARK_POINT = 0x13,
    FOURWIS_CMD_ACQUIRE_CONTROL = 0x20,
    FOURWIS_CMD_RELEASE_CONTROL = 0x21,
    FOURWIS_CMD_START_AUTO_WORK = 0x30,
    FOURWIS_CMD_PAUSE_AUTO_WORK = 0x31,
    FOURWIS_CMD_RESUME_AUTO_WORK = 0x32,
    FOURWIS_CMD_STOP_AUTO_WORK = 0x33,
    FOURWIS_CMD_SET_WORK_PARAM = 0x34,
};

enum FourWISAckResult : uint8_t {
    FOURWIS_ACK_ACCEPTED = 0,
    FOURWIS_ACK_REJECTED = 1,
    FOURWIS_ACK_BUSY = 2,
    FOURWIS_ACK_TIMEOUT = 3,
    FOURWIS_ACK_PERMISSION_DENIED = 4,
    FOURWIS_ACK_BAD_PARAM = 5,
};

uint16_t fourwis_crc16(const uint8_t *data, uint16_t length);
std::vector<uint8_t> fourwis_encode_u8(uint8_t value);
std::vector<uint8_t> fourwis_encode_command(const FourWISCommandPayload &cmd);
std::vector<uint8_t> fourwis_encode_telemetry(const FourWISTelemetryPayload &telemetry);
std::vector<uint8_t> fourwis_encode_status(const FourWISStatusPayload &status);
std::vector<uint8_t> fourwis_encode_ack(const FourWISAckPayload &ack);
std::vector<uint8_t> fourwis_encode_frame(uint8_t message_type, uint8_t seq, const std::vector<uint8_t> &payload);
bool fourwis_decode_frame(const std::vector<uint8_t> &buffer, FourWISProtocolFrame &frame);
