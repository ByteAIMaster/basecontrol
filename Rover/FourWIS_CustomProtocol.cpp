#include "FourWIS_CustomProtocol.h"

#include <cstring>

namespace {

template <typename T>
void append_le_integral(std::vector<uint8_t> &buffer, T value)
{
    for (size_t i = 0; i < sizeof(T); ++i) {
        buffer.push_back(static_cast<uint8_t>((static_cast<uint64_t>(value) >> (8 * i)) & 0xFFU));
    }
}

template <typename T>
void append_le_float(std::vector<uint8_t> &buffer, T value)
{
    static_assert(sizeof(T) == sizeof(uint32_t), "unexpected float size");
    uint32_t raw = 0;
    std::memcpy(&raw, &value, sizeof(T));
    append_le_integral(buffer, raw);
}

} // namespace

uint16_t fourwis_crc16(const uint8_t *data, uint16_t length)
{
    uint16_t crc = 0xFFFFU;
    for (uint16_t i = 0; i < length; ++i) {
        crc ^= static_cast<uint16_t>(data[i]) << 8;
        for (uint8_t bit = 0; bit < 8; ++bit) {
            if (crc & 0x8000U) {
                crc = static_cast<uint16_t>((crc << 1) ^ 0x1021U);
            } else {
                crc <<= 1;
            }
        }
    }
    return crc;
}

std::vector<uint8_t> fourwis_encode_u8(uint8_t value)
{
    return {value};
}

std::vector<uint8_t> fourwis_encode_command(const FourWISCommandPayload &cmd)
{
    std::vector<uint8_t> payload;
    payload.reserve(1 + 1 + 4 * 4 + 4);
    payload.push_back(cmd.command_id);
    payload.push_back(cmd.flags);
    append_le_float(payload, cmd.f1);
    append_le_float(payload, cmd.f2);
    append_le_float(payload, cmd.f3);
    append_le_float(payload, cmd.f4);
    append_le_integral(payload, cmd.u1);
    return payload;
}

std::vector<uint8_t> fourwis_encode_telemetry(const FourWISTelemetryPayload &telemetry)
{
    std::vector<uint8_t> payload;
    payload.reserve(4 * 6 + 8);
    append_le_float(payload, telemetry.battery);
    append_le_float(payload, telemetry.speed);
    append_le_float(payload, telemetry.steering);
    append_le_float(payload, telemetry.latitude);
    append_le_float(payload, telemetry.longitude);
    append_le_float(payload, telemetry.heading);
    append_le_integral(payload, telemetry.fault_bits);
    append_le_integral(payload, telemetry.timestamp_ms);
    return payload;
}

std::vector<uint8_t> fourwis_encode_status(const FourWISStatusPayload &status)
{
    std::vector<uint8_t> payload;
    payload.reserve(1 + 1 + 4 * 4 + 8 + 5);
    payload.push_back(status.mode);
    payload.push_back(status.work_mode);
    append_le_float(payload, status.target_speed);
    append_le_float(payload, status.target_steering);
    append_le_float(payload, status.implement_depth);
    append_le_float(payload, status.implement_rate);
    append_le_integral(payload, status.flags);
    append_le_integral(payload, status.timestamp_ms);
    payload.push_back(status.auto_state);
    append_le_integral(payload, status.auto_current_pass);
    append_le_integral(payload, status.auto_pass_count);
    return payload;
}

std::vector<uint8_t> fourwis_encode_ack(const FourWISAckPayload &ack)
{
    std::vector<uint8_t> payload;
    payload.reserve(8);
    payload.push_back(ack.ack_seq);
    payload.push_back(ack.command_id);
    payload.push_back(ack.result);
    payload.push_back(ack.reason);
    append_le_integral(payload, ack.timestamp_ms);
    return payload;
}

std::vector<uint8_t> fourwis_encode_frame(uint8_t message_type, uint8_t seq, const std::vector<uint8_t> &payload)
{
    std::vector<uint8_t> frame;
    frame.reserve(payload.size() + 9U);
    frame.push_back(FourWISProtocolFrame::kHeader1);
    frame.push_back(FourWISProtocolFrame::kHeader2);
    frame.push_back(1);
    frame.push_back(message_type);
    frame.push_back(seq);
    append_le_integral(frame, static_cast<uint16_t>(payload.size()));
    frame.insert(frame.end(), payload.begin(), payload.end());

    const uint16_t crc = fourwis_crc16(frame.data() + 2, static_cast<uint16_t>(frame.size() - 2U));
    append_le_integral(frame, crc);
    return frame;
}

bool fourwis_decode_frame(const std::vector<uint8_t> &buffer, FourWISProtocolFrame &frame)
{
    if (buffer.size() < 9) {
        return false;
    }
    if (buffer[0] != FourWISProtocolFrame::kHeader1 || buffer[1] != FourWISProtocolFrame::kHeader2) {
        return false;
    }
    frame.version = buffer[2];
    frame.message_type = buffer[3];
    frame.seq = buffer[4];
    frame.payload_size = static_cast<uint16_t>(buffer[5] | (buffer[6] << 8));
    if (buffer.size() != static_cast<size_t>(frame.payload_size) + 9U) {
        return false;
    }
    frame.payload.assign(buffer.begin() + 7, buffer.end() - 2);
    frame.crc = static_cast<uint16_t>(buffer[buffer.size() - 2] | (buffer[buffer.size() - 1] << 8));
    return fourwis_crc16(buffer.data() + 2, static_cast<uint16_t>(buffer.size() - 4)) == frame.crc;
}
