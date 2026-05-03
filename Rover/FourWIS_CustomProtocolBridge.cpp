#include "Rover.h"

void Rover::process_custom_protocol_byte(uint8_t byte)
{
    if (custom_protocol_rx_state == 0) {
        if (byte == FourWISProtocolFrame::kHeader1) {
            custom_protocol_rx_buffer.clear();
            custom_protocol_rx_buffer.push_back(byte);
            custom_protocol_rx_state = 1;
        }
        return;
    }

    custom_protocol_rx_buffer.push_back(byte);

    if (custom_protocol_rx_state == 1 && custom_protocol_rx_buffer.size() >= 2) {
        if (custom_protocol_rx_buffer[1] != FourWISProtocolFrame::kHeader2) {
            custom_protocol_rx_state = 0;
            custom_protocol_rx_buffer.clear();
            return;
        }
        custom_protocol_rx_state = 2;
        return;
    }

    if (custom_protocol_rx_state >= 2 && custom_protocol_rx_buffer.size() >= 7) {
        custom_protocol_expected_length = static_cast<uint16_t>(custom_protocol_rx_buffer[5] | (custom_protocol_rx_buffer[6] << 8));
        const uint16_t total = static_cast<uint16_t>(custom_protocol_expected_length + 9U);
        if (custom_protocol_rx_buffer.size() >= total) {
            FourWISProtocolFrame frame{};
            if (fourwis_decode_frame(custom_protocol_rx_buffer, frame)) {
                process_custom_protocol_frame(frame);
            }
            custom_protocol_rx_state = 0;
            custom_protocol_rx_buffer.clear();
            custom_protocol_expected_length = 0;
        }
    }
}

void Rover::process_custom_protocol_bytes(const uint8_t *data, uint16_t len)
{
    if (data == nullptr || len == 0) {
        return;
    }
    for (uint16_t i = 0; i < len; ++i) {
        process_custom_protocol_byte(data[i]);
    }
}

void Rover::process_custom_protocol_frame(const FourWISProtocolFrame &frame)
{
    FourWISAckPayload ack{};
    const bool accepted = custom_protocol_adapter.handleFrameWithAck(frame, ack);
    const std::vector<uint8_t> ack_payload = fourwis_encode_ack(ack);
    const std::vector<uint8_t> ack_frame = fourwis_encode_frame(0x02, frame.seq, ack_payload);
    (void)ack_frame;
    if (accepted) {
        send_custom_protocol_status();
    }
}
