#pragma once

#include "FourWIS_CustomProtocol.h"

class FourWISCustomProtocolAdapter {
public:
    bool handleFrame(const FourWISProtocolFrame &frame);
    bool handleFrameWithAck(const FourWISProtocolFrame &frame, FourWISAckPayload &ack);
    FourWISStatusPayload buildStatus() const;
    bool isCommandFrame(const FourWISProtocolFrame &frame) const;
    bool decodeCommand(const FourWISProtocolFrame &frame, FourWISCommandPayload &cmd) const;
};
