#pragma once

#include <array>
#include <cstdint>
#include <cstring>

namespace autopulse {

// A CAN 2.0 data frame as it appears on the wire, minus the bits the controller
// handles for us (SOF, CRC, ACK, EOF). This is what a Vector CANoe or a PEAK
// dongle hands you when you read from the bus.
struct CANFrame {
    uint32_t id = 0;             // 11 bit standard or 29 bit extended arbitration ID
    uint8_t dlc = 0;             // Data Length Code, 0 to 8
    std::array<uint8_t, 8> data{};
    uint64_t timestamp_us = 0;   // microseconds since simulation start

    bool extended() const { return id > 0x7FF; }
};

// Serialized frame layout shared by the C++ simulator, the Go gateway, and the
// Python backend. 21 bytes, little endian, no padding.
//
//   offset 0   uint32  can_id
//   offset 4   uint8   dlc
//   offset 5   uint8   data[8]
//   offset 13  uint64  timestamp_us
//
constexpr size_t kWireFrameSize = 21;

// Encodes a frame into exactly kWireFrameSize bytes. We write the integer fields
// byte by byte rather than memcpy the struct so the layout does not depend on the
// compiler's padding or the host's endianness.
inline void serialize(const CANFrame& f, uint8_t* out) {
    out[0] = static_cast<uint8_t>(f.id & 0xFF);
    out[1] = static_cast<uint8_t>((f.id >> 8) & 0xFF);
    out[2] = static_cast<uint8_t>((f.id >> 16) & 0xFF);
    out[3] = static_cast<uint8_t>((f.id >> 24) & 0xFF);
    out[4] = f.dlc;
    std::memcpy(out + 5, f.data.data(), 8);
    for (int i = 0; i < 8; ++i) {
        out[13 + i] = static_cast<uint8_t>((f.timestamp_us >> (8 * i)) & 0xFF);
    }
}

inline CANFrame deserialize(const uint8_t* in) {
    CANFrame f;
    f.id = static_cast<uint32_t>(in[0]) | (static_cast<uint32_t>(in[1]) << 8) |
           (static_cast<uint32_t>(in[2]) << 16) | (static_cast<uint32_t>(in[3]) << 24);
    f.dlc = in[4];
    std::memcpy(f.data.data(), in + 5, 8);
    f.timestamp_us = 0;
    for (int i = 0; i < 8; ++i) {
        f.timestamp_us |= static_cast<uint64_t>(in[13 + i]) << (8 * i);
    }
    return f;
}

}  // namespace autopulse
