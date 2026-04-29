#pragma once

#include <cstdint>
#include <optional>
#include <vector>

#include "can_frame.hpp"

namespace autopulse {

// ISO 15765-2 transport of UDS messages over classic 8 byte CAN frames. One instance
// handles one address pair. Reception reassembles inbound segments and transmission
// segments an outbound payload. Both directions are driven a frame at a time so the
// same object works inside a single threaded sim step with no blocking.
class IsoTpTransport {
public:
    IsoTpTransport(uint32_t rx_id, uint32_t tx_id);

    // Feeds one received CAN frame. When the frame completes a reassembled message the
    // full payload is returned. A First Frame also queues a Flow Control into out_frames
    // and a Flow Control from a peer unblocks a transmission in progress.
    std::optional<std::vector<uint8_t>> on_frame(const CANFrame& f,
                                                 std::vector<CANFrame>& out_frames);

    // Segments a payload for transmission. Seven bytes or fewer go out as a Single Frame
    // immediately. Longer payloads emit a First Frame now and hold the rest until a Flow
    // Control ContinueToSend arrives, at which point pump releases them.
    void send(const std::vector<uint8_t>& payload, std::vector<CANFrame>& out_frames);

    bool has_pending() const;

    // Emits queued Consecutive Frames once flow control permits.
    void pump(std::vector<CANFrame>& out_frames);

    void reset();

    // Padding value for unused CAN payload bytes. Classic CAN carries a fixed 8 byte
    // payload behind its DLC, so a short ISO-TP frame must fill the remaining bytes.
    // Many OEMs pad with 0xAA because its alternating bit pattern is easy to spot on a
    // logic analyser.
    static constexpr uint8_t kPadding = 0xAA;

    // ISO 15765-2 caps a segmented message length at 12 bits, so 4095 bytes.
    static constexpr uint16_t kMaxSegmentedLen = 0x0FFF;

private:
    void emit_flow_control(std::vector<CANFrame>& out_frames);
    CANFrame make_tx_frame() const;

    uint32_t rx_id_;
    uint32_t tx_id_;

    // Reassembly state for the receive direction.
    bool rx_active_ = false;
    std::vector<uint8_t> rx_buffer_;
    size_t rx_expected_len_ = 0;
    uint8_t rx_next_seq_ = 1;

    // Segmentation state for the transmit direction.
    bool tx_active_ = false;
    bool tx_cts_ = false;
    std::vector<uint8_t> tx_payload_;
    size_t tx_offset_ = 0;
    uint8_t tx_next_seq_ = 1;
};

}  // namespace autopulse
