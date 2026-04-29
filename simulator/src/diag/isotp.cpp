#include "isotp.hpp"

namespace autopulse {

IsoTpTransport::IsoTpTransport(uint32_t rx_id, uint32_t tx_id)
    : rx_id_(rx_id), tx_id_(tx_id) {}

CANFrame IsoTpTransport::make_tx_frame() const {
    CANFrame f;
    f.id = tx_id_;
    f.dlc = 8;
    f.data.fill(kPadding);
    return f;
}

void IsoTpTransport::emit_flow_control(std::vector<CANFrame>& out_frames) {
    // ContinueToSend with block size 0 and STmin 0 tells the sender to stream every
    // remaining frame with no gap. This is the simplest flow control a receiver can
    // grant and it is all this transport needs.
    CANFrame f = make_tx_frame();
    f.data[0] = 0x30;
    f.data[1] = 0x00;
    f.data[2] = 0x00;
    out_frames.push_back(f);
}

std::optional<std::vector<uint8_t>> IsoTpTransport::on_frame(
    const CANFrame& f, std::vector<CANFrame>& out_frames) {
    // This transport is bound to one address pair, so a frame on any other ID is not
    // ours. Both inbound data and the peer's flow control arrive on the receive ID.
    if (f.id != rx_id_) {
        return std::nullopt;
    }
    // A frame with no data byte carries no PCI and cannot be an ISO-TP frame.
    if (f.dlc == 0) {
        return std::nullopt;
    }

    const uint8_t pci = static_cast<uint8_t>((f.data[0] >> 4) & 0x0F);

    switch (pci) {
        case 0x0: {
            // Single Frame. The low nibble is the length and it must fit in the frame.
            const uint8_t len = static_cast<uint8_t>(f.data[0] & 0x0F);
            if (len == 0 || len > 7 || len + 1 > f.dlc) {
                return std::nullopt;
            }
            std::vector<uint8_t> msg(f.data.begin() + 1, f.data.begin() + 1 + len);
            rx_active_ = false;
            return msg;
        }

        case 0x1: {
            // First Frame. Need two header bytes for the 12 bit length.
            if (f.dlc < 2) {
                return std::nullopt;
            }
            const uint16_t len =
                static_cast<uint16_t>(((f.data[0] & 0x0F) << 8) | f.data[1]);
            // A First Frame that declares more than the ISO limit is malformed or
            // hostile, so drop it rather than allocate against an attacker's number.
            // A payload of 7 or fewer bytes should never arrive as a First Frame.
            if (len > kMaxSegmentedLen || len < 8) {
                rx_active_ = false;
                return std::nullopt;
            }
            rx_active_ = true;
            rx_expected_len_ = len;
            rx_next_seq_ = 1;
            rx_buffer_.clear();
            rx_buffer_.reserve(len);
            // Six payload bytes ride in a First Frame. Never copy past the frame or past
            // the declared length.
            for (size_t i = 2; i < 8 && rx_buffer_.size() < rx_expected_len_; ++i) {
                rx_buffer_.push_back(f.data[i]);
            }
            emit_flow_control(out_frames);
            return std::nullopt;
        }

        case 0x2: {
            // Consecutive Frame. Ignore stray frames when no reassembly is running.
            if (!rx_active_) {
                return std::nullopt;
            }
            const uint8_t seq = static_cast<uint8_t>(f.data[0] & 0x0F);
            // A sequence gap means a frame was lost or the stream is corrupt. Drop the
            // whole message rather than splice mismatched bytes together.
            if (seq != rx_next_seq_) {
                reset();
                return std::nullopt;
            }
            rx_next_seq_ = static_cast<uint8_t>((rx_next_seq_ + 1) & 0x0F);
            for (size_t i = 1; i < 8 && rx_buffer_.size() < rx_expected_len_; ++i) {
                rx_buffer_.push_back(f.data[i]);
            }
            if (rx_buffer_.size() >= rx_expected_len_) {
                std::vector<uint8_t> msg = std::move(rx_buffer_);
                rx_active_ = false;
                rx_buffer_.clear();
                return msg;
            }
            return std::nullopt;
        }

        case 0x3: {
            // Flow Control from the peer applies to a transmission we started.
            const uint8_t fs = static_cast<uint8_t>(f.data[0] & 0x0F);
            if (fs == 0x2) {
                // Overflow. The receiver cannot take the message, so abandon it.
                tx_active_ = false;
                tx_payload_.clear();
            } else if (fs == 0x0) {
                // ContinueToSend. Release the queued Consecutive Frames now.
                tx_cts_ = true;
                pump(out_frames);
            }
            // WAIT (0x1) leaves the transmission queued until a later ContinueToSend.
            return std::nullopt;
        }

        default:
            return std::nullopt;
    }
}

void IsoTpTransport::send(const std::vector<uint8_t>& payload,
                          std::vector<CANFrame>& out_frames) {
    if (payload.empty()) {
        return;
    }

    if (payload.size() <= 7) {
        // Single Frame. The whole message fits behind one PCI byte.
        CANFrame f = make_tx_frame();
        f.data[0] = static_cast<uint8_t>(payload.size() & 0x0F);
        for (size_t i = 0; i < payload.size(); ++i) {
            f.data[1 + i] = payload[i];
        }
        out_frames.push_back(f);
        return;
    }

    // Longer payloads need segmentation. Refuse anything past the 12 bit length limit.
    if (payload.size() > kMaxSegmentedLen) {
        return;
    }

    tx_active_ = true;
    tx_cts_ = false;
    tx_payload_ = payload;
    tx_offset_ = 0;
    tx_next_seq_ = 1;

    // First Frame carries the length and the first six payload bytes.
    CANFrame f = make_tx_frame();
    f.data[0] = static_cast<uint8_t>(0x10 | ((payload.size() >> 8) & 0x0F));
    f.data[1] = static_cast<uint8_t>(payload.size() & 0xFF);
    for (size_t i = 0; i < 6 && tx_offset_ < tx_payload_.size(); ++i, ++tx_offset_) {
        f.data[2 + i] = tx_payload_[tx_offset_];
    }
    out_frames.push_back(f);
}

bool IsoTpTransport::has_pending() const {
    return tx_active_ && tx_offset_ < tx_payload_.size();
}

void IsoTpTransport::pump(std::vector<CANFrame>& out_frames) {
    // Nothing is released until the receiver grants ContinueToSend. This is the flow
    // control handshake that keeps a fast sender from overrunning a slow receiver.
    if (!tx_active_ || !tx_cts_) {
        return;
    }

    while (tx_offset_ < tx_payload_.size()) {
        CANFrame f = make_tx_frame();
        f.data[0] = static_cast<uint8_t>(0x20 | (tx_next_seq_ & 0x0F));
        for (size_t i = 0; i < 7 && tx_offset_ < tx_payload_.size(); ++i, ++tx_offset_) {
            f.data[1 + i] = tx_payload_[tx_offset_];
        }
        tx_next_seq_ = static_cast<uint8_t>((tx_next_seq_ + 1) & 0x0F);
        out_frames.push_back(f);
    }

    // The whole payload is on the wire, so tear down the transmission state.
    tx_active_ = false;
    tx_cts_ = false;
    tx_payload_.clear();
    tx_offset_ = 0;
}

void IsoTpTransport::reset() {
    rx_active_ = false;
    rx_buffer_.clear();
    rx_expected_len_ = 0;
    rx_next_seq_ = 1;

    tx_active_ = false;
    tx_cts_ = false;
    tx_payload_.clear();
    tx_offset_ = 0;
    tx_next_seq_ = 1;
}

}  // namespace autopulse
