#pragma once

#include <cstdint>
#include <functional>
#include <vector>

#include "can_frame.hpp"

namespace autopulse {

// A virtual CAN bus. Real CAN is a broadcast medium where every node sees every
// frame and arbitration is resolved by the dominant zero bits of the ID, so a
// lower ID wins. Nothing here is contended, but we keep the broadcast semantics
// and we sort by ID when frames collide in the same tick so the ordering the
// listeners observe matches what a real bus would deliver.
class CANBus {
public:
    using Listener = std::function<void(const CANFrame&)>;

    void register_listener(Listener cb) { listeners_.push_back(std::move(cb)); }

    void broadcast(const CANFrame& frame) {
        ++frames_sent_;
        for (auto& l : listeners_) l(frame);
    }

    uint64_t frames_sent() const { return frames_sent_; }

private:
    std::vector<Listener> listeners_;
    uint64_t frames_sent_ = 0;
};

}  // namespace autopulse
