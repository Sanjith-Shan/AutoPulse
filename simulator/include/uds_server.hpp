#pragma once

#include <cstdint>
#include <vector>

#include "can_frame.hpp"
#include "dtc.hpp"
#include "isotp.hpp"
#include "plant.hpp"

namespace autopulse {

// ISO 14229 diagnostic server for the powertrain ECU. It answers tester requests that
// arrive on the physical and functional request IDs and replies on the physical
// response ID over ISO-TP. It reads live values straight from the plant so a tester
// sees the same numbers the ECU would sense.
class UdsServer {
public:
    UdsServer(const PlantState& plant, DTCStore& dtcs);

    // Feeds one bus frame. Frames on the diagnostic request IDs are processed and all
    // other traffic is ignored. Any response is appended to out_frames.
    void on_frame(const CANFrame& f, std::vector<CANFrame>& out_frames);

    // Releases any pending multi frame response bytes once flow control allows.
    void pump(std::vector<CANFrame>& out_frames);

    // Physical request, functional request, and physical response CAN IDs.
    static constexpr uint32_t kPhysReqId = 0x7E0;
    static constexpr uint32_t kFuncReqId = 0x7DF;
    static constexpr uint32_t kRespId = 0x7E8;

private:
    void dispatch(const std::vector<uint8_t>& req, std::vector<CANFrame>& out_frames);

    void handle_session_control(const std::vector<uint8_t>& req,
                                std::vector<CANFrame>& out_frames);
    void handle_read_did(const std::vector<uint8_t>& req,
                         std::vector<CANFrame>& out_frames);
    void handle_read_dtc(const std::vector<uint8_t>& req,
                         std::vector<CANFrame>& out_frames);
    void handle_clear_dtc(const std::vector<uint8_t>& req,
                          std::vector<CANFrame>& out_frames);
    void handle_tester_present(const std::vector<uint8_t>& req,
                               std::vector<CANFrame>& out_frames);

    void send_positive(const std::vector<uint8_t>& resp, std::vector<CANFrame>& out_frames);
    void send_negative(uint8_t sid, uint8_t nrc, std::vector<CANFrame>& out_frames);

    const PlantState& plant_;
    DTCStore& dtcs_;
    IsoTpTransport transport_;
};

}  // namespace autopulse
