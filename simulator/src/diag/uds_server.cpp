#include "uds_server.hpp"

#include <cmath>
#include <cstring>
#include <string>

namespace autopulse {

namespace {

// ISO 14229 service identifiers.
constexpr uint8_t kSidSessionControl = 0x10;
constexpr uint8_t kSidClearDtc = 0x14;
constexpr uint8_t kSidReadDtc = 0x19;
constexpr uint8_t kSidReadDid = 0x22;
constexpr uint8_t kSidTesterPresent = 0x3E;

// A positive response SID is the request SID plus 0x40.
constexpr uint8_t kPositiveOffset = 0x40;

// Negative response codes used by this server.
constexpr uint8_t kNrcServiceNotSupported = 0x11;
constexpr uint8_t kNrcSubFunctionNotSupported = 0x12;
constexpr uint8_t kNrcIncorrectLength = 0x13;
constexpr uint8_t kNrcConditionsNotCorrect = 0x22;
constexpr uint8_t kNrcRequestOutOfRange = 0x31;

// Bit 7 of a subfunction byte asks the server to withhold a positive response. Negative
// responses are always sent regardless of this bit.
constexpr uint8_t kSuppressPosRspBit = 0x80;

void push_be16(std::vector<uint8_t>& v, uint16_t x) {
    v.push_back(static_cast<uint8_t>((x >> 8) & 0xFF));
    v.push_back(static_cast<uint8_t>(x & 0xFF));
}

void push_be32(std::vector<uint8_t>& v, uint32_t x) {
    v.push_back(static_cast<uint8_t>((x >> 24) & 0xFF));
    v.push_back(static_cast<uint8_t>((x >> 16) & 0xFF));
    v.push_back(static_cast<uint8_t>((x >> 8) & 0xFF));
    v.push_back(static_cast<uint8_t>(x & 0xFF));
}

void push_ascii(std::vector<uint8_t>& v, const char* s) {
    const size_t n = std::strlen(s);
    for (size_t i = 0; i < n; ++i) {
        v.push_back(static_cast<uint8_t>(s[i]));
    }
}

// Quantises a physical value into an unsigned integer of the given width, clamping to the
// encodable range so a hostile or extreme plant value cannot wrap.
uint32_t quantise_u(double physical, double factor, uint32_t max_raw) {
    double raw = std::lround(physical / factor);
    if (raw < 0.0) {
        return 0;
    }
    if (raw > static_cast<double>(max_raw)) {
        return max_raw;
    }
    return static_cast<uint32_t>(raw);
}

int16_t quantise_i16(double physical, double factor) {
    double raw = std::lround(physical / factor);
    if (raw < -32768.0) {
        return -32768;
    }
    if (raw > 32767.0) {
        return 32767;
    }
    return static_cast<int16_t>(raw);
}

}  // namespace

UdsServer::UdsServer(const PlantState& plant, DTCStore& dtcs)
    : plant_(plant), dtcs_(dtcs), transport_(kPhysReqId, kRespId) {}

void UdsServer::on_frame(const CANFrame& f, std::vector<CANFrame>& out_frames) {
    // Only diagnostic request traffic is ours. Everything else on the bus is ignored.
    // Flow control from the tester also arrives on the physical request ID and the
    // transport consumes it to release a pending multi frame response.
    if (f.id != kPhysReqId && f.id != kFuncReqId) {
        return;
    }
    // A functional request carries the same service semantics as a physical one and the
    // reply still goes out on the physical response ID. The transport is bound to the
    // physical request ID, so present a functional frame to it under that ID.
    CANFrame local = f;
    if (local.id == kFuncReqId) {
        local.id = kPhysReqId;
    }
    auto msg = transport_.on_frame(local, out_frames);
    if (msg.has_value()) {
        dispatch(*msg, out_frames);
    }
}

void UdsServer::pump(std::vector<CANFrame>& out_frames) {
    transport_.pump(out_frames);
}

void UdsServer::send_positive(const std::vector<uint8_t>& resp,
                              std::vector<CANFrame>& out_frames) {
    transport_.send(resp, out_frames);
}

void UdsServer::send_negative(uint8_t sid, uint8_t nrc, std::vector<CANFrame>& out_frames) {
    // Negative response format is 0x7F, the echoed request SID, then the NRC.
    std::vector<uint8_t> resp = {0x7F, sid, nrc};
    transport_.send(resp, out_frames);
}

void UdsServer::dispatch(const std::vector<uint8_t>& req,
                         std::vector<CANFrame>& out_frames) {
    if (req.empty()) {
        return;
    }
    switch (req[0]) {
        case kSidSessionControl:
            handle_session_control(req, out_frames);
            break;
        case kSidClearDtc:
            handle_clear_dtc(req, out_frames);
            break;
        case kSidReadDtc:
            handle_read_dtc(req, out_frames);
            break;
        case kSidReadDid:
            handle_read_did(req, out_frames);
            break;
        case kSidTesterPresent:
            handle_tester_present(req, out_frames);
            break;
        default:
            send_negative(req[0], kNrcServiceNotSupported, out_frames);
            break;
    }
}

void UdsServer::handle_session_control(const std::vector<uint8_t>& req,
                                       std::vector<CANFrame>& out_frames) {
    if (req.size() < 2) {
        send_negative(kSidSessionControl, kNrcIncorrectLength, out_frames);
        return;
    }
    const uint8_t raw = req[1];
    const bool suppress = (raw & kSuppressPosRspBit) != 0;
    const uint8_t sub = static_cast<uint8_t>(raw & 0x7F);

    if (sub != 0x01 && sub != 0x03) {
        send_negative(kSidSessionControl, kNrcSubFunctionNotSupported, out_frames);
        return;
    }
    if (suppress) {
        return;
    }
    // P2 server max 0x0032 and P2 extended server max 0x01F4, both big endian, are the
    // session timing parameters a tester needs before it starts polling.
    std::vector<uint8_t> resp = {static_cast<uint8_t>(kSidSessionControl + kPositiveOffset),
                                 sub, 0x00, 0x32, 0x01, 0xF4};
    send_positive(resp, out_frames);
}

void UdsServer::handle_read_did(const std::vector<uint8_t>& req,
                                std::vector<CANFrame>& out_frames) {
    if (req.size() < 3) {
        send_negative(kSidReadDid, kNrcIncorrectLength, out_frames);
        return;
    }
    const uint16_t did = static_cast<uint16_t>((req[1] << 8) | req[2]);

    std::vector<uint8_t> resp = {static_cast<uint8_t>(kSidReadDid + kPositiveOffset),
                                 req[1], req[2]};

    // A production ECU would gate identity and security relevant DIDs behind 0x27
    // SecurityAccess. This sim keeps every DID open on purpose to stay simple.
    switch (did) {
        case 0xF190: {
            // VIN is 17 ASCII bytes, which overflows a single frame and forces the ISO-TP
            // multi frame path. That coverage is the reason the VIN is read here.
            const char* vin = "AUTOPULSE0SIM0001";
            if (std::strlen(vin) != 17) {
                send_negative(kSidReadDid, kNrcRequestOutOfRange, out_frames);
                return;
            }
            push_ascii(resp, vin);
            break;
        }
        case 0xF18C: {
            const char* serial = "APX0000001";
            if (std::strlen(serial) != 10) {
                send_negative(kSidReadDid, kNrcRequestOutOfRange, out_frames);
                return;
            }
            push_ascii(resp, serial);
            break;
        }
        case 0xF195:
            push_ascii(resp, "1.0a");
            break;
        case 0x0100:
            push_be16(resp, static_cast<uint16_t>(
                                quantise_u(plant_.pack_soc_pct, 0.01, 0xFFFF)));
            break;
        case 0x0101:
            push_be16(resp, static_cast<uint16_t>(
                                quantise_u(plant_.pack_voltage_v, 0.01, 0xFFFF)));
            break;
        case 0x0102:
            push_be16(resp, static_cast<uint16_t>(quantise_i16(plant_.motor_temp_c, 0.1)));
            break;
        case 0x0103:
            push_be32(resp, quantise_u(plant_.odometer_km, 0.001, 0xFFFFFFFFu));
            break;
        default:
            send_negative(kSidReadDid, kNrcRequestOutOfRange, out_frames);
            return;
    }
    send_positive(resp, out_frames);
}

void UdsServer::handle_read_dtc(const std::vector<uint8_t>& req,
                                std::vector<CANFrame>& out_frames) {
    if (req.size() < 2) {
        send_negative(kSidReadDtc, kNrcIncorrectLength, out_frames);
        return;
    }
    const uint8_t raw = req[1];
    const bool suppress = (raw & kSuppressPosRspBit) != 0;
    const uint8_t sub = static_cast<uint8_t>(raw & 0x7F);

    // Only reportDTCByStatusMask is implemented.
    if (sub != 0x02) {
        send_negative(kSidReadDtc, kNrcSubFunctionNotSupported, out_frames);
        return;
    }
    if (req.size() < 3) {
        send_negative(kSidReadDtc, kNrcIncorrectLength, out_frames);
        return;
    }
    if (suppress) {
        return;
    }
    const uint8_t mask = req[2];

    std::vector<uint8_t> resp = {static_cast<uint8_t>(kSidReadDtc + kPositiveOffset), sub};
    // The availability mask tells the tester which status bits this ECU can report.
    resp.push_back(0xFF);
    for (const auto& d : dtcs_.snapshot_by_status_mask(mask)) {
        resp.push_back(static_cast<uint8_t>((d.code >> 16) & 0xFF));
        resp.push_back(static_cast<uint8_t>((d.code >> 8) & 0xFF));
        resp.push_back(static_cast<uint8_t>(d.code & 0xFF));
        resp.push_back(d.status);
    }
    send_positive(resp, out_frames);
}

void UdsServer::handle_clear_dtc(const std::vector<uint8_t>& req,
                                 std::vector<CANFrame>& out_frames) {
    if (req.size() < 4) {
        send_negative(kSidClearDtc, kNrcIncorrectLength, out_frames);
        return;
    }
    // A real ECU refuses to clear stored codes while the vehicle is in motion so that a
    // fault active right now is not erased and lost. Mirror that by rejecting a clear
    // above walking pace.
    if (plant_.speed_kmh > 3.0) {
        send_negative(kSidClearDtc, kNrcConditionsNotCorrect, out_frames);
        return;
    }
    const uint32_t group = (static_cast<uint32_t>(req[1]) << 16) |
                           (static_cast<uint32_t>(req[2]) << 8) |
                           static_cast<uint32_t>(req[3]);
    // 0xFFFFFF is the all groups wildcard. No other group is stored by this ECU.
    if (group != 0xFFFFFFu) {
        send_negative(kSidClearDtc, kNrcRequestOutOfRange, out_frames);
        return;
    }
    dtcs_.clear_all();
    std::vector<uint8_t> resp = {static_cast<uint8_t>(kSidClearDtc + kPositiveOffset)};
    send_positive(resp, out_frames);
}

void UdsServer::handle_tester_present(const std::vector<uint8_t>& req,
                                      std::vector<CANFrame>& out_frames) {
    if (req.size() < 2) {
        send_negative(kSidTesterPresent, kNrcIncorrectLength, out_frames);
        return;
    }
    const uint8_t raw = req[1];
    const bool suppress = (raw & kSuppressPosRspBit) != 0;
    const uint8_t sub = static_cast<uint8_t>(raw & 0x7F);

    if (sub != 0x00) {
        send_negative(kSidTesterPresent, kNrcSubFunctionNotSupported, out_frames);
        return;
    }
    // With the suppress bit set a tester is only keeping the session alive and wants no
    // reply, which is the common periodic keepalive pattern.
    if (suppress) {
        return;
    }
    std::vector<uint8_t> resp = {static_cast<uint8_t>(kSidTesterPresent + kPositiveOffset),
                                 0x00};
    send_positive(resp, out_frames);
}

}  // namespace autopulse
