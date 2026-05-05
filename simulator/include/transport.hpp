#pragma once

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "can_frame.hpp"

namespace autopulse {

// Where the simulator sends its 21 byte wire frames. Stdout pipes them to another
// process, Udp datagrams them to the gateway and takes tester requests back, and
// SocketCan puts them on a real or virtual Linux CAN interface.
enum class OutputMode { Stdout, Udp, SocketCan };

// A sink and source for serialized CAN frames. The simulator writes every frame it
// produces through send() and drains any inbound tester traffic through receive().
class Transport {
public:
    virtual ~Transport() = default;

    virtual void send(const CANFrame&) = 0;

    // Non blocking. Returns frames received since the last call. These are UDS
    // tester requests arriving on the ingress path. The default has no ingress.
    virtual std::vector<CANFrame> receive() { return {}; }

    // udp_host is resolved by name so the simulator can reach a gateway running in
    // another container. It is ignored for the stdout and SocketCAN transports.
    static std::unique_ptr<Transport> create(OutputMode mode, const std::string& iface,
                                             const std::string& udp_host, uint16_t egress_port,
                                             uint16_t ingress_port);
};

}  // namespace autopulse
