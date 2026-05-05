#include "transport.hpp"

#include <arpa/inet.h>
#include <netdb.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>
#include <stdexcept>
#include <string>

#include "can_frame.hpp"

namespace autopulse {
namespace {

// Writes the whole buffer to a file descriptor, looping until every byte is gone.
// A single ::write can accept fewer bytes than asked when the pipe buffer fills, so
// a naive one shot write would silently truncate frames on a slow reader.
void write_all(int fd, const uint8_t* buf, size_t len) {
    size_t off = 0;
    while (off < len) {
        ssize_t n = ::write(fd, buf + off, len - off);
        if (n < 0) {
            if (errno == EINTR) continue;
            // A broken pipe or closed reader is fatal for a stream sink. Give up on
            // this frame rather than spin forever.
            return;
        }
        off += static_cast<size_t>(n);
    }
}

// Writes serialized frames as raw 21 byte records to standard output. This is the
// default transport when the simulator is piped straight into another tool.
class StdoutTransport : public Transport {
public:
    void send(const CANFrame& f) override {
        uint8_t buf[kWireFrameSize];
        serialize(f, buf);
        write_all(1, buf, kWireFrameSize);
    }
};

// Sends 21 byte datagrams to an egress host and port and drains inbound tester
// frames from a non blocking ingress port. The gateway listens on egress. The UDS
// tester replies on ingress.
class UdpTransport : public Transport {
public:
    UdpTransport(const std::string& host, uint16_t egress_port, uint16_t ingress_port) {
        tx_fd_ = ::socket(AF_INET, SOCK_DGRAM, 0);
        if (tx_fd_ < 0) throw std::runtime_error("UDP egress socket failed");

        // The destination is resolved by name rather than assumed to be loopback. Under
        // Docker or Kubernetes the gateway is a service hostname on another container,
        // so hardcoding 127.0.0.1 would silently send every frame nowhere.
        std::memset(&egress_addr_, 0, sizeof(egress_addr_));
        egress_addr_.sin_family = AF_INET;
        egress_addr_.sin_port = htons(egress_port);

        addrinfo hints{};
        hints.ai_family = AF_INET;
        hints.ai_socktype = SOCK_DGRAM;
        addrinfo* res = nullptr;
        const int rc = ::getaddrinfo(host.c_str(), nullptr, &hints, &res);
        if (rc != 0 || res == nullptr) {
            ::close(tx_fd_);
            throw std::runtime_error("cannot resolve UDP egress host " + host + ". " +
                                     gai_strerror(rc));
        }
        egress_addr_.sin_addr = reinterpret_cast<sockaddr_in*>(res->ai_addr)->sin_addr;
        ::freeaddrinfo(res);

        rx_fd_ = ::socket(AF_INET, SOCK_DGRAM, 0);
        if (rx_fd_ < 0) {
            ::close(tx_fd_);
            throw std::runtime_error("UDP ingress socket failed");
        }
        sockaddr_in in_addr{};
        in_addr.sin_family = AF_INET;
        in_addr.sin_port = htons(ingress_port);
        // Bound to every interface so a tester running in another container can reach the
        // diagnostic ingress. Loopback only would confine UDS to a single host.
        in_addr.sin_addr.s_addr = htonl(INADDR_ANY);
        if (::bind(rx_fd_, reinterpret_cast<sockaddr*>(&in_addr), sizeof(in_addr)) < 0) {
            ::close(tx_fd_);
            ::close(rx_fd_);
            throw std::runtime_error("UDP ingress bind failed");
        }
        // Non blocking so receive() can be polled every simulation tick without ever
        // stalling the hot path when no tester traffic is waiting.
        int flags = ::fcntl(rx_fd_, F_GETFL, 0);
        ::fcntl(rx_fd_, F_SETFL, flags | O_NONBLOCK);
    }

    ~UdpTransport() override {
        if (tx_fd_ >= 0) ::close(tx_fd_);
        if (rx_fd_ >= 0) ::close(rx_fd_);
    }

    void send(const CANFrame& f) override {
        uint8_t buf[kWireFrameSize];
        serialize(f, buf);
        ::sendto(tx_fd_, buf, kWireFrameSize, 0,
                 reinterpret_cast<sockaddr*>(&egress_addr_), sizeof(egress_addr_));
    }

    std::vector<CANFrame> receive() override {
        std::vector<CANFrame> frames;
        uint8_t buf[kWireFrameSize * 64];
        for (;;) {
            ssize_t n = ::recvfrom(rx_fd_, buf, sizeof(buf), 0, nullptr, nullptr);
            if (n <= 0) {
                // EAGAIN or EWOULDBLOCK means the socket is drained for now.
                break;
            }
            // A datagram length is always a multiple of the wire frame size. Ignore
            // any trailing partial record from a malformed sender.
            size_t count = static_cast<size_t>(n) / kWireFrameSize;
            for (size_t i = 0; i < count; ++i) {
                frames.push_back(deserialize(buf + i * kWireFrameSize));
            }
        }
        return frames;
    }

private:
    int tx_fd_ = -1;
    int rx_fd_ = -1;
    sockaddr_in egress_addr_{};
};

}  // namespace
}  // namespace autopulse

// SocketCAN lives only on Linux. Everything Linux specific is compiled out on macOS
// and other platforms so the simulator still builds there. The stub throws at
// construction time with instructions for bringing up a virtual interface.
#ifdef __linux__

#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <sys/ioctl.h>

namespace autopulse {
namespace {

// Puts frames on a real or virtual CAN interface and reads inbound frames non
// blocking. SocketCAN frames carry no timestamp so received frames leave
// timestamp_us at zero.
class SocketCanTransport : public Transport {
public:
    explicit SocketCanTransport(const std::string& iface) {
        fd_ = ::socket(PF_CAN, SOCK_RAW, CAN_RAW);
        if (fd_ < 0) throw std::runtime_error("SocketCAN socket failed");

        ifreq ifr{};
        std::strncpy(ifr.ifr_name, iface.c_str(), IFNAMSIZ - 1);
        if (::ioctl(fd_, SIOCGIFINDEX, &ifr) < 0) {
            ::close(fd_);
            throw std::runtime_error("SocketCAN interface not found. " + iface);
        }

        sockaddr_can addr{};
        addr.can_family = AF_CAN;
        addr.can_ifindex = ifr.ifr_ifindex;
        if (::bind(fd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0) {
            ::close(fd_);
            throw std::runtime_error("SocketCAN bind failed");
        }
        int flags = ::fcntl(fd_, F_GETFL, 0);
        ::fcntl(fd_, F_SETFL, flags | O_NONBLOCK);
    }

    ~SocketCanTransport() override {
        if (fd_ >= 0) ::close(fd_);
    }

    void send(const CANFrame& f) override {
        can_frame frame{};
        frame.can_id = f.id;
        // Extended IDs need the EFF flag set so the controller uses 29 bit format.
        if (f.extended()) frame.can_id |= CAN_EFF_FLAG;
        frame.can_dlc = f.dlc;
        std::memcpy(frame.data, f.data.data(), 8);
        ::write(fd_, &frame, sizeof(frame));
    }

    std::vector<CANFrame> receive() override {
        std::vector<CANFrame> frames;
        can_frame frame{};
        for (;;) {
            ssize_t n = ::read(fd_, &frame, sizeof(frame));
            if (n < static_cast<ssize_t>(sizeof(frame))) break;
            CANFrame f;
            f.id = frame.can_id & CAN_EFF_MASK;
            f.dlc = frame.can_dlc;
            std::memcpy(f.data.data(), frame.data, 8);
            f.timestamp_us = 0;
            frames.push_back(f);
        }
        return frames;
    }

private:
    int fd_ = -1;
};

}  // namespace
}  // namespace autopulse

#endif  // __linux__

namespace autopulse {

std::unique_ptr<Transport> Transport::create(OutputMode mode, const std::string& iface,
                                             const std::string& udp_host, uint16_t egress_port,
                                             uint16_t ingress_port) {
    switch (mode) {
        case OutputMode::Stdout:
            return std::make_unique<StdoutTransport>();
        case OutputMode::Udp:
            return std::make_unique<UdpTransport>(udp_host, egress_port, ingress_port);
        case OutputMode::SocketCan:
#ifdef __linux__
            return std::make_unique<SocketCanTransport>(iface);
#else
            (void)iface;
            throw std::runtime_error(
                "SocketCAN is only available on Linux. Bring up a virtual interface "
                "with: sudo ip link add dev vcan0 type vcan && sudo ip link set up "
                "vcan0");
#endif
    }
    throw std::runtime_error("Unknown output mode");
}

}  // namespace autopulse
