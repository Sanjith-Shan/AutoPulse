#pragma once

#include <string>
#include <vector>

#include "bus.hpp"
#include "can_frame.hpp"
#include "plant.hpp"
#include "signal.hpp"

namespace autopulse {

// Base class for a simulated electronic control unit. Each ECU owns a set of CAN
// messages, samples the plant at its own fixed rate, and broadcasts encoded frames.
// Real ECUs behave exactly this way. The BMS does not know what the motor
// controller is doing, it only reads its own sensors and publishes.
class ECU {
public:
    ECU(std::string name, double rate_hz)
        : name_(std::move(name)),
          period_us_(static_cast<uint64_t>(1e6 / rate_hz + 0.5)) {}
    virtual ~ECU() = default;

    // Emits frames if enough simulated time has elapsed since the last emission.
    // Catches up if the caller stepped past several periods at once.
    //
    // Scheduling is done in integer microseconds rather than by accumulating a floating
    // point period. Adding 0.01 a hundred times does not land on 1.0, so a 100 Hz unit
    // would stamp 99999 where a 50 Hz unit stamps 100000 for the same instant. On the
    // wire that reads as time running backward. Counting whole microseconds keeps every
    // emission time an exact multiple of the period and keeps the merged stream ordered.
    void tick(const PlantState& s, CANBus& bus) {
        const uint64_t now_us = static_cast<uint64_t>(s.sim_time_s * 1e6 + 0.5);
        while (next_emit_us_ <= now_us) {
            emit(s, next_emit_us_, bus);
            next_emit_us_ += period_us_;
        }
    }

    const std::string& name() const { return name_; }
    double rate_hz() const { return 1e6 / static_cast<double>(period_us_); }

protected:
    // Build and broadcast this ECU's messages sampled from the plant.
    virtual void emit(const PlantState& s, uint64_t t_us, CANBus& bus) = 0;

    static CANFrame make_frame(uint32_t id, uint64_t t_us) {
        CANFrame f;
        f.id = id;
        f.dlc = 8;
        f.timestamp_us = t_us;
        return f;
    }

    std::string name_;
    uint64_t period_us_;
    uint64_t next_emit_us_ = 0;
};

}  // namespace autopulse
