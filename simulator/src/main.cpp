// AutoPulse CAN bus simulator.
//
// Drives a physical vehicle model, lets five ECUs publish their frames onto a
// virtual CAN bus at their own rates, answers UDS diagnostic requests that arrive
// on the ingress path, and writes every frame out through the selected transport.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <thread>
#include <vector>

#include "bus.hpp"
#include "can_frame.hpp"
#include "dtc.hpp"
#include "transport.hpp"
#include "uds_server.hpp"
#include "vehicle.hpp"

namespace {

using namespace autopulse;

constexpr double kStepSeconds = 0.001;  // 1 kHz physics, well above the 100 Hz fastest ECU

struct Options {
    double duration_s = 90.0;  // zero means run until interrupted
    OutputMode output = OutputMode::Stdout;
    std::string udp_host = "127.0.0.1";
    uint16_t egress_port = 9000;
    uint16_t ingress_port = 9001;
    std::string iface = "vcan0";
    std::string scenario = "drive_cycle";
    double soh_pct = 98.0;
    bool realtime = true;
    bool quiet = false;
};

struct Driver {
    double throttle = 0.0;
    double brake = 0.0;
    double steering = 0.0;
    int gear = kPark;
};

// Memory carried between scenario steps. The highway profile needs to remember which
// half of its accelerate and coast loop it is in, because a rule based purely on the
// current speed would chatter at the switching point.
struct ScenarioState {
    bool accelerating = true;
};

void usage() {
    std::fprintf(stderr,
        "AutoPulse CAN bus simulator\n\n"
        "Usage: can_simulator [options]\n\n"
        "  --duration N        Seconds to simulate. 0 runs until interrupted. Default 90.\n"
        "  --output MODE       stdout, udp, or socketcan. Default stdout.\n"
        "  --udp-host HOST     UDP egress host. Default 127.0.0.1. Overridden by\n"
        "                      AUTOPULSE_UDP_HOST. Set to the gateway service name\n"
        "                      when running under Docker or Kubernetes.\n"
        "  --port N            UDP egress port. Default 9000.\n"
        "  --ingress-port N    UDP port for inbound UDS tester requests. Default 9001.\n"
        "  --iface NAME        SocketCAN interface name. Default vcan0. Linux only.\n"
        "  --scenario NAME     drive_cycle, highway, or charge. Default drive_cycle.\n"
        "  --soh PCT           Pack state of health. Below 70 raises DTC P0A80. Default 98.\n"
        "  --fast              Run as fast as possible instead of pacing to wall clock.\n"
        "  --quiet             Suppress the progress banner on stderr.\n"
        "  --help              Show this message.\n");
}

// A proportional cruise controller. Returning a throttle from a speed error rather
// than replaying a canned throttle trace means the drive cycle stays physically
// consistent if the vehicle parameters change.
double cruise_throttle(double target_kmh, double actual_kmh) {
    return std::clamp(0.05 * (target_kmh - actual_kmh), 0.0, 1.0);
}

// The 90 second drive cycle. It exercises launch, cruise, a full throttle burst, a
// long regenerative coast, and a braked stop.
//
// The burst lasts two seconds. A performance electric drivetrain adds roughly 50 km/h
// in that time, so a longer burst would take the car past 200 km/h and stop looking
// like a drive cycle. The burst is what drives the statistical and rate of change
// anomaly detectors, not a fault. Flooring the accelerator is not a malfunction and it
// deliberately does not set a trouble code.
//
// The isolation fault near the end is injected on purpose so that a real diagnostic
// trouble code exists to read back over UDS in every run.
Driver drive_cycle(double t, const PlantState& s, Vehicle& v, ScenarioState&) {
    Driver d;
    d.steering = (s.speed_kmh > 5.0) ? 0.15 * std::sin(2.0 * 3.14159265358979 * t / 12.0) : 0.0;

    v.inject_isolation_fault(t >= 70.0 && t < 80.0);

    if (t < 2.0) {
        d.gear = kPark;
    } else if (t < 7.0) {
        d.gear = kDrive;
        d.throttle = 0.5 * (t - 2.0) / 5.0;  // gentle ramp in
    } else if (t < 35.0) {
        d.gear = kDrive;
        d.throttle = cruise_throttle(70.0, s.speed_kmh);
    } else if (t < 37.0) {
        d.gear = kDrive;
        d.throttle = 1.0;  // full throttle burst, roughly 690 A of pack current
    } else if (t < 50.0) {
        d.gear = kDrive;  // lift off, regen decelerates the car
    } else if (t < 58.0) {
        d.gear = kDrive;
        d.brake = 0.5;
    } else if (t < 62.0) {
        d.gear = kDrive;
        d.brake = 1.0;
    } else {
        d.gear = kPark;
    }
    return d;
}

// Sustained high load. Repeated full throttle pulls from 110 up to 185 km/h with a
// regenerative coast back down, the way an unrestricted autobahn stint or a track
// session actually loads a drivetrain.
//
// A constant cruise cannot overheat an electric motor and it should not. Holding
// 130 km/h costs only about 21 kW against drag and rolling resistance, which is under
// 2 kW of winding loss and settles roughly 13 degC above coolant. Real cars do this all
// day. Heat soak comes from duty cycle, not from speed. Pulling 260 kW for a third of
// the time dissipates enough to walk the motor and the inverter up to their limits over
// several minutes, which is what latches P0C15 and P0C73 here.
Driver highway(double t, const PlantState& s, Vehicle&, ScenarioState& ss) {
    Driver d;
    d.gear = kDrive;
    d.steering = 0.05 * std::sin(2.0 * 3.14159265358979 * t / 30.0);

    if (ss.accelerating && s.speed_kmh >= 185.0) ss.accelerating = false;
    if (!ss.accelerating && s.speed_kmh <= 110.0) ss.accelerating = true;

    d.throttle = ss.accelerating ? 1.0 : 0.0;  // lifting off engages regen
    return d;
}

// Parked and charging. Pack current goes negative, SOC climbs, and the charge tapers
// above 80 percent the way a real constant current constant voltage profile does.
// The motor is de-energised throughout, so it must stay at ambient.
Driver charge(double t, const PlantState&, Vehicle& v, ScenarioState&) {
    v.set_charging(t >= 3.0, 150.0);
    Driver d;
    d.gear = kPark;
    return d;
}

double scenario_length(const std::string& name) {
    // Highway needs 600 seconds because heat soak is governed by the motor's thermal time
    // constant, which is roughly 290 seconds. The inverter crosses its 110 degC limit near
    // 300 seconds and the motor crosses its 120 degC limit near 600, so a shorter cycle
    // would latch only one of the two thermal trouble codes.
    if (name == "highway") return 600.0;
    if (name == "charge") return 600.0;
    return 90.0;
}

bool parse_args(int argc, char** argv, Options& o) {
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        auto next = [&](const char* what) -> const char* {
            if (i + 1 >= argc) {
                std::fprintf(stderr, "error: %s requires a value\n", what);
                std::exit(2);
            }
            return argv[++i];
        };
        if (a == "--duration") {
            o.duration_s = std::atof(next("--duration"));
        } else if (a == "--output") {
            const std::string m = next("--output");
            if (m == "stdout") o.output = OutputMode::Stdout;
            else if (m == "udp") o.output = OutputMode::Udp;
            else if (m == "socketcan") o.output = OutputMode::SocketCan;
            else { std::fprintf(stderr, "error: unknown output mode %s\n", m.c_str()); return false; }
        } else if (a == "--udp-host") {
            o.udp_host = next("--udp-host");
        } else if (a == "--port") {
            o.egress_port = static_cast<uint16_t>(std::atoi(next("--port")));
        } else if (a == "--ingress-port") {
            o.ingress_port = static_cast<uint16_t>(std::atoi(next("--ingress-port")));
        } else if (a == "--iface") {
            o.iface = next("--iface");
        } else if (a == "--scenario") {
            o.scenario = next("--scenario");
            if (o.scenario != "drive_cycle" && o.scenario != "highway" && o.scenario != "charge") {
                std::fprintf(stderr, "error: unknown scenario %s\n", o.scenario.c_str());
                return false;
            }
        } else if (a == "--soh") {
            o.soh_pct = std::atof(next("--soh"));
        } else if (a == "--fast") {
            o.realtime = false;
        } else if (a == "--quiet") {
            o.quiet = true;
        } else if (a == "--help" || a == "-h") {
            usage();
            std::exit(0);
        } else {
            std::fprintf(stderr, "error: unknown argument %s\n", a.c_str());
            usage();
            return false;
        }
    }
    return true;
}

}  // namespace

int main(int argc, char** argv) {
    Options opt;
    // Container orchestrators inject configuration through the environment. An explicit
    // command line flag still wins because parse_args runs afterwards.
    if (const char* env_host = std::getenv("AUTOPULSE_UDP_HOST")) opt.udp_host = env_host;
    if (!parse_args(argc, argv, opt)) return 2;

    std::unique_ptr<Transport> transport;
    try {
        transport = Transport::create(opt.output, opt.iface, opt.udp_host, opt.egress_port,
                                      opt.ingress_port);
    } catch (const std::exception& e) {
        std::fprintf(stderr, "error: %s\n", e.what());
        return 1;
    }

    CANBus bus;
    Vehicle vehicle(bus);
    DTCStore dtcs;
    UdsServer uds(vehicle.state(), dtcs);

    // Everything the ECUs and the diagnostic server put on the bus leaves through
    // the transport. Nothing else observes the bus.
    bus.register_listener([&](const CANFrame& f) { transport->send(f); });

    vehicle.set_pack_soh(opt.soh_pct);

    if (opt.scenario == "charge") {
        // Starting near empty makes the charge curve and its taper visible.
        vehicle.mutable_state().pack_soc_pct = 20.0;
    }

    const double cycle_len = scenario_length(opt.scenario);
    const bool forever = opt.duration_s <= 0.0;

    if (!opt.quiet) {
        std::fprintf(stderr,
            "AutoPulse simulator\n  scenario %s (%.0f s cycle)\n  output   %s\n"
            "  duration %s\n  pacing   %s\n",
            opt.scenario.c_str(), cycle_len,
            opt.output == OutputMode::Stdout ? "stdout"
                : opt.output == OutputMode::Udp ? "udp" : "socketcan",
            forever ? "until interrupted" : std::to_string(opt.duration_s).c_str(),
            opt.realtime ? "realtime" : "as fast as possible");
    }

    const auto wall_start = std::chrono::steady_clock::now();
    double elapsed = 0.0;
    ScenarioState scenario_state;
    std::vector<CANFrame> out_frames;
    out_frames.reserve(16);

    while (forever || elapsed < opt.duration_s) {
        // The scenario clock wraps so an unbounded run keeps replaying the cycle
        // while the vehicle state carries forward across laps.
        const double t = forever ? std::fmod(elapsed, cycle_len) : elapsed;
        const PlantState& s = vehicle.state();

        Driver d;
        if (opt.scenario == "highway") d = highway(t, s, vehicle, scenario_state);
        else if (opt.scenario == "charge") d = charge(t, s, vehicle, scenario_state);
        else d = drive_cycle(t, s, vehicle, scenario_state);

        vehicle.set_throttle(d.throttle);
        vehicle.set_brake(d.brake);
        vehicle.set_steering(d.steering);
        vehicle.set_gear(d.gear);

        vehicle.step(kStepSeconds);
        dtcs.evaluate(vehicle.state());

        // Service the diagnostic link. Tester requests arrive out of band on the
        // ingress transport and responses go back out on the bus like any other frame.
        const uint64_t now_us = static_cast<uint64_t>(elapsed * 1e6);
        out_frames.clear();
        for (const CANFrame& req : transport->receive()) {
            uds.on_frame(req, out_frames);
        }
        uds.pump(out_frames);
        for (CANFrame& resp : out_frames) {
            resp.timestamp_us = now_us;
            bus.broadcast(resp);
        }

        elapsed += kStepSeconds;

        if (opt.realtime) {
            const auto target = wall_start + std::chrono::duration<double>(elapsed);
            std::this_thread::sleep_until(target);
        }
    }

    if (!opt.quiet) {
        std::fprintf(stderr, "\nsimulation complete\n  frames broadcast %llu\n  odometer %.3f km\n"
                             "  final SOC %.2f %%\n  motor temp %.1f degC\n  inverter temp %.1f degC\n",
                     static_cast<unsigned long long>(bus.frames_sent()),
                     vehicle.state().odometer_km, vehicle.state().pack_soc_pct,
                     vehicle.state().motor_temp_c, vehicle.state().inverter_temp_c);
        const auto confirmed = dtcs.snapshot_by_status_mask(kConfirmedDTC);
        std::fprintf(stderr, "  confirmed DTCs %zu\n", confirmed.size());
        for (const DTC& c : confirmed) {
            std::fprintf(stderr, "    %s  %s\n", format_dtc(c.code).c_str(), c.description);
        }
    }
    return 0;
}
