// GoogleTest suite for the simulator library.
//
// These tests pin the behaviour the Python side and the wire contract depend on.
// They cover the bit codec, the per ECU broadcast identity and rate, the vehicle
// physics responses, the battery and thermal coupling, run to run determinism, and
// the diagnostic trouble code store. Prose in comments avoids em dashes, colons, and
// semicolons by project rule. Code syntax is exempt.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <map>
#include <memory>
#include <set>
#include <vector>

#include "gtest/gtest.h"

#include "bus.hpp"
#include "can_frame.hpp"
#include "dtc.hpp"
#include "ecus.hpp"
#include "plant.hpp"
#include "signal.hpp"
#include "vehicle.hpp"

using namespace autopulse;

namespace {

// Collects the ids a single tick of one ECU broadcasts onto a fresh bus.
std::set<uint32_t> tick_ids(ECU& ecu) {
    CANBus bus;
    std::set<uint32_t> ids;
    bus.register_listener([&](const CANFrame& f) { ids.insert(f.id); });
    PlantState s;  // sim_time_s defaults to zero so one period is due
    ecu.tick(s, bus);
    return ids;
}

// Runs a drive of duration_s seconds at a fixed 1 ms step and counts frames per id.
std::map<uint32_t, int> count_over_drive(double duration_s) {
    CANBus bus;
    std::map<uint32_t, int> counts;
    bus.register_listener([&](const CANFrame& f) { counts[f.id]++; });
    Vehicle v(bus);
    const int steps = static_cast<int>(std::lround(duration_s / 0.001));
    for (int i = 0; i < steps; ++i) v.step(0.001);
    return counts;
}

}  // namespace

// ---- Per ECU broadcast identity ------------------------------------------------

TEST(EcuIdentity, MotorControllerBroadcastsOnlyItsTwoIds) {
    MotorControllerECU ecu;
    EXPECT_EQ(tick_ids(ecu), (std::set<uint32_t>{0x100, 0x101}));
}

TEST(EcuIdentity, BatteryManagementBroadcastsOnlyItsFourIds) {
    BatteryManagementECU ecu;
    EXPECT_EQ(tick_ids(ecu), (std::set<uint32_t>{0x200, 0x201, 0x202, 0x203}));
}

TEST(EcuIdentity, VehicleControlBroadcastsOnlyItsTwoIds) {
    VehicleControlECU ecu;
    EXPECT_EQ(tick_ids(ecu), (std::set<uint32_t>{0x300, 0x301}));
}

TEST(EcuIdentity, BrakeSystemBroadcastsOnlyItsTwoIds) {
    BrakeSystemECU ecu;
    EXPECT_EQ(tick_ids(ecu), (std::set<uint32_t>{0x400, 0x401}));
}

TEST(EcuIdentity, ThermalSystemBroadcastsOnlyItsTwoIds) {
    ThermalSystemECU ecu;
    EXPECT_EQ(tick_ids(ecu), (std::set<uint32_t>{0x500, 0x501}));
}

// ---- Per ECU publish rate ------------------------------------------------------

TEST(EcuRate, EachIdEmitsAtItsConfiguredRateOverOneSecond) {
    const auto counts = count_over_drive(1.0);
    // Expected counts for one second at 1 ms steps, within one frame of the rate.
    const std::map<uint32_t, int> expected = {
        {0x100, 100}, {0x101, 100}, {0x200, 10}, {0x201, 10},
        {0x202, 10},  {0x203, 10},  {0x300, 50}, {0x301, 50},
        {0x400, 100}, {0x401, 100}, {0x500, 5},  {0x501, 5},
    };
    for (const auto& kv : expected) {
        const int observed = counts.count(kv.first) ? counts.at(kv.first) : 0;
        EXPECT_LE(std::abs(observed - kv.second), 1)
            << "id " << std::hex << kv.first << " observed " << std::dec << observed;
    }
}

// ---- Bit codec -----------------------------------------------------------------

TEST(Codec, BigEndianPlacesMsbInFirstByte) {
    Signal sig{"be", 7, 16, ByteOrder::BigEndian, false, 1.0, 0.0, 0.0, 0.0, ""};
    std::array<uint8_t, 8> data{};
    insert_raw(data, sig, 0xABCD);
    EXPECT_EQ(data[0], 0xAB);
    EXPECT_EQ(data[1], 0xCD);
}

TEST(Codec, BigEndianSignalRoundTrips) {
    // Modelled on CellTempMin. Big endian, unsigned, with a minus forty offset.
    Signal sig{"CellTempMin", 7, 16, ByteOrder::BigEndian, false, 0.1, -40.0, -40.0, 100.0, "degC"};
    std::array<uint8_t, 8> data{};
    encode_signal(data, sig, 25.0);
    EXPECT_NEAR(decode_signal(data, sig), 25.0, 0.1);
}

TEST(Codec, SignedSignalRoundTrips) {
    Signal sig{"MotorTorque", 16, 16, ByteOrder::LittleEndian, true, 0.1, 0.0, -500.0, 500.0, "Nm"};
    std::array<uint8_t, 8> data{};
    encode_signal(data, sig, -123.4);
    EXPECT_NEAR(decode_signal(data, sig), -123.4, 0.1);
}

TEST(Codec, OffsetSignalRoundTrips) {
    Signal sig{"MotorTemp", 32, 8, ByteOrder::LittleEndian, false, 1.0, -40.0, -40.0, 215.0, "degC"};
    std::array<uint8_t, 8> data{};
    encode_signal(data, sig, 100.0);
    EXPECT_NEAR(decode_signal(data, sig), 100.0, 1.0);
}

TEST(Codec, EncodeSaturatesRatherThanWrapping) {
    // Unsigned span. MotorRPM tops out at 65535 raw times 0.5 which is 32767.5.
    Signal rpm{"MotorRPM", 0, 16, ByteOrder::LittleEndian, false, 0.5, 0.0, 0.0, 18000.0, "rpm"};
    std::array<uint8_t, 8> data{};
    encode_signal(data, rpm, 99999.0);
    EXPECT_NEAR(decode_signal(data, rpm), 32767.5, 1e-6);
    std::array<uint8_t, 8> under{};
    encode_signal(under, rpm, -5.0);
    EXPECT_NEAR(decode_signal(under, rpm), 0.0, 1e-6);

    // Signed span saturates at both ends too.
    Signal torque{"MotorTorque", 16, 16, ByteOrder::LittleEndian, true, 0.1, 0.0, -500.0, 500.0, "Nm"};
    std::array<uint8_t, 8> hi{};
    encode_signal(hi, torque, 1.0e6);
    EXPECT_NEAR(decode_signal(hi, torque), 3276.7, 1e-3);
    std::array<uint8_t, 8> lo{};
    encode_signal(lo, torque, -1.0e6);
    EXPECT_NEAR(decode_signal(lo, torque), -3276.8, 1e-3);
}

// ---- Vehicle physics -----------------------------------------------------------

TEST(VehicleDynamics, RespondsToThrottleInDrive) {
    CANBus bus;
    Vehicle v(bus);
    v.set_gear(kDrive);
    v.set_throttle(1.0);
    for (int i = 0; i < 2000; ++i) v.step(0.001);
    EXPECT_GT(v.state().speed_kmh, 1.0);
    EXPECT_GT(v.state().motor_rpm, 1.0);
}

TEST(VehicleDynamics, StaysAtRestInPark) {
    CANBus bus;
    Vehicle v(bus);
    v.set_gear(kPark);
    v.set_throttle(1.0);
    for (int i = 0; i < 2000; ++i) v.step(0.001);
    EXPECT_DOUBLE_EQ(v.state().speed_kmh, 0.0);
    EXPECT_DOUBLE_EQ(v.state().motor_rpm, 0.0);
}

TEST(VehicleDynamics, BrakeBringsCarToRestWithoutGoingNegative) {
    CANBus bus;
    Vehicle v(bus);
    v.set_gear(kDrive);
    v.set_throttle(1.0);
    for (int i = 0; i < 5000; ++i) v.step(0.001);
    ASSERT_GT(v.state().speed_kmh, 20.0);

    v.set_throttle(0.0);
    v.set_brake(1.0);
    for (int i = 0; i < 10000; ++i) {
        v.step(0.001);
        EXPECT_GE(v.state().speed_kmh, 0.0);
    }
    EXPECT_LT(v.state().speed_kmh, 0.5);
}

TEST(Battery, SocFallsUnderTractionAndRisesWhileCharging) {
    CANBus bus;
    Vehicle drive(bus);
    const double soc0 = drive.state().pack_soc_pct;
    drive.set_gear(kDrive);
    drive.set_throttle(1.0);
    for (int i = 0; i < 2000; ++i) drive.step(0.001);
    EXPECT_LT(drive.state().pack_soc_pct, soc0);

    CANBus bus2;
    Vehicle park(bus2);
    const double parked0 = park.state().pack_soc_pct;
    park.set_gear(kPark);
    park.set_charging(true, 150.0);
    for (int i = 0; i < 2000; ++i) park.step(0.01);
    EXPECT_GT(park.state().pack_soc_pct, parked0);
}

TEST(Battery, RegenGivesNegativeTorqueAndNegativeCurrentWhileCoasting) {
    CANBus bus;
    Vehicle v(bus);
    v.set_gear(kDrive);
    v.set_throttle(1.0);
    for (int i = 0; i < 5000; ++i) v.step(0.001);
    ASSERT_GT(v.state().speed_kmh, 20.0);

    v.set_throttle(0.0);  // lift off engages regen
    v.step(0.001);
    EXPECT_LT(v.state().motor_torque_nm, 0.0);
    EXPECT_LT(v.state().pack_current_a, 0.0);
}

TEST(Battery, OcvCurveIsMonotonicAndNonLinear) {
    CANBus bus;
    Vehicle v(bus);
    v.set_gear(kPark);
    // A zero length step recomputes the terminal solution without advancing time,
    // so pack voltage reflects the open circuit voltage at the set state of charge.
    auto pack_voltage_at = [&](double soc_pct) {
        v.mutable_state().pack_soc_pct = soc_pct;
        v.step(0.0);
        return v.state().pack_voltage_v;
    };

    double previous = -1.0;
    for (double soc = 0.0; soc <= 100.0; soc += 10.0) {
        const double pv = pack_voltage_at(soc);
        EXPECT_GE(pv, previous - 1e-6) << "not monotonic at soc " << soc;
        previous = pv;
    }

    const double slope_low = pack_voltage_at(20.0) - pack_voltage_at(10.0);
    const double slope_mid = pack_voltage_at(50.0) - pack_voltage_at(40.0);
    // A straight line would make these equal. The lithium curve is steep near empty
    // and flatter through the middle, so the two slopes differ by a wide margin.
    EXPECT_GT(std::abs(slope_low - slope_mid), 2.0);
}

TEST(Thermal, MotorDoesNotHeatWhileParkedAndCharging) {
    CANBus bus;
    Vehicle v(bus);
    v.set_gear(kPark);
    v.set_charging(true, 150.0);
    const double motor_temp0 = v.state().motor_temp_c;
    for (int i = 0; i < 6000; ++i) v.step(0.01);  // sixty seconds of sim time
    EXPECT_NEAR(v.state().motor_temp_c, motor_temp0, 1.0);
}

// ---- Determinism ---------------------------------------------------------------

TEST(Determinism, IdenticalDrivesProduceByteIdenticalFrameStreams) {
    auto run = []() {
        CANBus bus;
        std::vector<uint8_t> stream;
        bus.register_listener([&](const CANFrame& f) {
            uint8_t out[kWireFrameSize];
            serialize(f, out);
            stream.insert(stream.end(), out, out + kWireFrameSize);
        });
        Vehicle v(bus);
        for (int i = 0; i < 3000; ++i) {
            v.set_gear(kDrive);
            v.set_throttle(0.7);
            v.step(0.001);
        }
        return stream;
    };
    const std::vector<uint8_t> a = run();
    const std::vector<uint8_t> b = run();
    EXPECT_EQ(a, b);
    EXPECT_FALSE(a.empty());
}

// ---- Diagnostic trouble code store ---------------------------------------------

TEST(DtcStore, SingleFailingEvaluateDoesNotConfirmButThreeDo) {
    DTCStore store;
    store.set(0x0C1500u, true);
    EXPECT_EQ(store.snapshot_by_status_mask(kConfirmedDTC).size(), 0u);
    store.set(0x0C1500u, true);
    store.set(0x0C1500u, true);
    EXPECT_EQ(store.snapshot_by_status_mask(kConfirmedDTC).size(), 1u);
}

TEST(DtcStore, ClearAllClearsConfirmedCodes) {
    DTCStore store;
    for (int i = 0; i < 3; ++i) store.set(0x0C1500u, true);
    ASSERT_EQ(store.snapshot_by_status_mask(kConfirmedDTC).size(), 1u);
    store.clear_all();
    EXPECT_EQ(store.snapshot_by_status_mask(kConfirmedDTC).size(), 0u);
    EXPECT_EQ(store.count(), 0u);
}

TEST(DtcStore, FormatDtcRendersPowertrainCode) {
    EXPECT_EQ(format_dtc(0x0C1500u), "P0C15");
}
