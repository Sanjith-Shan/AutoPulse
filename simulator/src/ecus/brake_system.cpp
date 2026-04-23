#include "ecus.hpp"
#include "signal.hpp"

namespace autopulse {

// Signal tables copied bit for bit from dbc/autopulse_ev.dbc. All little endian.
// Fields are name, start_bit, bit_length, byte_order, is_signed, factor, offset,
// minimum, maximum, unit.

// 0x400 BrakeStatus.
static const Signal kBrakePedalPosition{
    "BrakePedalPosition", 0, 8, ByteOrder::LittleEndian, false, 0.5, 0.0, 0.0, 100.0, "%"};
static const Signal kBrakePressure{
    "BrakePressure", 8, 16, ByteOrder::LittleEndian, false, 0.01, 0.0, 0.0, 250.0, "bar"};
static const Signal kRegenBrakeTorque{
    "RegenBrakeTorque", 24, 16, ByteOrder::LittleEndian, true, 0.1, 0.0, -500.0, 0.0, "Nm"};
static const Signal kABSActive{
    "ABSActive", 40, 1, ByteOrder::LittleEndian, false, 1.0, 0.0, 0.0, 1.0, ""};
static const Signal kESCActive{
    "ESCActive", 41, 1, ByteOrder::LittleEndian, false, 1.0, 0.0, 0.0, 1.0, ""};
static const Signal kBrakeLightOn{
    "BrakeLightOn", 42, 1, ByteOrder::LittleEndian, false, 1.0, 0.0, 0.0, 1.0, ""};

// 0x401 WheelSpeeds.
static const Signal kWheelSpeedFL{
    "WheelSpeedFL", 0, 16, ByteOrder::LittleEndian, false, 0.01, 0.0, 0.0, 300.0, "km/h"};
static const Signal kWheelSpeedFR{
    "WheelSpeedFR", 16, 16, ByteOrder::LittleEndian, false, 0.01, 0.0, 0.0, 300.0, "km/h"};
static const Signal kWheelSpeedRL{
    "WheelSpeedRL", 32, 16, ByteOrder::LittleEndian, false, 0.01, 0.0, 0.0, 300.0, "km/h"};
static const Signal kWheelSpeedRR{
    "WheelSpeedRR", 48, 16, ByteOrder::LittleEndian, false, 0.01, 0.0, 0.0, 300.0, "km/h"};

void BrakeSystemECU::emit(const PlantState& s, uint64_t t_us, CANBus& bus) {
    CANFrame brk = make_frame(0x400, t_us);
    encode_signal(brk.data, kBrakePedalPosition, s.brake_pedal_pct);
    encode_signal(brk.data, kBrakePressure, s.brake_pressure_bar);
    encode_signal(brk.data, kRegenBrakeTorque, s.regen_torque_nm);
    encode_signal(brk.data, kABSActive, s.abs_active ? 1.0 : 0.0);
    encode_signal(brk.data, kESCActive, s.esc_active ? 1.0 : 0.0);
    encode_signal(brk.data, kBrakeLightOn, s.brake_light ? 1.0 : 0.0);
    bus.broadcast(brk);

    CANFrame wheels = make_frame(0x401, t_us);
    encode_signal(wheels.data, kWheelSpeedFL, s.wheel_fl_kmh);
    encode_signal(wheels.data, kWheelSpeedFR, s.wheel_fr_kmh);
    encode_signal(wheels.data, kWheelSpeedRL, s.wheel_rl_kmh);
    encode_signal(wheels.data, kWheelSpeedRR, s.wheel_rr_kmh);
    bus.broadcast(wheels);
}

}  // namespace autopulse
