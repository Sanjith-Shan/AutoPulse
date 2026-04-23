#include "ecus.hpp"
#include "signal.hpp"

namespace autopulse {

// Signal tables copied bit for bit from dbc/autopulse_ev.dbc. All little endian
// which the DBC writes as @1. Fields are name, start_bit, bit_length, byte_order,
// is_signed, factor, offset, minimum, maximum, unit.

// 0x100 MotorStatus.
static const Signal kMotorRPM{
    "MotorRPM", 0, 16, ByteOrder::LittleEndian, false, 0.5, 0.0, 0.0, 18000.0, "rpm"};
static const Signal kMotorTorque{
    "MotorTorque", 16, 16, ByteOrder::LittleEndian, true, 0.1, 0.0, -500.0, 500.0, "Nm"};
static const Signal kMotorTemp{
    "MotorTemp", 32, 8, ByteOrder::LittleEndian, false, 1.0, -40.0, -40.0, 215.0, "degC"};
static const Signal kInverterTemp{
    "InverterTemp", 40, 8, ByteOrder::LittleEndian, false, 1.0, -40.0, -40.0, 215.0, "degC"};
static const Signal kMotorState{
    "MotorState", 48, 4, ByteOrder::LittleEndian, false, 1.0, 0.0, 0.0, 15.0, ""};
static const Signal kMotorDerateActive{
    "MotorDerateActive", 52, 1, ByteOrder::LittleEndian, false, 1.0, 0.0, 0.0, 1.0, ""};

// 0x101 MotorPower.
static const Signal kMotorPower{
    "MotorPower", 0, 16, ByteOrder::LittleEndian, true, 0.05, 0.0, -300.0, 300.0, "kW"};
static const Signal kMotorCurrent{
    "MotorCurrent", 16, 16, ByteOrder::LittleEndian, true, 0.1, 0.0, -1000.0, 1000.0, "A"};
static const Signal kMotorDCVoltage{
    "MotorDCVoltage", 32, 16, ByteOrder::LittleEndian, false, 0.01, 0.0, 0.0, 450.0, "V"};
static const Signal kMotorEfficiency{
    "MotorEfficiency", 48, 8, ByteOrder::LittleEndian, false, 0.5, 0.0, 0.0, 100.0, "%"};

void MotorControllerECU::emit(const PlantState& s, uint64_t t_us, CANBus& bus) {
    CANFrame status = make_frame(0x100, t_us);
    encode_signal(status.data, kMotorRPM, s.motor_rpm);
    encode_signal(status.data, kMotorTorque, s.motor_torque_nm);
    encode_signal(status.data, kMotorTemp, s.motor_temp_c);
    encode_signal(status.data, kInverterTemp, s.inverter_temp_c);
    encode_signal(status.data, kMotorState, static_cast<double>(s.motor_state));
    encode_signal(status.data, kMotorDerateActive, s.motor_derate ? 1.0 : 0.0);
    bus.broadcast(status);

    CANFrame power = make_frame(0x101, t_us);
    encode_signal(power.data, kMotorPower, s.motor_power_kw);
    encode_signal(power.data, kMotorCurrent, s.motor_current_a);
    encode_signal(power.data, kMotorDCVoltage, s.motor_dc_voltage_v);
    encode_signal(power.data, kMotorEfficiency, s.motor_efficiency_pct);
    bus.broadcast(power);
}

}  // namespace autopulse
