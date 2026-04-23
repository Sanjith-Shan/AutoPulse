#include "ecus.hpp"
#include "signal.hpp"

namespace autopulse {

// Signal tables copied bit for bit from dbc/autopulse_ev.dbc. All little endian.
// Fields are name, start_bit, bit_length, byte_order, is_signed, factor, offset,
// minimum, maximum, unit.

// 0x500 ThermalStatus.
static const Signal kCoolantTemp{
    "CoolantTemp", 0, 16, ByteOrder::LittleEndian, false, 0.1, -40.0, -40.0, 150.0, "degC"};
static const Signal kRadiatorFanSpeed{
    "RadiatorFanSpeed", 16, 8, ByteOrder::LittleEndian, false, 0.5, 0.0, 0.0, 100.0, "%"};
static const Signal kPumpSpeed{
    "PumpSpeed", 24, 8, ByteOrder::LittleEndian, false, 0.5, 0.0, 0.0, 100.0, "%"};
static const Signal kChillerActive{
    "ChillerActive", 32, 1, ByteOrder::LittleEndian, false, 1.0, 0.0, 0.0, 1.0, ""};
static const Signal kHeaterActive{
    "HeaterActive", 33, 1, ByteOrder::LittleEndian, false, 1.0, 0.0, 0.0, 1.0, ""};

// 0x501 CabinClimate.
static const Signal kCabinTemp{
    "CabinTemp", 0, 16, ByteOrder::LittleEndian, false, 0.1, -40.0, -40.0, 85.0, "degC"};
static const Signal kAmbientTemp{
    "AmbientTemp", 16, 16, ByteOrder::LittleEndian, false, 0.1, -40.0, -40.0, 85.0, "degC"};
static const Signal kHVACMode{
    "HVACMode", 32, 3, ByteOrder::LittleEndian, false, 1.0, 0.0, 0.0, 4.0, ""};
static const Signal kHVACPowerDraw{
    "HVACPowerDraw", 40, 8, ByteOrder::LittleEndian, false, 0.05, 0.0, 0.0, 12.0, "kW"};

void ThermalSystemECU::emit(const PlantState& s, uint64_t t_us, CANBus& bus) {
    CANFrame therm = make_frame(0x500, t_us);
    encode_signal(therm.data, kCoolantTemp, s.coolant_temp_c);
    encode_signal(therm.data, kRadiatorFanSpeed, s.rad_fan_pct);
    encode_signal(therm.data, kPumpSpeed, s.pump_pct);
    encode_signal(therm.data, kChillerActive, s.chiller_active ? 1.0 : 0.0);
    encode_signal(therm.data, kHeaterActive, s.heater_active ? 1.0 : 0.0);
    bus.broadcast(therm);

    CANFrame cabin = make_frame(0x501, t_us);
    encode_signal(cabin.data, kCabinTemp, s.cabin_temp_c);
    encode_signal(cabin.data, kAmbientTemp, s.ambient_temp_c);
    encode_signal(cabin.data, kHVACMode, static_cast<double>(s.hvac_mode));
    encode_signal(cabin.data, kHVACPowerDraw, s.hvac_kw);
    bus.broadcast(cabin);
}

}  // namespace autopulse
