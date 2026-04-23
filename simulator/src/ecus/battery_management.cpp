#include "ecus.hpp"
#include "signal.hpp"

namespace autopulse {

// Signal tables copied bit for bit from dbc/autopulse_ev.dbc. Fields are name,
// start_bit, bit_length, byte_order, is_signed, factor, offset, minimum, maximum,
// unit.

// 0x200 BatteryPackState. Little endian.
static const Signal kPackSOC{
    "PackSOC", 0, 16, ByteOrder::LittleEndian, false, 0.01, 0.0, 0.0, 100.0, "%"};
static const Signal kPackVoltage{
    "PackVoltage", 16, 16, ByteOrder::LittleEndian, false, 0.01, 0.0, 0.0, 450.0, "V"};
static const Signal kPackCurrent{
    "PackCurrent", 32, 16, ByteOrder::LittleEndian, true, 0.1, 0.0, -1000.0, 1000.0, "A"};
static const Signal kPackPower{
    "PackPower", 48, 16, ByteOrder::LittleEndian, true, 0.05, 0.0, -300.0, 300.0, "kW"};

// 0x201 BatteryCellVoltage. Little endian.
static const Signal kCellVoltageMin{
    "CellVoltageMin", 0, 16, ByteOrder::LittleEndian, false, 0.0001, 0.0, 0.0, 5.0, "V"};
static const Signal kCellVoltageMax{
    "CellVoltageMax", 16, 16, ByteOrder::LittleEndian, false, 0.0001, 0.0, 0.0, 5.0, "V"};
static const Signal kCellVoltageAvg{
    "CellVoltageAvg", 32, 16, ByteOrder::LittleEndian, false, 0.0001, 0.0, 0.0, 5.0, "V"};
static const Signal kCellVoltageDelta{
    "CellVoltageDelta", 48, 16, ByteOrder::LittleEndian, false, 0.0001, 0.0, 0.0, 1.0, "V"};

// 0x202 BatteryCellTemp. Big endian at @0 in the DBC. This message exercises the
// Motorola decode path on the downstream tools so the byte order here must stay
// big endian.
static const Signal kCellTempMin{
    "CellTempMin", 7, 16, ByteOrder::BigEndian, false, 0.1, -40.0, -40.0, 100.0, "degC"};
static const Signal kCellTempMax{
    "CellTempMax", 23, 16, ByteOrder::BigEndian, false, 0.1, -40.0, -40.0, 100.0, "degC"};
static const Signal kCellTempAvg{
    "CellTempAvg", 39, 16, ByteOrder::BigEndian, false, 0.1, -40.0, -40.0, 100.0, "degC"};
static const Signal kCoolantFlowRate{
    "CoolantFlowRate", 55, 8, ByteOrder::BigEndian, false, 0.5, 0.0, 0.0, 100.0, "L/min"};

// 0x203 BatteryStatus. Little endian bit flags in byte 0.
static const Signal kChargeState{
    "ChargeState", 0, 3, ByteOrder::LittleEndian, false, 1.0, 0.0, 0.0, 7.0, ""};
static const Signal kContactorClosed{
    "ContactorClosed", 3, 1, ByteOrder::LittleEndian, false, 1.0, 0.0, 0.0, 1.0, ""};
static const Signal kIsolationFault{
    "IsolationFault", 4, 1, ByteOrder::LittleEndian, false, 1.0, 0.0, 0.0, 1.0, ""};
static const Signal kOverTempFault{
    "OverTempFault", 5, 1, ByteOrder::LittleEndian, false, 1.0, 0.0, 0.0, 1.0, ""};
static const Signal kOverCurrentFault{
    "OverCurrentFault", 6, 1, ByteOrder::LittleEndian, false, 1.0, 0.0, 0.0, 1.0, ""};
static const Signal kBalancingActive{
    "BalancingActive", 7, 1, ByteOrder::LittleEndian, false, 1.0, 0.0, 0.0, 1.0, ""};
static const Signal kPackEnergyRemaining{
    "PackEnergyRemaining", 8, 16, ByteOrder::LittleEndian, false, 0.01, 0.0, 0.0, 100.0, "kWh"};
static const Signal kPackHealthSOH{
    "PackHealthSOH", 24, 8, ByteOrder::LittleEndian, false, 0.5, 0.0, 0.0, 100.0, "%"};

void BatteryManagementECU::emit(const PlantState& s, uint64_t t_us, CANBus& bus) {
    CANFrame pack = make_frame(0x200, t_us);
    encode_signal(pack.data, kPackSOC, s.pack_soc_pct);
    encode_signal(pack.data, kPackVoltage, s.pack_voltage_v);
    encode_signal(pack.data, kPackCurrent, s.pack_current_a);
    encode_signal(pack.data, kPackPower, s.pack_power_kw);
    bus.broadcast(pack);

    CANFrame cellv = make_frame(0x201, t_us);
    encode_signal(cellv.data, kCellVoltageMin, s.cell_v_min);
    encode_signal(cellv.data, kCellVoltageMax, s.cell_v_max);
    encode_signal(cellv.data, kCellVoltageAvg, s.cell_v_avg);
    encode_signal(cellv.data, kCellVoltageDelta, s.cell_v_delta);
    bus.broadcast(cellv);

    CANFrame cellt = make_frame(0x202, t_us);
    encode_signal(cellt.data, kCellTempMin, s.cell_t_min);
    encode_signal(cellt.data, kCellTempMax, s.cell_t_max);
    encode_signal(cellt.data, kCellTempAvg, s.cell_t_avg);
    encode_signal(cellt.data, kCoolantFlowRate, s.coolant_flow_lpm);
    bus.broadcast(cellt);

    CANFrame status = make_frame(0x203, t_us);
    encode_signal(status.data, kChargeState, static_cast<double>(s.charge_state));
    encode_signal(status.data, kContactorClosed, s.contactor_closed ? 1.0 : 0.0);
    encode_signal(status.data, kIsolationFault, s.isolation_fault ? 1.0 : 0.0);
    encode_signal(status.data, kOverTempFault, s.overtemp_fault ? 1.0 : 0.0);
    encode_signal(status.data, kOverCurrentFault, s.overcurrent_fault ? 1.0 : 0.0);
    encode_signal(status.data, kBalancingActive, s.balancing_active ? 1.0 : 0.0);
    encode_signal(status.data, kPackEnergyRemaining, s.pack_energy_kwh);
    encode_signal(status.data, kPackHealthSOH, s.pack_soh_pct);
    bus.broadcast(status);
}

}  // namespace autopulse
