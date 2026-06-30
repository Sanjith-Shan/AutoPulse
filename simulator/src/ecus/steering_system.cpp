#include "ecus.hpp"
#include "signal.hpp"

namespace autopulse {

// Signal tables copied bit for bit from dbc/autopulse_ev.dbc. All little endian.
// Fields are name, start_bit, bit_length, byte_order, is_signed, factor, offset,
// minimum, maximum, unit.

// 0x310 SteerByWireStatus.
static const Signal kRoadWheelAngleCmd{
    "RoadWheelAngleCmd", 0, 16, ByteOrder::LittleEndian, true, 0.01, 0.0, -45.0, 45.0, "deg"};
static const Signal kRoadWheelAngleMeas{
    "RoadWheelAngleMeas", 16, 16, ByteOrder::LittleEndian, true, 0.01, 0.0, -45.0, 45.0, "deg"};
static const Signal kRackForce{
    "RackForce", 32, 16, ByteOrder::LittleEndian, true, 1.0, 0.0, -12000.0, 12000.0, "N"};
static const Signal kHandwheelTorque{
    "HandwheelTorque", 48, 12, ByteOrder::LittleEndian, true, 0.02, 0.0, -40.0, 40.0, "Nm"};
static const Signal kSbwState{
    "SbwState", 60, 4, ByteOrder::LittleEndian, false, 1.0, 0.0, 0.0, 15.0, ""};

// 0x311 SteerByWireActuator.
static const Signal kRackMotorCurrent{
    "RackMotorCurrent", 0, 16, ByteOrder::LittleEndian, true, 0.1, 0.0, -200.0, 200.0, "A"};
static const Signal kRackMotorTemp{
    "RackMotorTemp", 16, 8, ByteOrder::LittleEndian, false, 1.0, -40.0, -40.0, 215.0, "degC"};
static const Signal kFeedbackMotorCurrent{
    "FeedbackMotorCurrent", 24, 16, ByteOrder::LittleEndian, true, 0.01, 0.0, -20.0, 20.0, "A"};
static const Signal kSbwFaultCode{
    "SbwFaultCode", 40, 8, ByteOrder::LittleEndian, false, 1.0, 0.0, 0.0, 255.0, ""};
static const Signal kControlLoopUtil{
    "ControlLoopUtil", 48, 8, ByteOrder::LittleEndian, false, 0.5, 0.0, 0.0, 100.0, "%"};
static const Signal kRackPosition{
    "RackPosition", 56, 8, ByteOrder::LittleEndian, true, 1.0, 0.0, -80.0, 80.0, "mm"};

void SteeringECU::emit(const PlantState& s, uint64_t t_us, CANBus& bus) {
    CANFrame status = make_frame(0x310, t_us);
    encode_signal(status.data, kRoadWheelAngleCmd, s.sbw_rw_angle_cmd_deg);
    encode_signal(status.data, kRoadWheelAngleMeas, s.sbw_rw_angle_meas_deg);
    encode_signal(status.data, kRackForce, s.sbw_rack_force_n);
    encode_signal(status.data, kHandwheelTorque, s.sbw_handwheel_torque_nm);
    encode_signal(status.data, kSbwState, static_cast<double>(s.sbw_state));
    bus.broadcast(status);

    CANFrame actuator = make_frame(0x311, t_us);
    encode_signal(actuator.data, kRackMotorCurrent, s.sbw_rack_motor_current_a);
    encode_signal(actuator.data, kRackMotorTemp, s.sbw_rack_motor_temp_c);
    encode_signal(actuator.data, kFeedbackMotorCurrent, s.sbw_feedback_motor_current_a);
    encode_signal(actuator.data, kSbwFaultCode, static_cast<double>(s.sbw_fault));
    encode_signal(actuator.data, kControlLoopUtil, s.sbw_control_util_pct);
    encode_signal(actuator.data, kRackPosition, s.sbw_rack_position_mm);
    bus.broadcast(actuator);
}

}  // namespace autopulse
