#include "ecus.hpp"
#include "signal.hpp"

namespace autopulse {

// Signal tables copied bit for bit from dbc/autopulse_ev.dbc. All little endian.
// Fields are name, start_bit, bit_length, byte_order, is_signed, factor, offset,
// minimum, maximum, unit.

// 0x300 VehicleDynamics.
static const Signal kVehicleSpeed{
    "VehicleSpeed", 0, 16, ByteOrder::LittleEndian, false, 0.01, 0.0, 0.0, 300.0, "km/h"};
static const Signal kSteeringAngle{
    "SteeringAngle", 16, 16, ByteOrder::LittleEndian, true, 0.1, 0.0, -720.0, 720.0, "deg"};
static const Signal kLongitudinalAccel{
    "LongitudinalAccel", 32, 16, ByteOrder::LittleEndian, true, 0.001, 0.0, -20.0, 20.0, "m/s^2"};
static const Signal kYawRate{
    "YawRate", 48, 16, ByteOrder::LittleEndian, true, 0.01, 0.0, -200.0, 200.0, "deg/s"};

// 0x301 VehicleState.
static const Signal kGearPosition{
    "GearPosition", 0, 4, ByteOrder::LittleEndian, false, 1.0, 0.0, 0.0, 4.0, ""};
static const Signal kThrottlePosition{
    "ThrottlePosition", 8, 8, ByteOrder::LittleEndian, false, 0.5, 0.0, 0.0, 100.0, "%"};
static const Signal kOdometer{
    "Odometer", 16, 32, ByteOrder::LittleEndian, false, 0.001, 0.0, 0.0, 4294967.0, "km"};
static const Signal kTripDistance{
    "TripDistance", 48, 16, ByteOrder::LittleEndian, false, 0.01, 0.0, 0.0, 655.0, "km"};

void VehicleControlECU::emit(const PlantState& s, uint64_t t_us, CANBus& bus) {
    CANFrame dyn = make_frame(0x300, t_us);
    encode_signal(dyn.data, kVehicleSpeed, s.speed_kmh);
    encode_signal(dyn.data, kSteeringAngle, s.steering_angle_deg);
    encode_signal(dyn.data, kLongitudinalAccel, s.accel_long_mps2);
    encode_signal(dyn.data, kYawRate, s.yaw_rate_dps);
    bus.broadcast(dyn);

    CANFrame vs = make_frame(0x301, t_us);
    encode_signal(vs.data, kGearPosition, static_cast<double>(s.gear));
    encode_signal(vs.data, kThrottlePosition, s.throttle * 100.0);
    encode_signal(vs.data, kOdometer, s.odometer_km);
    encode_signal(vs.data, kTripDistance, s.trip_km);
    bus.broadcast(vs);
}

}  // namespace autopulse
