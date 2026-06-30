#pragma once

#include "ecu.hpp"

namespace autopulse {

// The five ECUs that observe the shared plant and publish onto the bus. Each one
// samples at the rate a real unit of its kind would use. The motor controller and
// brake system run fast because they close safety loops. The thermal system runs
// slow because coolant temperatures change over seconds not milliseconds.

// Owns 0x100 MotorStatus and 0x101 MotorPower. Runs at 100 Hz.
class MotorControllerECU : public ECU {
public:
    MotorControllerECU() : ECU("MotorController", 100.0) {}

protected:
    void emit(const PlantState& s, uint64_t t_us, CANBus& bus) override;
};

// Owns 0x200 BatteryPackState, 0x201 BatteryCellVoltage, 0x202 BatteryCellTemp,
// and 0x203 BatteryStatus. Runs at 10 Hz.
class BatteryManagementECU : public ECU {
public:
    BatteryManagementECU() : ECU("BatteryManagement", 10.0) {}

protected:
    void emit(const PlantState& s, uint64_t t_us, CANBus& bus) override;
};

// Owns 0x300 VehicleDynamics and 0x301 VehicleState. Runs at 50 Hz.
class VehicleControlECU : public ECU {
public:
    VehicleControlECU() : ECU("VehicleControl", 50.0) {}

protected:
    void emit(const PlantState& s, uint64_t t_us, CANBus& bus) override;
};

// Owns 0x400 BrakeStatus and 0x401 WheelSpeeds. Runs at 100 Hz.
class BrakeSystemECU : public ECU {
public:
    BrakeSystemECU() : ECU("BrakeSystem", 100.0) {}

protected:
    void emit(const PlantState& s, uint64_t t_us, CANBus& bus) override;
};

// Owns 0x500 ThermalStatus and 0x501 CabinClimate. Runs at 5 Hz.
class ThermalSystemECU : public ECU {
public:
    ThermalSystemECU() : ECU("ThermalSystem", 5.0) {}

protected:
    void emit(const PlantState& s, uint64_t t_us, CANBus& bus) override;
};

// Owns 0x310 SteerByWireStatus and 0x311 SteerByWireActuator. Runs at 100 Hz because
// steering closes a safety loop and reports at the same fast rate as the brake system.
// The values it publishes come from the steer by wire control firmware.
class SteeringECU : public ECU {
public:
    SteeringECU() : ECU("SteeringECU", 100.0) {}

protected:
    void emit(const PlantState& s, uint64_t t_us, CANBus& bus) override;
};

}  // namespace autopulse
