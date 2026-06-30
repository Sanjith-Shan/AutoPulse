#pragma once

#include <memory>
#include <vector>

#include "bus.hpp"
#include "ecu.hpp"
#include "plant.hpp"
#include "sbw_ecu.h"

namespace autopulse {

// Physical constants for the simulated vehicle. Loosely modelled on a dual motor
// midsize electric sedan. The numbers are plausible rather than proprietary.
struct VehicleParams {
    double mass_kg = 1850.0;
    double wheel_radius_m = 0.3365;
    double gear_ratio = 9.0;             // motor revolutions per wheel revolution
    double drag_coefficient = 0.23;
    double frontal_area_m2 = 2.22;
    double air_density = 1.225;
    double rolling_resistance = 0.010;
    // Combined output of a dual motor drivetrain. With a 5000 rpm base speed this
    // yields roughly 262 kW in the constant power region, drawing about 690 A from a
    // 380 V pack at full throttle. Every value the plant can produce therefore stays
    // inside the ranges the DBC declares for its signals, and the 900 A over-current
    // trouble code stays where it belongs, above normal operation rather than inside it.
    double peak_torque_nm = 500.0;
    double peak_regen_torque_nm = -200.0;
    double max_motor_rpm = 18000.0;
    double pack_capacity_kwh = 75.0;
    double pack_internal_resistance_ohm = 0.055;
    double cell_count_series = 96;
    double motor_thermal_mass = 42000.0;  // J per degC
    double motor_cooling_coeff = 145.0;   // W per degC above coolant
    double ambient_c = 20.0;
};

// Composes the plant model with the five ECUs that observe it.
class Vehicle {
public:
    Vehicle(CANBus& bus, VehicleParams params = {});
    ~Vehicle();

    // Advances the physics by dt seconds, then lets each ECU publish if due.
    void step(double dt);

    void set_throttle(double t);
    void set_brake(double b);
    void set_steering(double s);
    void set_gear(int g);

    // Fault injection. Used by the charge and highway scenarios and by the UDS
    // demo to make diagnostic trouble codes appear for real reasons.
    void inject_isolation_fault(bool on);
    void set_charging(bool on, double charge_power_kw = 150.0);
    void set_pack_soh(double pct);

    const PlantState& state() const { return state_; }
    PlantState& mutable_state() { return state_; }

private:
    void integrate(double dt);

    // Advances the steer by wire firmware one control step and closes its loop against
    // a rack actuator plant. Runs at the physics rate so the 1 kHz control loop sees a
    // fresh sample every step.
    void step_steering(double dt);

    CANBus& bus_;
    VehicleParams p_;
    PlantState state_;
    std::vector<std::unique_ptr<ECU>> ecus_;

    bool charging_ = false;
    double charge_power_kw_ = 0.0;

    // Steer by wire firmware and the rack actuator plant it drives. The firmware commands
    // a motor voltage and reads back rack position and current, so the simulator has to
    // integrate a small mechanical plant to close that loop.
    sbw_ecu_t sbw_{};
    double rack_pos_mm_ = 0.0;
    double rack_vel_mmps_ = 0.0;
    double rack_current_a_ = 0.0;
    double prev_handwheel_deg_ = 0.0;
};

}  // namespace autopulse
