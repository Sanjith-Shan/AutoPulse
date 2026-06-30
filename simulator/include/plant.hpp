#pragma once

namespace autopulse {

enum Gear { kPark = 0, kReverse = 1, kNeutral = 2, kDrive = 3 };
enum MotorState { kMotorOff = 0, kMotorStandby = 1, kMotorDrive = 2, kMotorRegen = 3, kMotorFault = 4 };
enum ChargeState { kChgIdle = 0, kChgDischarging = 1, kChgCharging = 2, kChgBalancing = 3, kChgFault = 4 };
enum HVACMode { kHvacOff = 0, kHvacHeat = 1, kHvacCool = 2, kHvacAuto = 3, kHvacDefrost = 4 };

// The physical state of the vehicle. The Vehicle class integrates this forward in
// time, and each ECU reads the fields it would have sensors for and publishes them
// onto the bus. Keeping one plant model and several observers mirrors how a real
// car works, where the BMS and the motor controller each measure the same pack
// current through different sensors.
struct PlantState {
    double sim_time_s = 0.0;

    // Driver inputs.
    double throttle = 0.0;   // 0 to 1
    double brake = 0.0;      // 0 to 1
    double steering = 0.0;   // -1 to 1
    int gear = kPark;

    // Motor and inverter.
    double motor_rpm = 0.0;
    double motor_torque_nm = 0.0;
    double motor_temp_c = 25.0;
    double inverter_temp_c = 25.0;
    double motor_power_kw = 0.0;
    double motor_current_a = 0.0;
    double motor_dc_voltage_v = 396.0;
    double motor_efficiency_pct = 0.0;
    int motor_state = kMotorOff;
    bool motor_derate = false;

    // High voltage battery.
    double pack_soc_pct = 90.0;
    double pack_voltage_v = 396.0;
    double pack_current_a = 0.0;   // positive discharging, negative charging
    double pack_power_kw = 0.0;
    double cell_v_min = 3.90, cell_v_max = 3.92, cell_v_avg = 3.91, cell_v_delta = 0.02;
    double cell_t_min = 24.0, cell_t_max = 26.0, cell_t_avg = 25.0;
    double coolant_flow_lpm = 8.0;
    int charge_state = kChgIdle;
    bool contactor_closed = false;
    bool isolation_fault = false;
    bool overtemp_fault = false;
    bool overcurrent_fault = false;
    bool balancing_active = false;
    double pack_energy_kwh = 67.5;
    double pack_soh_pct = 98.0;

    // Vehicle dynamics.
    double speed_kmh = 0.0;
    double steering_angle_deg = 0.0;
    double accel_long_mps2 = 0.0;
    double yaw_rate_dps = 0.0;
    double odometer_km = 12345.6;
    double trip_km = 0.0;

    // Brakes.
    double brake_pedal_pct = 0.0;
    double brake_pressure_bar = 0.0;
    double regen_torque_nm = 0.0;   // negative or zero
    bool abs_active = false;
    bool esc_active = false;
    bool brake_light = false;
    double wheel_fl_kmh = 0.0, wheel_fr_kmh = 0.0, wheel_rl_kmh = 0.0, wheel_rr_kmh = 0.0;

    // Thermal.
    double coolant_temp_c = 25.0;
    double rad_fan_pct = 0.0;
    double pump_pct = 20.0;
    bool chiller_active = false;
    bool heater_active = false;
    double cabin_temp_c = 22.0;
    double ambient_temp_c = 20.0;
    int hvac_mode = kHvacOff;
    double hvac_kw = 0.0;

    // Steer by wire. These are produced by the steering control firmware, which runs
    // its own closed loop against a rack actuator model. The SteeringECU publishes them.
    double sbw_rw_angle_cmd_deg = 0.0;
    double sbw_rw_angle_meas_deg = 0.0;
    double sbw_rack_force_n = 0.0;
    double sbw_handwheel_torque_nm = 0.0;
    double sbw_rack_motor_current_a = 0.0;
    double sbw_rack_motor_temp_c = 25.0;
    double sbw_feedback_motor_current_a = 0.0;
    double sbw_rack_position_mm = 0.0;
    double sbw_control_util_pct = 0.0;
    int sbw_state = 0;
    int sbw_fault = 0;
};

}  // namespace autopulse
