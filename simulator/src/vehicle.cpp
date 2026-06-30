#include "vehicle.hpp"

#include <algorithm>
#include <cmath>

#include "ecus.hpp"

namespace autopulse {
namespace {

// Standard gravity used for the rolling resistance term. Units m per s squared.
constexpr double kG = 9.81;

// Pi as a literal so the model does not depend on the POSIX M_PI extension, which a
// strict pedantic build is entitled to withhold.
constexpr double kPi = 3.14159265358979323846;

// Open circuit voltage of one cell as a function of state of charge, interpolated
// over measured breakpoints. The curve is deliberately non linear. Lithium cells
// hold a nearly flat voltage across the middle of their range and turn sharply at
// the empty and full knees. A straight line would read SOC badly at both ends where
// the steep slope is exactly what makes the remaining charge observable.
double ocv_from_soc(double soc_frac) {
    static const double soc_pts[] = {0.0, 0.05, 0.10, 0.20, 0.30, 0.40, 0.50,
                                     0.60, 0.70, 0.80, 0.90, 1.0};
    static const double ocv_pts[] = {3.20, 3.45, 3.55, 3.65, 3.70, 3.73, 3.77,
                                     3.83, 3.90, 3.98, 4.06, 4.18};
    const int n = 12;
    const double x = std::clamp(soc_frac, 0.0, 1.0);
    for (int i = 0; i < n - 1; ++i) {
        if (x <= soc_pts[i + 1]) {
            const double span = soc_pts[i + 1] - soc_pts[i];
            const double t = (x - soc_pts[i]) / span;
            return ocv_pts[i] + t * (ocv_pts[i + 1] - ocv_pts[i]);
        }
    }
    return ocv_pts[n - 1];
}

}  // namespace

Vehicle::Vehicle(CANBus& bus, VehicleParams params) : bus_(bus), p_(params) {
    // The plant is observed by five ECUs, each sampling the fields it would have
    // sensors for and publishing at its own rate.
    ecus_.push_back(std::make_unique<MotorControllerECU>());
    ecus_.push_back(std::make_unique<BatteryManagementECU>());
    ecus_.push_back(std::make_unique<VehicleControlECU>());
    ecus_.push_back(std::make_unique<BrakeSystemECU>());
    ecus_.push_back(std::make_unique<ThermalSystemECU>());
    ecus_.push_back(std::make_unique<SteeringECU>());

    sbw_ecu_init(&sbw_);
}

Vehicle::~Vehicle() = default;

void Vehicle::set_throttle(double t) { state_.throttle = std::clamp(t, 0.0, 1.0); }
void Vehicle::set_brake(double b) { state_.brake = std::clamp(b, 0.0, 1.0); }
void Vehicle::set_steering(double s) { state_.steering = std::clamp(s, -1.0, 1.0); }
void Vehicle::set_gear(int g) { state_.gear = g; }

void Vehicle::inject_isolation_fault(bool on) { state_.isolation_fault = on; }

void Vehicle::set_charging(bool on, double charge_power_kw) {
    charging_ = on;
    charge_power_kw_ = charge_power_kw;
}

void Vehicle::set_pack_soh(double pct) { state_.pack_soh_pct = std::clamp(pct, 0.0, 100.0); }

void Vehicle::step(double dt) {
    integrate(dt);
    step_steering(dt);
    state_.sim_time_s += dt;
    for (auto& e : ecus_) e->tick(state_, bus_);
}

void Vehicle::step_steering(double dt) {
    // The driver turns the hand wheel. The steering column angle is the command the
    // steer by wire ECU tracks with the rack. The plant carries steering as a normalised
    // input, so the same 180 degree full lock mapping the yaw model uses applies here.
    const double handwheel_deg = state_.steering_angle_deg;
    const double handwheel_rate_dps = (handwheel_deg - prev_handwheel_deg_) / dt;
    prev_handwheel_deg_ = handwheel_deg;

    sbw_sensors_t in{};
    in.handwheel_angle_deg = static_cast<float>(handwheel_deg);
    in.handwheel_rate_dps = static_cast<float>(handwheel_rate_dps);
    in.vehicle_speed_kmh = static_cast<float>(state_.speed_kmh);
    in.measured_rack_pos_mm = static_cast<float>(rack_pos_mm_);
    in.measured_rack_current_a = static_cast<float>(rack_current_a_);
    // Lateral acceleration approximated from speed and yaw rate. It feeds the road feel
    // term in the hand wheel torque so the wheel loads up in a corner.
    const double speed_mps = state_.speed_kmh / 3.6;
    const double yaw_rate_rps = state_.yaw_rate_dps * kPi / 180.0;
    in.lateral_accel_mps2 = static_cast<float>(speed_mps * yaw_rate_rps);

    sbw_commands_t cmd{};
    sbw_telemetry_t tlm{};
    sbw_ecu_step(&sbw_, &in, static_cast<float>(dt * 1e6), &cmd, &tlm);

    // Close the loop against a rack actuator plant. The motor voltage drives a current
    // through the winding, the current makes a force, and that force accelerates the rack
    // against inertia, damping, and a self centering load from the tie rods and caster.
    // These constants mirror the plant the firmware was tuned against so the controller
    // behaves in the vehicle the same way it does on the bench.
    constexpr double kMotorResistance = 0.5;   // ohm, winding resistance
    constexpr double kBackEmfPerMmps = 0.02;   // V per mm per second
    constexpr double kForcePerAmp = 60.0;      // N per A at the rack
    constexpr double kRackMass = 6.0;          // effective inertia, N per mm per s squared
    constexpr double kRackDamping = 30.0;      // N per mm per second
    constexpr double kRackCentering = 5.0;     // N per mm of self centering
    const double back_emf = kBackEmfPerMmps * rack_vel_mmps_;
    rack_current_a_ = (cmd.rack_motor_voltage_v - back_emf) / kMotorResistance;
    const double motor_force = kForcePerAmp * rack_current_a_;
    const double rack_accel =
        (motor_force - kRackDamping * rack_vel_mmps_ - kRackCentering * rack_pos_mm_) / kRackMass;
    rack_vel_mmps_ += rack_accel * dt;
    rack_pos_mm_ += rack_vel_mmps_ * dt;
    if (rack_pos_mm_ > 80.0) {
        rack_pos_mm_ = 80.0;
        rack_vel_mmps_ = 0.0;
    } else if (rack_pos_mm_ < -80.0) {
        rack_pos_mm_ = -80.0;
        rack_vel_mmps_ = 0.0;
    }

    // Publish the firmware telemetry into the plant so the SteeringECU can encode it.
    state_.sbw_rw_angle_cmd_deg = tlm.road_wheel_angle_cmd_deg;
    state_.sbw_rw_angle_meas_deg = tlm.road_wheel_angle_meas_deg;
    state_.sbw_rack_force_n = tlm.rack_force_n;
    state_.sbw_handwheel_torque_nm = tlm.handwheel_torque_nm;
    state_.sbw_rack_motor_current_a = tlm.rack_motor_current_a;
    state_.sbw_rack_motor_temp_c = tlm.rack_motor_temp_c;
    state_.sbw_feedback_motor_current_a = tlm.feedback_motor_current_a;
    state_.sbw_rack_position_mm = tlm.rack_position_mm;
    state_.sbw_control_util_pct = tlm.control_loop_util_pct;
    state_.sbw_state = tlm.state;
    state_.sbw_fault = tlm.fault_code;
}

void Vehicle::integrate(double dt) {
    const double eta = 0.92;  // nominal combined motor and inverter efficiency

    // Current speed in metres per second. Explicit Euler uses the speed at the start
    // of the step for the resistance terms.
    const double v = state_.speed_kmh / 3.6;

    // ---- Climate. Computed first because the HVAC load feeds the electrical model.
    state_.ambient_temp_c = p_.ambient_c;
    const double cabin_err = std::fabs(state_.cabin_temp_c - 22.0);  // degC from setpoint
    if (cabin_err > 1.5) {
        state_.hvac_mode = kHvacAuto;
        state_.hvac_kw = std::min(6.0, 0.3 + 0.4 * cabin_err);  // kW, capped at 6
    } else {
        state_.hvac_mode = kHvacOff;
        state_.hvac_kw = 0.0;
    }
    state_.heater_active = (state_.hvac_mode != kHvacOff) && (state_.cabin_temp_c < 22.0);
    // Cabin relaxes toward the 22 C setpoint when HVAC runs and toward ambient when it
    // is off. First order pull with a sixty second time constant.
    const double cabin_target = (state_.hvac_mode != kHvacOff) ? 22.0 : state_.ambient_temp_c;
    const double cabin_tau_s = 60.0;
    state_.cabin_temp_c += (cabin_target - state_.cabin_temp_c) * (dt / cabin_tau_s);

    // ---- Motor torque command.
    double drive_torque = 0.0;  // Nm
    const double base_rpm = 5000.0;  // rpm where constant torque ends and constant power begins
    if (state_.gear == kDrive) {
        const double demanded = state_.throttle * p_.peak_torque_nm;
        double available = p_.peak_torque_nm;
        if (state_.motor_rpm > base_rpm) {
            // Above base speed the motor holds roughly constant power, so the torque it
            // can make falls in proportion to base over actual speed.
            available = p_.peak_torque_nm * (base_rpm / state_.motor_rpm);
        }
        drive_torque = std::min(demanded, available);
        if (state_.motor_derate) {
            // A thermal derate cuts drive torque to protect the motor and inverter.
            drive_torque *= 0.6;
        }
        drive_torque = std::clamp(drive_torque, 0.0, p_.peak_torque_nm);
    }

    // ---- Regenerative braking.
    double regen_torque = 0.0;  // Nm, negative
    // Regen is blocked above 98 percent SOC because a full pack cannot absorb charge.
    // Regen is blocked below 0 degC cell temperature because a cold lithium pack cannot
    // accept charge current without plating lithium on the anode.
    const bool regen_allowed = state_.pack_soc_pct <= 98.0 && state_.cell_t_min >= 0.0;
    if (regen_allowed && state_.gear == kDrive) {
        const double lift = (state_.throttle < 0.05) ? (1.0 - state_.throttle) : 0.0;
        const double demand = std::clamp(0.5 * lift + 0.5 * state_.brake, 0.0, 1.0);
        // Taper regen to zero below 5 km/h. At a crawl the motor makes little braking
        // torque and fading it out prevents a lurch as the car settles to a stop.
        const double taper = std::clamp((state_.speed_kmh - 5.0) / 5.0, 0.0, 1.0);
        regen_torque = demand * p_.peak_regen_torque_nm * taper;
    }
    state_.regen_torque_nm = regen_torque;

    // ---- Total motor torque and the tractive force at the contact patch.
    state_.motor_torque_nm = drive_torque + regen_torque;
    double wheel_force = state_.motor_torque_nm * p_.gear_ratio / p_.wheel_radius_m;  // N
    if (state_.gear == kPark || state_.gear == kNeutral) {
        wheel_force = 0.0;  // no drive coupling to the wheels in Park or Neutral
    }

    // ---- Resistances.
    const double aero = 0.5 * p_.air_density * p_.drag_coefficient * p_.frontal_area_m2 * v * v;  // N
    double rolling = p_.rolling_resistance * p_.mass_kg * kG;  // N
    if (v < 0.1) {
        // Fade rolling resistance out near standstill so the integrator lets the car
        // reach a true stop instead of chattering around zero speed.
        rolling *= v / 0.1;
    }
    const double friction_brake = state_.brake * 12000.0;  // N, full pedal is a hard stop for this mass

    // ---- Longitudinal acceleration and speed.
    double accel = (wheel_force - aero - rolling - friction_brake) / p_.mass_kg;  // m/s^2
    double v_new = v + accel * dt;
    if (v_new < 0.0) {
        v_new = 0.0;
        if (dt > 0.0) accel = (v_new - v) / dt;  // realized deceleration after clamping at rest
    }
    state_.accel_long_mps2 = accel;
    state_.speed_kmh = v_new * 3.6;

    // ---- Motor speed derived from road speed through the fixed gear ratio.
    double rpm = (v_new / (2.0 * kPi * p_.wheel_radius_m)) * 60.0 * p_.gear_ratio;
    rpm = std::clamp(rpm, 0.0, p_.max_motor_rpm);
    state_.motor_rpm = rpm;

    // ---- Electrical power at the pack terminals.
    const double omega = rpm * 2.0 * kPi / 60.0;  // rad/s
    double mech_power_w = state_.motor_torque_nm * omega;
    double traction_elec_w;
    if (mech_power_w > 0.0) {
        traction_elec_w = mech_power_w / eta;  // drawing traction power costs the inverse of efficiency
    } else if (mech_power_w < 0.0) {
        traction_elec_w = mech_power_w * eta;  // regen recovers only efficiency times the shaft power
    } else {
        traction_elec_w = 0.0;
    }

    // What the motor and inverter dissipate is the gap between the electrical power at
    // their terminals and the mechanical power at the shaft. It must be derived from the
    // traction path alone. Cabin conditioning, low voltage accessories, and charging all
    // move energy through the pack without passing through the motor windings, so folding
    // them in here would heat a motor that is not even turning.
    double motor_loss_w = std::fabs(traction_elec_w - mech_power_w);

    double elec_power_w = traction_elec_w;
    elec_power_w += state_.hvac_kw * 1000.0;  // cabin conditioning load in W
    elec_power_w += 250.0;                    // constant low voltage accessory load in W
    const bool moving = v_new > 0.01;         // m/s
    state_.motor_power_kw = mech_power_w / 1000.0;
    state_.motor_efficiency_pct = moving ? eta * 100.0 : 0.0;

    // Charging replaces the traction electrical model. It only applies in Park because
    // the contactors to a charger are interlocked against motion.
    if (charging_ && state_.gear == kPark) {
        state_.motor_torque_nm = 0.0;
        state_.motor_rpm = 0.0;
        rpm = 0.0;
        mech_power_w = 0.0;
        state_.motor_power_kw = 0.0;
        state_.motor_efficiency_pct = 0.0;
        state_.speed_kmh = 0.0;
        v_new = 0.0;
        state_.accel_long_mps2 = 0.0;
        // The motor is stationary and de-energised while charging, so it dissipates
        // nothing. Charge energy heats the pack through its internal resistance, which
        // the I squared R term below already accounts for.
        motor_loss_w = 0.0;
        double cp = charge_power_kw_;  // kW
        if (state_.pack_soc_pct > 80.0) {
            // Above 80 percent the pack enters a constant voltage phase and accepts less
            // current, so charge power tapers toward the end of the fill.
            cp *= std::max(0.2, 1.0 - (state_.pack_soc_pct - 80.0) / 25.0);
        }
        elec_power_w = -cp * 1000.0;  // negative power flows into the pack
        elec_power_w += state_.hvac_kw * 1000.0 + 250.0;  // accessories still draw during a charge
    }

    // ---- Battery terminal solution. Power equals terminal voltage times current and
    // terminal voltage is OCV minus the internal resistance drop, which is a quadratic
    // in current. Take the physical root nearest zero.
    const double ocv_pack = ocv_from_soc(state_.pack_soc_pct / 100.0) * p_.cell_count_series;  // V
    const double R = p_.pack_internal_resistance_ohm;  // ohm
    double current;  // A, positive discharging
    const double disc = ocv_pack * ocv_pack - 4.0 * R * elec_power_w;
    if (disc < 0.0) {
        // The demanded power is beyond the matched load limit OCV^2/(4R). Clamp to the
        // maximum deliverable current rather than root a negative discriminant.
        current = ocv_pack / (2.0 * R);
    } else {
        current = (ocv_pack - std::sqrt(disc)) / (2.0 * R);
    }
    state_.pack_current_a = current;
    state_.pack_voltage_v = ocv_pack - current * R;
    state_.pack_power_kw = state_.pack_voltage_v * current / 1000.0;

    // Coulomb count the state of charge. Capacity in amp hours comes from the energy
    // rating divided by a nominal mid SOC pack voltage.
    const double nominal_pack_voltage = 3.75 * 96.0;  // V
    const double pack_capacity_ah = p_.pack_capacity_kwh * 1000.0 / nominal_pack_voltage;
    const double dsoc_frac = (current * dt / 3600.0) / pack_capacity_ah;  // fraction of full charge
    state_.pack_soc_pct -= dsoc_frac * 100.0;
    state_.pack_soc_pct = std::clamp(state_.pack_soc_pct, 0.0, 100.0);
    state_.pack_energy_kwh =
        p_.pack_capacity_kwh * (state_.pack_soc_pct / 100.0) * (state_.pack_soh_pct / 100.0);
    state_.motor_dc_voltage_v = state_.pack_voltage_v;
    state_.motor_current_a = current;

    // ---- Cell voltage summary. The spread grows with current and a small baseline
    // imbalance, capped so a fault does not run away.
    state_.cell_v_avg = state_.pack_voltage_v / p_.cell_count_series;
    const double v_delta = std::min(0.25, 0.004 + 0.00002 * std::fabs(current));  // V
    state_.cell_v_delta = v_delta;
    state_.cell_v_min = state_.cell_v_avg - v_delta / 2.0;
    state_.cell_v_max = state_.cell_v_avg + v_delta / 2.0;

    // ---- Thermal model. Motor loss is the fraction of electrical power not turned
    // into shaft work. Each mass sinks its heat toward the coolant.
    const double motor_heat_w = motor_loss_w;
    const double motor_cool_w = p_.motor_cooling_coeff * (state_.motor_temp_c - state_.coolant_temp_c);
    state_.motor_temp_c += (motor_heat_w - motor_cool_w) / p_.motor_thermal_mass * dt;

    // The inverter sees most of the same loss but has half the thermal mass, so it
    // heats and cools faster than the motor iron.
    const double inv_mass = p_.motor_thermal_mass * 0.5;  // J per degC
    const double inv_heat_w = 0.8 * motor_heat_w;
    const double inv_cool_w = p_.motor_cooling_coeff * (state_.inverter_temp_c - state_.coolant_temp_c);
    state_.inverter_temp_c += (inv_heat_w - inv_cool_w) / inv_mass * dt;

    // Pack ohmic heating from the current flowing through the internal resistance.
    const double pack_heat_w = current * current * R;

    // Coolant loop picks up a share of the component heat and rejects it through the
    // radiator, where the fan raises the rejection rate.
    const double coolant_mass = 12000.0;  // J per degC lumped coolant loop
    const double rad_reject_w =
        (5.0 + state_.rad_fan_pct * 2.0) * (state_.coolant_temp_c - state_.ambient_temp_c);  // W
    const double coolant_in_w = 0.15 * motor_heat_w + 0.10 * pack_heat_w;  // W absorbed from components
    state_.coolant_temp_c += (coolant_in_w - rad_reject_w) / coolant_mass * dt;

    // Cells warm from their own ohmic heat and sink toward the coolant.
    const double cell_mass = 90000.0;  // J per degC lumped pack
    const double cell_cool_w = 60.0 * (state_.cell_t_avg - state_.coolant_temp_c);  // W per degC to coolant
    state_.cell_t_avg += (pack_heat_w - cell_cool_w) / cell_mass * dt;
    state_.cell_t_max = state_.cell_t_avg + 1.5 + 0.002 * std::fabs(current);  // degC
    state_.cell_t_min = state_.cell_t_avg - 1.0;                               // degC

    // Radiator fan ramps in above 45 C coolant and saturates twenty degrees later.
    if (state_.coolant_temp_c > 45.0) {
        state_.rad_fan_pct = std::clamp((state_.coolant_temp_c - 45.0) / 20.0 * 100.0, 0.0, 100.0);
    } else {
        state_.rad_fan_pct = 0.0;
    }
    // The chiller engages when the hottest cells climb past 35 C.
    state_.chiller_active = state_.cell_t_max > 35.0;
    // Pump speed follows total heat load and never drops below a circulating trickle.
    const double heat_load_w = motor_heat_w + pack_heat_w;
    state_.pump_pct = std::clamp(20.0 + heat_load_w / 300.0, 20.0, 100.0);  // percent
    state_.coolant_flow_lpm = 2.0 + state_.pump_pct * 0.18;                 // L/min

    // ---- Derate and fault flags.
    state_.motor_derate = state_.motor_temp_c > 120.0 || state_.inverter_temp_c > 110.0;
    state_.overtemp_fault = state_.cell_t_max > 55.0;
    state_.overcurrent_fault = std::fabs(current) > 900.0;

    // Motor operating state.
    if (state_.gear == kPark || state_.gear == kNeutral) {
        state_.motor_state = kMotorStandby;
    } else if (state_.motor_torque_nm > 1.0) {
        state_.motor_state = kMotorDrive;
    } else if (state_.motor_torque_nm < -1.0) {
        state_.motor_state = kMotorRegen;
    } else {
        state_.motor_state = kMotorStandby;
    }
    if (state_.motor_temp_c > 150.0) state_.motor_state = kMotorFault;

    // Charge state. Safety faults take priority over the normal current based states.
    if (state_.isolation_fault || state_.overtemp_fault) {
        state_.charge_state = kChgFault;
    } else if (charging_) {
        state_.charge_state = kChgCharging;
    } else if (std::fabs(current) < 1.0) {
        state_.charge_state = kChgIdle;
    } else if (current > 0.0) {
        state_.charge_state = kChgDischarging;
    } else {
        state_.charge_state = kChgIdle;
    }
    state_.contactor_closed = state_.gear != kPark || charging_;
    state_.balancing_active = charging_ && state_.pack_soc_pct > 95.0;

    // ---- Steering and yaw. Bicycle model approximation where yaw rate rises with
    // both road speed and steer angle.
    state_.steering_angle_deg = state_.steering * 180.0;  // deg, full lock at plus or minus 180
    state_.yaw_rate_dps = state_.speed_kmh * state_.steering_angle_deg * 0.0025;

    // ---- Brakes.
    state_.brake_pedal_pct = state_.brake * 100.0;
    state_.brake_pressure_bar = state_.brake * 180.0;  // bar at full pedal
    state_.brake_light = state_.brake > 0.02 || state_.regen_torque_nm < -50.0;
    state_.abs_active = state_.brake > 0.8 && state_.speed_kmh > 20.0;
    state_.esc_active = std::fabs(state_.yaw_rate_dps) > 15.0 && state_.speed_kmh > 30.0;

    const double base_speed = state_.speed_kmh;
    if (state_.abs_active) {
        // Under ABS each corner is released and reapplied on its own cycle, so the four
        // wheel speeds momentarily differ. Derive the slip deterministically from sim
        // time with distinct frequencies rather than any random source.
        const double t = state_.sim_time_s;
        state_.wheel_fl_kmh = std::max(0.0, base_speed - 3.0 * (0.5 + 0.5 * std::sin(t * 13.0)));
        state_.wheel_fr_kmh = std::max(0.0, base_speed - 3.0 * (0.5 + 0.5 * std::sin(t * 17.0 + 1.0)));
        state_.wheel_rl_kmh = std::max(0.0, base_speed - 3.0 * (0.5 + 0.5 * std::sin(t * 19.0 + 2.0)));
        state_.wheel_rr_kmh = std::max(0.0, base_speed - 3.0 * (0.5 + 0.5 * std::sin(t * 23.0 + 3.0)));
    } else {
        // Tiny fixed per corner offsets keep the four signals distinct without implying
        // any real slip. All offsets stay under 0.3 km/h.
        state_.wheel_fl_kmh = std::max(0.0, base_speed + 0.10);
        state_.wheel_fr_kmh = std::max(0.0, base_speed + 0.20);
        state_.wheel_rl_kmh = std::max(0.0, base_speed - 0.10);
        state_.wheel_rr_kmh = std::max(0.0, base_speed - 0.20);
    }

    // ---- Odometer and trip accumulate distance from the realized speed.
    state_.odometer_km += v_new * dt / 1000.0;
    state_.trip_km += v_new * dt / 1000.0;
}

}  // namespace autopulse
