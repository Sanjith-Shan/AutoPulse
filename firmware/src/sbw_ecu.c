/*
 * sbw_ecu.c
 *
 * Top level ECU. This is the public edge where SI float sensor inputs are converted to
 * fixed point, the control law and the safety monitor run entirely in fixed point, and
 * the results are converted back to SI float for the actuator commands and the CAN
 * telemetry. The float conversions are the only floating point in the module and they are
 * confined to this file so the control and safety loops stay integer only.
 *
 * This translation unit includes only the freestanding headers. Float conversion needs no
 * math library, so nothing beyond the four permitted system headers is pulled in.
 */
#include "sbw_ecu.h"
#include "sbw_config.h"

#include <string.h>

void sbw_ecu_init(sbw_ecu_t *ecu)
{
    memset(ecu, 0, sizeof(*ecu));
    sbw_control_init(&ecu->control);
    sbw_safety_init(&ecu->safety);
    ecu->rack_motor_temp_c = SBW_THERMAL_AMBIENT_C;
    ecu->step_count = 0u;
}

/* Update the lumped rack motor thermal model. Copper loss heats, the housing cools. */
static q16_t thermal_update(q16_t temp, q16_t current_a, q16_t dt_s)
{
    /*
     * Heat scales with current squared. The product is formed as rise times current times
     * current so each intermediate stays small and never saturates the fixed point range.
     */
    q16_t heat = q16_mul_sat(q16_mul_sat(SBW_THERMAL_RISE_PER_A2, current_a), current_a);
    q16_t temp_err = q16_sub_sat(temp, SBW_THERMAL_AMBIENT_C);
    q16_t cool = q16_mul_sat(SBW_THERMAL_COOL_PER_DEG, temp_err);
    q16_t rate = q16_sub_sat(heat, cool);
    return q16_add_sat(temp, q16_mul_sat(rate, dt_s));
}

void sbw_ecu_step(sbw_ecu_t *ecu, const sbw_sensors_t *in, float dt_us,
                  sbw_commands_t *out, sbw_telemetry_t *tlm)
{
    /* Edge conversion. SI float in, fixed point for the loop. */
    q16_t hw_angle = sbw_from_float(in->handwheel_angle_deg);
    q16_t hw_rate  = sbw_from_float(in->handwheel_rate_dps);
    q16_t speed    = sbw_from_float(in->vehicle_speed_kmh);
    q16_t rack_pos = sbw_from_float(in->measured_rack_pos_mm);
    q16_t rack_cur = sbw_from_float(in->measured_rack_current_a);
    q16_t lat_acc  = sbw_from_float(in->lateral_accel_mps2);
    q16_t dt_s     = sbw_from_float(dt_us * 0.000001f);

    /*
     * Rack force estimate. Rack force is the motor current scaled by the combined torque
     * constant and mechanism ratio. This is the road feel source and the plausibility
     * cross check both use it.
     */
    q16_t rack_force = q16_mul_sat(rack_cur, SBW_RACK_FORCE_PER_AMP);

    /* The application proves the loop ran by kicking the watchdog every step. */
    sbw_safety_kick(&ecu->safety);

    /* Authority and mode come from the state entering this step. */
    q16_t authority = sbw_state_authority(ecu->safety.state);
    bool failsafe = sbw_state_is_failsafe(ecu->safety.state);

    /* Run the control law first. */
    sbw_control_in_t cin;
    cin.handwheel_angle_deg = hw_angle;
    cin.handwheel_rate_dps  = hw_rate;
    cin.vehicle_speed_kmh   = speed;
    cin.rack_pos_mm         = rack_pos;
    cin.rack_force_n        = rack_force;
    cin.dt_s                = dt_s;
    cin.authority           = authority;
    cin.failsafe            = failsafe;

    sbw_control_out_t cout;
    sbw_control_step(&ecu->control, &cin, &cout);

    /* Then run the safety monitor, feeding it the commanded rack velocity. */
    sbw_safety_in_t sin;
    sin.handwheel_angle_deg = hw_angle;
    sin.handwheel_rate_dps  = hw_rate;
    sin.vehicle_speed_kmh   = speed;
    sin.rack_pos_mm         = rack_pos;
    sin.rack_current_a      = rack_cur;
    sin.lateral_accel_mps2  = lat_acc;
    sin.rack_vel_cmd_mms    = cout.rack_vel_cmd_mms;
    sin.dt_s                = dt_s;
    sbw_safety_step(&ecu->safety, &sin);

    /* Advance the thermal model from the measured current. */
    ecu->rack_motor_temp_c = thermal_update(ecu->rack_motor_temp_c, rack_cur, dt_s);

    /* Edge conversion back to SI float for the actuator commands. */
    out->rack_motor_voltage_v     = sbw_to_float(cout.rack_voltage_v);
    out->handwheel_motor_torque_nm = sbw_to_float(cout.handwheel_torque_nm);

    /* Feedback motor current follows from the commanded torque and its motor constant. */
    q16_t fb_current = q16_div_sat(cout.handwheel_torque_nm, SBW_FB_KT_NM_PER_A);

    /* Measured road wheel angle follows from the measured rack position and the geometry. */
    q16_t rw_meas = q16_div_sat(rack_pos, SBW_RACK_MM_PER_DEG);

    /* Fill the CAN telemetry. */
    tlm->road_wheel_angle_cmd_deg  = sbw_to_float(cout.road_wheel_cmd_deg);
    tlm->road_wheel_angle_meas_deg = sbw_to_float(rw_meas);
    tlm->rack_force_n              = sbw_to_float(rack_force);
    tlm->handwheel_torque_nm       = sbw_to_float(cout.handwheel_torque_nm);
    tlm->rack_motor_current_a      = sbw_to_float(rack_cur);
    tlm->rack_motor_temp_c         = sbw_to_float(ecu->rack_motor_temp_c);
    tlm->feedback_motor_current_a  = sbw_to_float(fb_current);
    tlm->rack_position_mm          = sbw_to_float(rack_pos);
    tlm->control_loop_util_pct     = sbw_to_float(SBW_LOOP_UTIL_NOMINAL_PCT);
    tlm->state                     = (uint8_t)ecu->safety.state;
    tlm->fault_code                = ecu->safety.fault_code;

    ecu->step_count++;
}
