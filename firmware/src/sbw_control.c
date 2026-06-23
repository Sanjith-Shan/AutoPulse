/*
 * sbw_control.c
 *
 * The steer by wire control law in Q16.16 fixed point. This translation unit includes
 * only the freestanding headers and executes no floating point.
 */
#include "sbw_control.h"
#include "sbw_config.h"

/* Rack velocity estimate low pass blend. Rejects position sensor quantisation noise. */
#define SBW_RACK_VEL_LP SBW_Q16(20, 100)   /* 0.20 */

void sbw_control_init(sbw_control_t *c)
{
    sbw_pid_init(&c->pos_pid, SBW_POS_KP, SBW_POS_KI, SBW_POS_KD,
                 q16_neg(SBW_POS_OUT_MAX), SBW_POS_OUT_MAX);
    sbw_pid_init(&c->vel_pid, SBW_VEL_KP, SBW_VEL_KI, SBW_VEL_KD,
                 q16_neg(SBW_RACK_VOLTAGE_MAX), SBW_RACK_VOLTAGE_MAX);

    c->rack_pos_cmd = 0;
    c->rack_vel_est = 0;
    c->prev_rack_pos = 0;
}

q16_t sbw_steering_ratio(q16_t vehicle_speed_kmh)
{
    /*
     * Linear schedule of the ratio between the two anchor speeds. Below the low anchor
     * the ratio is the least direct value for parking. Above the high anchor it is the
     * most direct value. Between them we interpolate. A more direct ratio is a smaller
     * number because fewer hand wheel degrees produce the same road wheel degrees.
     */
    if (vehicle_speed_kmh <= SBW_STEER_RATIO_SPEED_LO) {
        return SBW_STEER_RATIO_LOW;
    }
    if (vehicle_speed_kmh >= SBW_STEER_RATIO_SPEED_HI) {
        return SBW_STEER_RATIO_HIGH;
    }
    q16_t span = q16_sub_sat(SBW_STEER_RATIO_SPEED_HI, SBW_STEER_RATIO_SPEED_LO);
    q16_t into = q16_sub_sat(vehicle_speed_kmh, SBW_STEER_RATIO_SPEED_LO);
    q16_t frac = q16_div_sat(into, span);   /* zero to one */
    q16_t delta = q16_sub_sat(SBW_STEER_RATIO_HIGH, SBW_STEER_RATIO_LOW); /* negative */
    return q16_add_sat(SBW_STEER_RATIO_LOW, q16_mul_sat(frac, delta));
}

void sbw_control_step(sbw_control_t *c, const sbw_control_in_t *in, sbw_control_out_t *out)
{
    /* Variable steering ratio maps the hand wheel angle to a road wheel angle target. */
    q16_t ratio = sbw_steering_ratio(in->vehicle_speed_kmh);
    q16_t rw_cmd = q16_div_sat(in->handwheel_angle_deg, ratio);
    rw_cmd = q16_clamp(rw_cmd, q16_neg(SBW_ROAD_WHEEL_ANGLE_MAX), SBW_ROAD_WHEEL_ANGLE_MAX);
    out->road_wheel_cmd_deg = rw_cmd;

    /* The road wheel angle target becomes a rack position target through the geometry. */
    q16_t rack_target = q16_mul_sat(rw_cmd, SBW_RACK_MM_PER_DEG);

    /*
     * Slew limit the rack position command. The largest change we allow this step is the
     * slew rate times dt. A hand wheel step therefore drives the rack as a ramp the
     * mechanism can follow rather than a jump that would spike the current and jolt the
     * tie rods.
     */
    q16_t max_step = q16_mul_sat(SBW_RACK_SLEW_MMPS, in->dt_s);
    q16_t desired_delta = q16_sub_sat(rack_target, c->rack_pos_cmd);
    q16_t applied_delta = q16_clamp(desired_delta, q16_neg(max_step), max_step);
    c->rack_pos_cmd = q16_add_sat(c->rack_pos_cmd, applied_delta);
    out->rack_pos_cmd_mm = c->rack_pos_cmd;

    /* Commanded rack velocity is the realised rate of the position command. */
    q16_t cmd_vel = q16_div_sat(applied_delta, in->dt_s);
    out->rack_vel_cmd_mms = cmd_vel;

    /* Estimate rack velocity from the measured position and low pass it. */
    q16_t raw_vel = q16_div_sat(q16_sub_sat(in->rack_pos_mm, c->prev_rack_pos), in->dt_s);
    q16_t vel_delta = q16_sub_sat(raw_vel, c->rack_vel_est);
    c->rack_vel_est = q16_add_sat(c->rack_vel_est, q16_mul_sat(SBW_RACK_VEL_LP, vel_delta));
    c->prev_rack_pos = in->rack_pos_mm;

    if (in->failsafe) {
        /*
         * FAILSAFE. Do not drive the rack to a target. Command only a small damping
         * voltage that opposes rack motion so the rack settles and holds rather than
         * running free. The feedback actuator provides passive damping only, no return to
         * centre and no road feel, so the wheel is not fighting the driver.
         */
        q16_t hold_v = q16_mul_sat(SBW_FAILSAFE_RACK_DAMP, c->rack_vel_est);
        out->rack_voltage_v = q16_clamp(q16_neg(hold_v),
                                        q16_neg(SBW_RACK_VOLTAGE_MAX), SBW_RACK_VOLTAGE_MAX);

        q16_t fdamp = q16_mul_sat(SBW_FAILSAFE_FB_DAMP, in->handwheel_rate_dps);
        out->handwheel_torque_nm = q16_clamp(q16_neg(fdamp),
                                             q16_neg(SBW_FB_TORQUE_MAX), SBW_FB_TORQUE_MAX);
        return;
    }

    /* Outer position loop produces a rack velocity target. */
    q16_t pos_err = q16_sub_sat(c->rack_pos_cmd, in->rack_pos_mm);
    q16_t vel_target = sbw_pid_update(&c->pos_pid, pos_err, in->dt_s);

    /* Inner velocity loop produces the motor voltage. */
    q16_t vel_err = q16_sub_sat(vel_target, c->rack_vel_est);
    q16_t voltage = sbw_pid_update(&c->vel_pid, vel_err, in->dt_s);

    /* Reduced authority in DEGRADED scales the actuator effort down. */
    voltage = q16_mul_sat(voltage, in->authority);
    voltage = q16_clamp(voltage, q16_neg(SBW_RACK_VOLTAGE_MAX), SBW_RACK_VOLTAGE_MAX);
    out->rack_voltage_v = voltage;

    /*
     * Synthesise the hand wheel torque. Return to centre grows with road wheel angle,
     * damping opposes hand wheel rate, and road feel scales with rack force. All three are
     * summed then negated so the total torque opposes the driver and pushes the wheel back
     * toward centre. This is the entire source of steering feel in a wheel with no
     * mechanical link to the road.
     */
    q16_t rtc  = q16_mul_sat(SBW_FB_RETURN_NM_PER_DEG, rw_cmd);
    q16_t damp = q16_mul_sat(SBW_FB_DAMP_NM_PER_DPS, in->handwheel_rate_dps);
    q16_t feel = q16_mul_sat(SBW_FB_FEEL_NM_PER_N, in->rack_force_n);
    q16_t torque = q16_neg(q16_add_sat(q16_add_sat(rtc, damp), feel));
    torque = q16_mul_sat(torque, in->authority);
    torque = q16_clamp(torque, q16_neg(SBW_FB_TORQUE_MAX), SBW_FB_TORQUE_MAX);
    out->handwheel_torque_nm = torque;
}
