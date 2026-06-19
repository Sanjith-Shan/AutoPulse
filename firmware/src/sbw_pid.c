/*
 * sbw_pid.c
 *
 * Fixed point PID with anti windup and a filtered derivative. See sbw_pid.h for the
 * rationale. This translation unit includes only the freestanding headers it needs.
 */
#include "sbw_pid.h"
#include "sbw_config.h"

void sbw_pid_init(sbw_pid_t *pid, q16_t kp, q16_t ki, q16_t kd,
                  q16_t out_min, q16_t out_max)
{
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;

    pid->integ = 0;
    pid->prev_error = 0;
    pid->deriv_filt = 0;

    pid->out_min = out_min;
    pid->out_max = out_max;

    /*
     * Bound the integrator to the output range. The integral term on its own can then
     * never command more than the actuator can deliver, which is the first half of the
     * anti windup strategy.
     */
    pid->integ_min = out_min;
    pid->integ_max = out_max;

    pid->d_lp_coef = SBW_PID_DFILT;
}

void sbw_pid_set_dfilter(sbw_pid_t *pid, q16_t coef)
{
    pid->d_lp_coef = q16_clamp(coef, 0, SBW_ONE);
}

void sbw_pid_reset(sbw_pid_t *pid)
{
    pid->integ = 0;
    pid->prev_error = 0;
    pid->deriv_filt = 0;
}

q16_t sbw_pid_update(sbw_pid_t *pid, q16_t error, q16_t dt)
{
    /* Proportional term. */
    q16_t p_term = q16_mul_sat(pid->kp, error);

    /*
     * Derivative on the error using a backward difference, then a first order low pass.
     * The raw derivative of a quantised sensor is mostly noise, so we blend only a
     * fraction of the new sample into the filtered state to reject that noise.
     */
    q16_t raw_deriv = q16_div_sat(q16_sub_sat(error, pid->prev_error), dt);
    q16_t deriv_delta = q16_sub_sat(raw_deriv, pid->deriv_filt);
    pid->deriv_filt = q16_add_sat(pid->deriv_filt,
                                  q16_mul_sat(pid->d_lp_coef, deriv_delta));
    q16_t d_term = q16_mul_sat(pid->kd, pid->deriv_filt);

    /*
     * Tentative integrator update. The integrator already carries the ki scaling so the
     * integral term is just the accumulator. It is clamped to the output range.
     */
    q16_t integ_step = q16_mul_sat(pid->ki, q16_mul_sat(error, dt));
    q16_t new_integ = q16_add_sat(pid->integ, integ_step);
    new_integ = q16_clamp(new_integ, pid->integ_min, pid->integ_max);

    /* Output using the tentative integrator. */
    q16_t out = q16_add_sat(q16_add_sat(p_term, new_integ), d_term);

    /*
     * Conditional integration. If the output is already saturated and the error would
     * drive it further into that same rail, we freeze the integrator and recompute the
     * output from the old accumulator. This is the second half of anti windup and it is
     * what lets the loop recover immediately when the driver reverses the command instead
     * of first unwinding a large stored integral.
     */
    bool sat_high = out > pid->out_max;
    bool sat_low  = out < pid->out_min;
    if ((sat_high && error > 0) || (sat_low && error < 0)) {
        out = q16_add_sat(q16_add_sat(p_term, pid->integ), d_term);
    } else {
        pid->integ = new_integ;
    }

    /* Final output saturation. The steering actuator never sees more than its limit. */
    out = q16_clamp(out, pid->out_min, pid->out_max);

    pid->prev_error = error;
    return out;
}
