/*
 * sbw_pid.h
 *
 * Discrete PID in Q16.16 fixed point with anti windup and a filtered derivative.
 *
 * Both cascaded control loops use this same block. The anti windup and derivative
 * filtering are not optional niceties in a steering loop. A wound up integrator delays
 * recovery when the driver reverses input, and an unfiltered derivative amplifies sensor
 * quantisation into audible and felt actuator chatter.
 */
#ifndef SBW_PID_H
#define SBW_PID_H

#include "sbw_fixed.h"

typedef struct {
    q16_t kp;          /* proportional gain */
    q16_t ki;          /* integral gain */
    q16_t kd;          /* derivative gain */

    q16_t integ;       /* integrator accumulator, already scaled by ki */
    q16_t prev_error;  /* previous error for the backward difference derivative */
    q16_t deriv_filt;  /* low pass filtered derivative state */

    q16_t out_min;     /* output saturation lower bound */
    q16_t out_max;     /* output saturation upper bound */
    q16_t integ_min;   /* integrator clamp lower bound, keeps the integral term bounded */
    q16_t integ_max;   /* integrator clamp upper bound */

    q16_t d_lp_coef;   /* derivative low pass blend in Q16.16, zero to one */
} sbw_pid_t;

/*
 * Initialise a PID with gains and output limits. The integrator clamp is set to the
 * output range so the integral term alone can never demand more than the actuator can
 * deliver. The derivative filter coefficient is seeded to a sensible default.
 */
void sbw_pid_init(sbw_pid_t *pid, q16_t kp, q16_t ki, q16_t kd,
                  q16_t out_min, q16_t out_max);

/* Override the derivative low pass coefficient. Smaller rejects more noise but adds lag. */
void sbw_pid_set_dfilter(sbw_pid_t *pid, q16_t coef);

/* Clear the integrator, the derivative state, and the previous error. */
void sbw_pid_reset(sbw_pid_t *pid);

/*
 * Advance the PID one step. error and dt are Q16.16. Returns the saturated output.
 * Anti windup is done two ways. The integrator is clamped to the output range, and
 * integration is frozen whenever the output is already saturated and the error would push
 * it further into that saturation. Together they stop the classic windup that would
 * otherwise hold the actuator pinned after the driver reverses the command.
 */
q16_t sbw_pid_update(sbw_pid_t *pid, q16_t error, q16_t dt);

#endif /* SBW_PID_H */
