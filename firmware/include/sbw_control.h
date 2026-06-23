/*
 * sbw_control.h
 *
 * The steer by wire control law. A variable steering ratio maps the hand wheel angle to
 * a road wheel angle target, a cascaded position and velocity controller drives the rack
 * to that target, and a feedback synthesiser manufactures hand wheel torque so the driver
 * feels the road. All arithmetic is Q16.16 fixed point.
 */
#ifndef SBW_CONTROL_H
#define SBW_CONTROL_H

#include "sbw_fixed.h"
#include "sbw_pid.h"

typedef struct {
    sbw_pid_t pos_pid;      /* outer loop, rack position error to rack velocity target */
    sbw_pid_t vel_pid;      /* inner loop, rack velocity error to motor voltage */

    q16_t rack_pos_cmd;     /* slew limited rack position command in mm */
    q16_t rack_vel_est;     /* filtered rack velocity estimate in mm per second */
    q16_t prev_rack_pos;    /* previous measured rack position for the velocity estimate */
} sbw_control_t;

typedef struct {
    q16_t handwheel_angle_deg;
    q16_t handwheel_rate_dps;
    q16_t vehicle_speed_kmh;
    q16_t rack_pos_mm;       /* measured rack position */
    q16_t rack_force_n;      /* estimated rack force for road feel */
    q16_t dt_s;              /* loop period in seconds */
    q16_t authority;         /* zero to one scale on actuator output, cut in DEGRADED */
    bool  failsafe;          /* when true the rack is held and feedback is passive damping */
} sbw_control_in_t;

typedef struct {
    q16_t rack_voltage_v;      /* commanded rack motor voltage */
    q16_t handwheel_torque_nm; /* commanded feedback actuator torque */
    q16_t road_wheel_cmd_deg;  /* the road wheel angle target after the steering ratio */
    q16_t rack_pos_cmd_mm;     /* the slew limited rack position command */
    q16_t rack_vel_cmd_mms;    /* commanded rack velocity, the rate of the position command */
} sbw_control_out_t;

void sbw_control_init(sbw_control_t *c);

/*
 * Map vehicle speed to a steering ratio in hand wheel degrees per road wheel degree.
 * Exposed so tests can assert that higher speed yields a smaller more direct ratio.
 */
q16_t sbw_steering_ratio(q16_t vehicle_speed_kmh);

/* Run the full control law for one step. */
void sbw_control_step(sbw_control_t *c, const sbw_control_in_t *in, sbw_control_out_t *out);

#endif /* SBW_CONTROL_H */
