/*
 * sbw_safety.h
 *
 * The fault monitor and the state machine. This is the reason the module exists. Steering
 * is safety critical, so every actuator command is gated by a state that can only move in
 * the safe direction. Faults are debounced so a single noisy sample cannot trip steering,
 * and once latched they demote authority rather than cutting steering off.
 *
 * The state values match the DBC VAL_ table for SbwState and the fault bits match the DBC
 * SbwFaultCode comment, so the CAN telemetry is authoritative without any translation.
 */
#ifndef SBW_SAFETY_H
#define SBW_SAFETY_H

#include "sbw_fixed.h"
#include <stdint.h>
#include <stdbool.h>

/* State values MUST match VAL_ 784 SbwState in the DBC. */
typedef enum {
    SBW_INIT     = 0,
    SBW_SELFTEST = 1,
    SBW_NORMAL   = 2,
    SBW_DEGRADED = 3,
    SBW_FAILSAFE = 4
} sbw_state_t;

/* Fault bits MUST match the DBC SbwFaultCode comment on BO_ 785. */
#define SBW_FAULT_NONE                  ((uint8_t)0x00u)
#define SBW_FAULT_RACK_POS_IMPLAUSIBLE  ((uint8_t)0x01u)  /* bit0 */
#define SBW_FAULT_RACK_OVERCURRENT      ((uint8_t)0x02u)  /* bit1 */
#define SBW_FAULT_CMD_RATE              ((uint8_t)0x04u)  /* bit2 */
#define SBW_FAULT_SENSOR_RANGE          ((uint8_t)0x08u)  /* bit3 */
#define SBW_FAULT_WATCHDOG              ((uint8_t)0x10u)  /* bit4 */

typedef struct {
    sbw_state_t state;
    uint8_t fault_code;        /* latched fault bits */

    uint16_t selftest_cycles;  /* counts up while in SELFTEST */

    /* Debounce counters, one per monitor. Each counts consecutive faulted cycles. */
    uint16_t oc_count;
    uint16_t pos_count;
    uint16_t cmd_count;
    uint16_t range_count;
    uint16_t wd_miss_count;

    bool kicked;               /* set by sbw_safety_kick, cleared every step */

    q16_t expected_rack_pos;   /* running integral of commanded rack velocity */
    bool  expected_valid;      /* seeded from the first measured position */
    q16_t prev_handwheel_angle;/* for the command slew rate monitor */
    bool  prev_hw_valid;
} sbw_safety_t;

typedef struct {
    q16_t handwheel_angle_deg;
    q16_t handwheel_rate_dps;
    q16_t vehicle_speed_kmh;
    q16_t rack_pos_mm;         /* measured rack position */
    q16_t rack_current_a;      /* measured rack motor current */
    q16_t lateral_accel_mps2;
    q16_t rack_vel_cmd_mms;    /* commanded rack velocity, integrated for plausibility */
    q16_t dt_s;
} sbw_safety_in_t;

void sbw_safety_init(sbw_safety_t *s);

/*
 * The application calls this every step to prove the control loop ran. If a step happens
 * without a kick the watchdog debounce advances, and a persistent miss latches the
 * watchdog fault and forces FAILSAFE. A hung loop cannot kick itself, which is the point.
 */
void sbw_safety_kick(sbw_safety_t *s);

/* Run every monitor, debounce, latch faults, and update the state machine. */
void sbw_safety_step(sbw_safety_t *s, const sbw_safety_in_t *in);

/*
 * Actuator authority for a state. NORMAL is full, DEGRADED is reduced, and every other
 * state is zero because the ECU must not actuate before self test completes or after it
 * has entered FAILSAFE where the control law switches to a passive hold.
 */
q16_t sbw_state_authority(sbw_state_t state);

static inline bool sbw_state_is_failsafe(sbw_state_t state)
{
    return state == SBW_FAILSAFE;
}

#endif /* SBW_SAFETY_H */
