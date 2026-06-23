/*
 * sbw_safety.c
 *
 * Fault monitors, debouncing, and the safety state machine. This translation unit
 * includes only the freestanding headers and executes no floating point.
 *
 * Design principle. Steering never simply switches off. A single relevant fault demotes
 * NORMAL to DEGRADED where authority is cut but the driver keeps assisted steering. A
 * severe fault or several simultaneous faults escalate to FAILSAFE where the rack is held
 * and the wheel gives passive damping. The state only ever moves toward the safer end,
 * because a driver mid corner is far worse off with steering that toggles than with
 * steering that degrades and stays predictable.
 */
#include "sbw_safety.h"
#include "sbw_config.h"

/* Set the fault bit b in the latched code. */
static void latch(uint8_t *code, uint8_t b)
{
    *code = (uint8_t)(*code | b);
}

/* Count set bits in the low byte. Freestanding, no compiler builtin. */
static uint8_t popcount8(uint8_t v)
{
    uint8_t n = 0;
    while (v != 0u) {
        n = (uint8_t)(n + (v & 1u));
        v = (uint8_t)(v >> 1);
    }
    return n;
}

/*
 * Advance a debounce counter. When the fault condition holds the counter counts up and
 * latches the bit once it reaches the threshold. When the condition clears the counter
 * resets. A single noisy sample can never reach the threshold, which is the requirement.
 */
static void debounce(bool condition, uint16_t *counter, uint16_t threshold,
                     uint8_t *code, uint8_t bit)
{
    if (condition) {
        if (*counter < threshold) {
            *counter = (uint16_t)(*counter + 1u);
        }
        if (*counter >= threshold) {
            latch(code, bit);
        }
    } else {
        *counter = 0u;
    }
}

void sbw_safety_init(sbw_safety_t *s)
{
    s->state = SBW_INIT;
    s->fault_code = SBW_FAULT_NONE;
    s->selftest_cycles = 0u;

    s->oc_count = 0u;
    s->pos_count = 0u;
    s->cmd_count = 0u;
    s->range_count = 0u;
    s->wd_miss_count = 0u;

    s->kicked = false;

    s->expected_rack_pos = 0;
    s->expected_valid = false;
    s->prev_handwheel_angle = 0;
    s->prev_hw_valid = false;
}

void sbw_safety_kick(sbw_safety_t *s)
{
    s->kicked = true;
}

q16_t sbw_state_authority(sbw_state_t state)
{
    switch (state) {
    case SBW_NORMAL:
        return SBW_ONE;
    case SBW_DEGRADED:
        return SBW_DEGRADED_AUTHORITY;
    case SBW_INIT:
    case SBW_SELFTEST:
    case SBW_FAILSAFE:
    default:
        return 0;
    }
}

/* A fault is severe if it alone justifies FAILSAFE. */
static bool fault_is_severe(uint8_t code)
{
    return (code & (uint8_t)(SBW_FAULT_RACK_OVERCURRENT | SBW_FAULT_WATCHDOG)) != 0u;
}

static void run_monitors(sbw_safety_t *s, const sbw_safety_in_t *in)
{
    /*
     * Sensor range. Any sensor outside its physical envelope is not a measurement we can
     * trust. Debounced briefly so a lone spike does not latch.
     */
    bool range_bad =
        q16_abs_sat(in->handwheel_angle_deg) > SBW_HANDWHEEL_ANGLE_MAX ||
        q16_abs_sat(in->handwheel_rate_dps)  > SBW_HANDWHEEL_RATE_MAX  ||
        in->vehicle_speed_kmh < 0 ||
        in->vehicle_speed_kmh > SBW_SPEED_MAX ||
        q16_abs_sat(in->rack_pos_mm)     > SBW_RACK_POS_MAX ||
        q16_abs_sat(in->rack_current_a)  > SBW_RACK_CURRENT_MAX ||
        q16_abs_sat(in->lateral_accel_mps2) > SBW_LAT_ACCEL_MAX;
    debounce(range_bad, &s->range_count, SBW_RANGE_DEBOUNCE,
             &s->fault_code, SBW_FAULT_SENSOR_RANGE);

    /*
     * Rack over current. Sustained current above the limit means the motor is stalled or
     * fighting a jam. Debounced over 50 ms so an inrush transient does not latch.
     */
    bool oc = q16_abs_sat(in->rack_current_a) > SBW_OC_LIMIT;
    debounce(oc, &s->oc_count, SBW_OC_DEBOUNCE,
             &s->fault_code, SBW_FAULT_RACK_OVERCURRENT);

    /*
     * Command rate. A discontinuity in the hand wheel command larger than a physical slew
     * suggests a corrupted or stuck sensor sample. We measure the step of the command
     * angle across the cycle and convert it to a rate.
     */
    bool cmd_fast = false;
    if (s->prev_hw_valid) {
        q16_t step = q16_sub_sat(in->handwheel_angle_deg, s->prev_handwheel_angle);
        q16_t slew = q16_div_sat(q16_abs_sat(step), in->dt_s);
        cmd_fast = slew > SBW_CMD_RATE_LIMIT;
    }
    s->prev_handwheel_angle = in->handwheel_angle_deg;
    s->prev_hw_valid = true;
    debounce(cmd_fast, &s->cmd_count, SBW_CMD_DEBOUNCE,
             &s->fault_code, SBW_FAULT_CMD_RATE);

    /*
     * Rack position plausibility. We integrate the commanded rack velocity to form an
     * expected position and compare it with the measured position. A healthy actuator
     * tracks the command so the two agree. A stuck or slipping rack lets the expected
     * position run away from the measured one, and a persistent disagreement latches the
     * fault. The expected value is seeded from the first measured sample so the two start
     * aligned.
     */
    if (!s->expected_valid) {
        s->expected_rack_pos = in->rack_pos_mm;
        s->expected_valid = true;
    } else {
        s->expected_rack_pos = q16_add_sat(s->expected_rack_pos,
                                           q16_mul_sat(in->rack_vel_cmd_mms, in->dt_s));
    }
    q16_t disagree = q16_abs_sat(q16_sub_sat(s->expected_rack_pos, in->rack_pos_mm));
    bool implausible = disagree > SBW_POS_TOL;
    debounce(implausible, &s->pos_count, SBW_POS_DEBOUNCE,
             &s->fault_code, SBW_FAULT_RACK_POS_IMPLAUSIBLE);

    /*
     * Watchdog. The application kicks every step. If a step arrives without a kick the
     * miss counter advances and eventually latches. A hung control loop cannot kick, so
     * this is the last line that forces the safe hold.
     */
    bool missed = !s->kicked;
    debounce(missed, &s->wd_miss_count, SBW_WD_DEBOUNCE,
             &s->fault_code, SBW_FAULT_WATCHDOG);
    s->kicked = false;
}

static void update_state(sbw_safety_t *s)
{
    uint8_t f = s->fault_code;

    switch (s->state) {
    case SBW_INIT:
        /* Leave INIT immediately for the self test. */
        s->state = SBW_SELFTEST;
        s->selftest_cycles = 0u;
        break;

    case SBW_SELFTEST:
        /*
         * Hold in self test for a fixed number of cycles to let the sensors settle and
         * the plausibility model seed. If a fault is already present at the end of self
         * test we do not enter NORMAL, we go straight to the demoted state it warrants.
         */
        if (s->selftest_cycles < SBW_SELFTEST_CYCLES) {
            s->selftest_cycles = (uint16_t)(s->selftest_cycles + 1u);
        }
        if (s->selftest_cycles >= SBW_SELFTEST_CYCLES) {
            if (fault_is_severe(f) || popcount8(f) >= 2u) {
                s->state = SBW_FAILSAFE;
            } else if (f != SBW_FAULT_NONE) {
                s->state = SBW_DEGRADED;
            } else {
                s->state = SBW_NORMAL;
            }
        }
        break;

    case SBW_NORMAL:
    case SBW_DEGRADED:
        /*
         * Evaluate demotions. A severe fault or two or more simultaneous faults escalate
         * to FAILSAFE. Any other latched fault holds the ECU in DEGRADED. We never return
         * to NORMAL here because the fault bits are latched, so the state only moves
         * toward the safer end.
         */
        if (fault_is_severe(f) || popcount8(f) >= 2u) {
            s->state = SBW_FAILSAFE;
        } else if (f != SBW_FAULT_NONE) {
            s->state = SBW_DEGRADED;
        }
        break;

    case SBW_FAILSAFE:
    default:
        /* Terminal. Recovery requires a fresh init, which models a power cycle. */
        break;
    }
}

void sbw_safety_step(sbw_safety_t *s, const sbw_safety_in_t *in)
{
    run_monitors(s, in);
    update_state(s);
}
