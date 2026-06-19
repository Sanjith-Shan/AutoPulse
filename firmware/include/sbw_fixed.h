/*
 * sbw_fixed.h
 *
 * Header only Q16.16 saturating fixed point for the steer by wire inner loop.
 *
 * A motor control MCU without a hardware FPU runs its current and velocity loops in
 * fixed point because integer multiply and shift are single cycle while software float
 * is not. We mirror that here so the control law is bit for bit deterministic across
 * hosts and so the code reads like the firmware that ships on the ECU.
 *
 * The format is Q16.16. The high 16 bits are the signed integer part and the low 16
 * bits are the fraction. Every operation saturates to the int32 range instead of
 * wrapping, because a wrapped steering command is a safety hazard while a saturated
 * one is merely clipped authority.
 */
#ifndef SBW_FIXED_H
#define SBW_FIXED_H

#include <stdint.h>
#include <stdbool.h>

/* Q16.16. Sixteen fractional bits. */
typedef int32_t q16_t;

#define SBW_Q 16
#define SBW_ONE ((q16_t)(1 << SBW_Q))          /* 1.0 in Q16.16 is 65536 */

/*
 * Compile time build a Q16.16 constant from an integer ratio without touching float.
 * This lets sbw_config.h define control constants that the hot path uses directly, so
 * the control and safety translation units never execute a floating point instruction.
 */
#define SBW_Q16(num, den) ((q16_t)(((int64_t)(num) << SBW_Q) / (int64_t)(den)))

/* Use the C11 _Static_assert on the firmware path and its C++ spelling for the tests. */
#ifdef __cplusplus
#define SBW_STATIC_ASSERT(cond, msg) static_assert(cond, msg)
#else
#define SBW_STATIC_ASSERT(cond, msg) _Static_assert(cond, msg)
#endif

/* Guard the assumptions the rest of the module depends on. */
SBW_STATIC_ASSERT(sizeof(q16_t) == 4, "q16_t must be exactly 32 bits");
SBW_STATIC_ASSERT(SBW_ONE == 65536, "Q16.16 unity must be 65536");
SBW_STATIC_ASSERT(SBW_Q16(3, 2) == 98304, "SBW_Q16 must produce Q16.16 constants");

/* Convert SI float to fixed point. Only ever called at the public edge, never in the loop. */
static inline q16_t sbw_from_float(float x)
{
    /* Round to nearest so the least significant bit is not biased toward zero. */
    float scaled = x * 65536.0f + (x >= 0.0f ? 0.5f : -0.5f);
    if (scaled >= 2147483647.0f) {
        return INT32_MAX;
    }
    if (scaled <= -2147483648.0f) {
        return INT32_MIN;
    }
    return (q16_t)scaled;
}

static inline float sbw_to_float(q16_t q)
{
    return (float)q / 65536.0f;
}

static inline q16_t sbw_from_int(int32_t n)
{
    int64_t v = (int64_t)n << SBW_Q;
    if (v > INT32_MAX) {
        return INT32_MAX;
    }
    if (v < INT32_MIN) {
        return INT32_MIN;
    }
    return (q16_t)v;
}

/* Macro spellings requested by the contract. They forward to the inline helpers. */
#define SBW_FROM_FLOAT(x) sbw_from_float(x)
#define SBW_TO_FLOAT(q)   sbw_to_float(q)
#define SBW_FROM_INT(n)   sbw_from_int(n)

static inline q16_t q16_add_sat(q16_t a, q16_t b)
{
    int64_t r = (int64_t)a + (int64_t)b;
    if (r > INT32_MAX) {
        return INT32_MAX;
    }
    if (r < INT32_MIN) {
        return INT32_MIN;
    }
    return (q16_t)r;
}

static inline q16_t q16_sub_sat(q16_t a, q16_t b)
{
    int64_t r = (int64_t)a - (int64_t)b;
    if (r > INT32_MAX) {
        return INT32_MAX;
    }
    if (r < INT32_MIN) {
        return INT32_MIN;
    }
    return (q16_t)r;
}

/* Negate with saturation so that negating INT32_MIN does not overflow. */
static inline q16_t q16_neg(q16_t a)
{
    if (a == INT32_MIN) {
        return INT32_MAX;
    }
    return (q16_t)(-a);
}

/*
 * Multiply two Q16.16 values. The product of two 32 bit values needs a 64 bit
 * intermediate to avoid overflow before the format shift, so we widen first and shift
 * the 16 fractional bits off afterwards.
 */
static inline q16_t q16_mul_sat(q16_t a, q16_t b)
{
    int64_t p = (int64_t)a * (int64_t)b;   /* Q32.32 */
    p >>= SBW_Q;                            /* back to Q16.16, arithmetic shift keeps sign */
    if (p > INT32_MAX) {
        return INT32_MAX;
    }
    if (p < INT32_MIN) {
        return INT32_MIN;
    }
    return (q16_t)p;
}

/*
 * Divide two Q16.16 values. A divide by zero must never trap in a steering loop, so we
 * return a saturated value with the sign of the numerator. That gives the loop a defined
 * clipped output while the safety monitor is what actually reacts to the bad input.
 */
static inline q16_t q16_div_sat(q16_t a, q16_t b)
{
    if (b == 0) {
        if (a == 0) {
            return 0;
        }
        return (a > 0) ? INT32_MAX : INT32_MIN;
    }
    int64_t num = ((int64_t)a) << SBW_Q;    /* shift up so the quotient lands in Q16.16 */
    int64_t q = num / (int64_t)b;
    if (q > INT32_MAX) {
        return INT32_MAX;
    }
    if (q < INT32_MIN) {
        return INT32_MIN;
    }
    return (q16_t)q;
}

static inline q16_t q16_clamp(q16_t v, q16_t lo, q16_t hi)
{
    if (v < lo) {
        return lo;
    }
    if (v > hi) {
        return hi;
    }
    return v;
}

static inline q16_t q16_abs_sat(q16_t v)
{
    if (v == INT32_MIN) {
        return INT32_MAX;
    }
    return (v < 0) ? (q16_t)(-v) : v;
}

#endif /* SBW_FIXED_H */
