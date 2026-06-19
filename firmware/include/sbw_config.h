/*
 * sbw_config.h
 *
 * Physical constants, actuator limits, control gains, and safety thresholds for the
 * steer by wire ECU. Every value that the hot path consumes is a compile time Q16.16
 * constant built with SBW_Q16 from an integer ratio, so the control and safety
 * translation units never run a floating point instruction. The comments carry the SI
 * value and the reasoning so a steering reviewer can sanity check the numbers.
 */
#ifndef SBW_CONFIG_H
#define SBW_CONFIG_H

#include "sbw_fixed.h"

/* Loop timing. The inner loop runs at 1 kHz which is a 1000 microsecond period. */
#define SBW_LOOP_HZ 1000
#define SBW_NOMINAL_DT_US 1000

/*
 * Sensor physical ranges. Anything outside these is not a real measurement so the
 * sensor range monitor treats it as a fault. Ranges mirror the DBC signal limits.
 */
#define SBW_HANDWHEEL_ANGLE_MAX  SBW_Q16(720, 1)    /* deg, plus or minus */
#define SBW_HANDWHEEL_RATE_MAX   SBW_Q16(1200, 1)   /* deg per second */
#define SBW_SPEED_MAX            SBW_Q16(300, 1)     /* km/h */
#define SBW_RACK_POS_MAX         SBW_Q16(80, 1)      /* mm, plus or minus, matches RackPosition */
#define SBW_RACK_CURRENT_MAX     SBW_Q16(200, 1)     /* A, matches RackMotorCurrent */
#define SBW_LAT_ACCEL_MAX        SBW_Q16(20, 1)      /* m/s^2 */

/* Road wheel angle authority. The rack cannot steer past the mechanical stop. */
#define SBW_ROAD_WHEEL_ANGLE_MAX SBW_Q16(45, 1)      /* deg, matches RoadWheelAngle */

/*
 * Variable steering ratio. The ratio is hand wheel degrees per road wheel degree.
 * A larger ratio is less direct because more hand wheel motion yields the same road
 * wheel motion. We schedule a larger ratio at low speed and a smaller more direct ratio
 * at high speed. The mapping is linear between the two anchor speeds and clamped outside.
 */
#define SBW_STEER_RATIO_LOW      SBW_Q16(18, 1)      /* low speed, less direct */
#define SBW_STEER_RATIO_HIGH     SBW_Q16(12, 1)      /* high speed, more direct */
#define SBW_STEER_RATIO_SPEED_LO SBW_Q16(0, 1)       /* km/h anchor for the low speed ratio */
#define SBW_STEER_RATIO_SPEED_HI SBW_Q16(120, 1)     /* km/h anchor for the high speed ratio */

/*
 * Rack geometry. The rack travels plus or minus 80 mm for plus or minus 45 degrees of
 * road wheel angle, so the pinion moves about 1.778 mm of rack per degree of road wheel.
 */
#define SBW_RACK_MM_PER_DEG      SBW_Q16(80, 45)

/*
 * Rack force estimate. Rack force equals rack motor current times the motor torque
 * constant times the pinion mechanism ratio. We lump those into one newton per amp
 * gain. At the 200 A current limit this yields about 12000 N which matches RackForce.
 */
#define SBW_RACK_FORCE_PER_AMP   SBW_Q16(60, 1)      /* N per A */

/* Rack motor voltage authority. The inner velocity loop output is a motor voltage. */
#define SBW_RACK_VOLTAGE_MAX     SBW_Q16(24, 1)      /* V, plus or minus */

/*
 * Outer position loop. Rack position error in mm produces a rack velocity target in
 * mm per second. Proportional dominant with light integral to remove steady state droop.
 */
#define SBW_POS_KP   SBW_Q16(18, 1)
#define SBW_POS_KI   SBW_Q16(2, 1)
#define SBW_POS_KD   SBW_Q16(1, 1)
#define SBW_POS_OUT_MAX SBW_Q16(250, 1)              /* mm per second velocity authority */

/*
 * Inner velocity loop. Rack velocity error in mm per second produces a motor voltage.
 * Integral dominant so the loop rejects the plant damping and holds the velocity target.
 */
#define SBW_VEL_KP   SBW_Q16(20, 100)               /* 0.20 V per mm/s */
#define SBW_VEL_KI   SBW_Q16(3, 1)                  /* 3.0 V per mm/s per second */
#define SBW_VEL_KD   SBW_Q16(5, 1000)               /* 0.005 */

/*
 * Slew rate limit on the rack position command. A hand wheel step must not become an
 * instantaneous rack jump. The mechanism, the tie rods, and the driver would all feel a
 * violent transient and the current spike could trip the over current monitor. Limiting
 * the position command rate turns a step into a ramp the actuator can physically follow.
 */
#define SBW_RACK_SLEW_MMPS       SBW_Q16(180, 1)     /* mm per second command rate cap */

/* Derivative low pass coefficient for the PID. Rejects sensor quantisation noise. */
#define SBW_PID_DFILT            SBW_Q16(15, 100)    /* 0.15 blend of new derivative */

/*
 * Hand wheel feedback synthesis. The feedback actuator has no mechanical link to the
 * road so we manufacture the steering feel. Return to centre grows with road wheel
 * angle, damping opposes hand wheel rate, and road feel scales with rack force. All
 * three oppose the driver so the torque pushes the wheel back toward centre.
 */
#define SBW_FB_TORQUE_MAX        SBW_Q16(8, 1)       /* Nm, plus or minus */
#define SBW_FB_RETURN_NM_PER_DEG SBW_Q16(15, 100)    /* 0.15 Nm per road wheel degree */
#define SBW_FB_DAMP_NM_PER_DPS   SBW_Q16(2, 1000)    /* 0.002 Nm per deg/s of hand wheel rate */
#define SBW_FB_FEEL_NM_PER_N     SBW_Q16(2, 10000)   /* 0.0002 Nm per N of rack force */
#define SBW_FB_KT_NM_PER_A       SBW_Q16(4, 10)      /* 0.4 Nm per A feedback motor constant */

/* Passive damping used in FAILSAFE. The feedback actuator resists motion only. */
#define SBW_FAILSAFE_FB_DAMP     SBW_Q16(3, 1000)    /* 0.003 Nm per deg/s */
/* Rack damping voltage in FAILSAFE. Opposes rack velocity to hold the rack gently. */
#define SBW_FAILSAFE_RACK_DAMP   SBW_Q16(3, 100)     /* 0.03 V per mm/s */

/*
 * Reduced authority in DEGRADED. Torque and current authority are cut in half so a
 * fault that still lets us steer does so with limited effort. Steering degrades, it does
 * not switch off, because a driver who suddenly loses assist is worse off than one with
 * reduced assist.
 */
#define SBW_DEGRADED_AUTHORITY   SBW_Q16(1, 2)       /* 0.5 scale */

/*
 * Safety thresholds and debounce counts. Debounce is measured in 1 kHz cycles. A single
 * noisy sample must never trip a steering fault, so each monitor must see the condition
 * persist before it latches.
 */
#define SBW_OC_LIMIT             SBW_Q16(180, 1)     /* A, rack over current threshold */
#define SBW_OC_DEBOUNCE          50u                 /* cycles, 50 ms of sustained over current */

#define SBW_POS_TOL              SBW_Q16(20, 1)      /* mm, plausibility tolerance */
#define SBW_POS_DEBOUNCE         100u                /* cycles, 100 ms of disagreement */

#define SBW_CMD_RATE_LIMIT       SBW_Q16(3000, 1)    /* deg/s, hand wheel command slew cap */
#define SBW_CMD_DEBOUNCE         20u                 /* cycles, 20 ms of excess slew */

#define SBW_RANGE_DEBOUNCE       10u                 /* cycles, 10 ms out of range */

#define SBW_WD_DEBOUNCE          5u                  /* missed kicks before the watchdog trips */

/* Self test duration before the ECU is allowed to leave SELFTEST for NORMAL. */
#define SBW_SELFTEST_CYCLES      10u

/*
 * Simple rack motor thermal model. Copper heating scales with current squared through
 * the winding resistance, and the housing sheds heat toward ambient. These constants are
 * only used to produce a plausible temperature for telemetry.
 */
#define SBW_THERMAL_AMBIENT_C    SBW_Q16(25, 1)      /* deg C soak temperature */
#define SBW_THERMAL_RISE_PER_A2  SBW_Q16(1, 2000)    /* deg C per A^2 per second */
#define SBW_THERMAL_COOL_PER_DEG SBW_Q16(2, 100)     /* 0.02 per second toward ambient */

/*
 * Modelled control loop utilisation. On real hardware this comes from a cycle counter or
 * a timer capture around the loop body. The host has no MCU cycle counter, so we report a
 * fixed modelled fraction of the 1 kHz period that the fixed work of the loop would cost.
 */
#define SBW_LOOP_UTIL_NOMINAL_PCT SBW_Q16(18, 1)     /* percent, modelled not measured */

#endif /* SBW_CONFIG_H */
