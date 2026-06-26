// test_sbw.cpp
//
// GoogleTest suite for the steer by wire firmware. The C headers are pulled in inside an
// extern "C" block so the C linkage is honoured. The tests exercise the fixed point math,
// the PID with its anti windup, the control law, the safety monitors and state machine,
// and determinism. A small plant model lives in the file so the closed loop tracking can
// be tested without the host runner.

#include <gtest/gtest.h>

extern "C" {
#include "sbw_fixed.h"
#include "sbw_config.h"
#include "sbw_pid.h"
#include "sbw_control.h"
#include "sbw_safety.h"
#include "sbw_ecu.h"
}

#include <cmath>

namespace {

constexpr float kDtUs = 1000.0f;

q16_t DtS() { return sbw_from_float(0.001f); }

// A simple second order rack plant so the control loop has something to track. It mirrors
// the host runner plant.
struct Plant {
    double pos = 0.0;
    double vel = 0.0;
    double last_current = 0.0;

    double Step(double voltage, double dt) {
        double current = (voltage - 0.02 * vel) / 0.5;
        double force = 60.0 * current;
        double accel = (force - 30.0 * vel - 5.0 * pos) / 6.0;
        vel += accel * dt;
        pos += vel * dt;
        if (pos > 80.0) { pos = 80.0; vel = 0.0; }
        if (pos < -80.0) { pos = -80.0; vel = 0.0; }
        last_current = current;
        return pos;
    }
};

// Drive a fresh safety monitor to NORMAL with clean inputs, kicking every step.
void DriveToNormal(sbw_safety_t* s) {
    sbw_safety_in_t in{};
    in.dt_s = DtS();
    for (int i = 0; i < 20; ++i) {
        sbw_safety_kick(s);
        sbw_safety_step(s, &in);
    }
    ASSERT_EQ(s->state, SBW_NORMAL);
    ASSERT_EQ(s->fault_code, SBW_FAULT_NONE);
}

}  // namespace

// ---------------------------------------------------------------------------
// Fixed point
// ---------------------------------------------------------------------------

TEST(Fixed, AddSaturates) {
    EXPECT_EQ(q16_add_sat(INT32_MAX, SBW_ONE), INT32_MAX);
    EXPECT_EQ(q16_add_sat(INT32_MIN, q16_neg(SBW_ONE)), INT32_MIN);
    EXPECT_EQ(q16_add_sat(SBW_ONE, SBW_ONE), 2 * SBW_ONE);
}

TEST(Fixed, SubSaturates) {
    EXPECT_EQ(q16_sub_sat(INT32_MIN, SBW_ONE), INT32_MIN);
    EXPECT_EQ(q16_sub_sat(INT32_MAX, q16_neg(SBW_ONE)), INT32_MAX);
    EXPECT_EQ(q16_sub_sat(3 * SBW_ONE, SBW_ONE), 2 * SBW_ONE);
}

TEST(Fixed, MulUses64BitAndSaturates) {
    // 40000.0 times 40000.0 overflows int32 in Q16.16, so it must saturate not wrap.
    q16_t big = sbw_from_int(40000);
    EXPECT_EQ(q16_mul_sat(big, big), INT32_MAX);
    EXPECT_EQ(q16_mul_sat(big, q16_neg(big)), INT32_MIN);
    // A normal product is exact. 2.0 times 3.0 is 6.0.
    EXPECT_EQ(q16_mul_sat(sbw_from_int(2), sbw_from_int(3)), sbw_from_int(6));
}

TEST(Fixed, DivByZeroSaturatesInsteadOfTrapping) {
    EXPECT_EQ(q16_div_sat(SBW_ONE, 0), INT32_MAX);
    EXPECT_EQ(q16_div_sat(q16_neg(SBW_ONE), 0), INT32_MIN);
    EXPECT_EQ(q16_div_sat(0, 0), 0);
    // A normal quotient is close to exact. 6.0 divided by 2.0 is 3.0.
    EXPECT_EQ(q16_div_sat(sbw_from_int(6), sbw_from_int(2)), sbw_from_int(3));
}

TEST(Fixed, FloatRoundTripWithinOneLsb) {
    const float lsb = 1.0f / 65536.0f;
    const float samples[] = {0.0f, 1.0f, -1.0f, 3.14159f, -12.5f, 44.999f, -0.001f};
    for (float v : samples) {
        float back = sbw_to_float(sbw_from_float(v));
        EXPECT_LE(std::fabs(back - v), lsb) << "value " << v;
    }
}

TEST(Fixed, AbsSaturatesIntMin) {
    EXPECT_EQ(q16_abs_sat(INT32_MIN), INT32_MAX);
    EXPECT_EQ(q16_abs_sat(q16_neg(SBW_ONE)), SBW_ONE);
}

// ---------------------------------------------------------------------------
// PID
// ---------------------------------------------------------------------------

TEST(Pid, ZeroErrorGivesZeroOutput) {
    sbw_pid_t pid;
    sbw_pid_init(&pid, SBW_Q16(2, 1), SBW_Q16(1, 1), SBW_Q16(1, 10),
                 sbw_from_int(-10), sbw_from_int(10));
    q16_t out = 0;
    for (int i = 0; i < 100; ++i) {
        out = sbw_pid_update(&pid, 0, DtS());
    }
    EXPECT_EQ(out, 0);
}

TEST(Pid, StepErrorSaturatesAtLimitNoOvershoot) {
    sbw_pid_t pid;
    q16_t lim = sbw_from_int(10);
    sbw_pid_init(&pid, SBW_Q16(5, 1), SBW_Q16(20, 1), 0, q16_neg(lim), lim);
    q16_t out = 0;
    for (int i = 0; i < 500; ++i) {
        out = sbw_pid_update(&pid, sbw_from_int(50), DtS());
        EXPECT_LE(out, lim);   // never past the rail
    }
    EXPECT_EQ(out, lim);       // and it does reach it
}

TEST(Pid, AntiWindupRecoversFasterThanNaive) {
    q16_t lim = sbw_from_int(10);
    q16_t kp = SBW_Q16(1, 1);
    q16_t ki = SBW_Q16(40, 1);
    q16_t dt = DtS();

    sbw_pid_t pid;
    sbw_pid_init(&pid, kp, ki, 0, q16_neg(lim), lim);

    // A naive integrator with no clamp and no conditional integration for comparison.
    q16_t naive_integ = 0;
    auto naive_update = [&](q16_t err) -> q16_t {
        naive_integ = q16_add_sat(naive_integ, q16_mul_sat(ki, q16_mul_sat(err, dt)));
        q16_t o = q16_add_sat(q16_mul_sat(kp, err), naive_integ);
        return q16_clamp(o, q16_neg(lim), lim);
    };

    // Hold both outputs saturated high for a long time with a large positive error.
    for (int i = 0; i < 2000; ++i) {
        sbw_pid_update(&pid, sbw_from_int(50), dt);
        naive_update(sbw_from_int(50));
    }

    // The anti windup integrator stays bounded to the output range. The naive one has
    // wound far past it.
    EXPECT_LE(pid.integ, lim);
    EXPECT_GT(naive_integ, lim);

    // Reverse the error and count steps until each output crosses back below zero.
    int aw_steps = -1;
    int naive_steps = -1;
    for (int i = 0; i < 5000; ++i) {
        q16_t a = sbw_pid_update(&pid, sbw_from_int(-50), dt);
        q16_t n = naive_update(sbw_from_int(-50));
        if (aw_steps < 0 && a <= 0) aw_steps = i;
        if (naive_steps < 0 && n <= 0) naive_steps = i;
    }
    ASSERT_GE(aw_steps, 0);
    ASSERT_GE(naive_steps, 0);
    EXPECT_LT(aw_steps, naive_steps);
}

// ---------------------------------------------------------------------------
// Control
// ---------------------------------------------------------------------------

TEST(Control, HigherSpeedIsMoreDirect) {
    q16_t low = sbw_steering_ratio(sbw_from_int(0));
    q16_t high = sbw_steering_ratio(sbw_from_int(200));
    // A more direct ratio is a smaller number.
    EXPECT_LT(high, low);
    EXPECT_NEAR(sbw_to_float(low), 18.0f, 0.1f);
    EXPECT_NEAR(sbw_to_float(high), 12.0f, 0.1f);
}

TEST(Control, SlewLimitCapsRackCommandRate) {
    sbw_control_t c;
    sbw_control_init(&c);
    sbw_control_in_t in{};
    in.handwheel_angle_deg = sbw_from_int(180);   // a large hand wheel step
    in.vehicle_speed_kmh = sbw_from_int(30);
    in.dt_s = DtS();
    in.authority = SBW_ONE;
    in.failsafe = false;
    in.rack_pos_mm = 0;

    sbw_control_out_t out{};
    sbw_control_step(&c, &in, &out);

    // One step can move the rack command by at most slew times dt.
    q16_t max_step = q16_mul_sat(SBW_RACK_SLEW_MMPS, DtS());
    EXPECT_LE(q16_abs_sat(out.rack_pos_cmd_mm), max_step + 2);
    EXPECT_GT(out.rack_pos_cmd_mm, 0);   // it did start moving toward the target
}

TEST(Control, HandwheelTorqueOpposesDisplacement) {
    sbw_control_t c;
    sbw_control_init(&c);
    sbw_control_in_t in{};
    in.vehicle_speed_kmh = sbw_from_int(0);
    in.dt_s = DtS();
    in.authority = SBW_ONE;
    in.failsafe = false;

    in.handwheel_angle_deg = sbw_from_int(90);
    sbw_control_out_t out{};
    sbw_control_step(&c, &in, &out);
    EXPECT_LT(out.handwheel_torque_nm, 0);   // positive displacement, negative torque

    sbw_control_init(&c);
    in.handwheel_angle_deg = sbw_from_int(-90);
    sbw_control_step(&c, &in, &out);
    EXPECT_GT(out.handwheel_torque_nm, 0);   // negative displacement, positive torque
}

TEST(Control, TracksSlowCommandToSmallSteadyStateError) {
    sbw_ecu_t ecu;
    sbw_ecu_init(&ecu);
    Plant plant;

    sbw_sensors_t s{};
    s.vehicle_speed_kmh = 30.0f;
    s.handwheel_angle_deg = 90.0f;   // constant slow command

    sbw_commands_t cmd{};
    sbw_telemetry_t tlm{};

    for (int i = 0; i < 4000; ++i) {   // four seconds to settle
        s.measured_rack_pos_mm = static_cast<float>(plant.pos);
        s.measured_rack_current_a = static_cast<float>(plant.last_current);
        sbw_ecu_step(&ecu, &s, kDtUs, &cmd, &tlm);
        plant.Step(cmd.rack_motor_voltage_v, 0.001);
    }
    ASSERT_EQ(tlm.state, SBW_NORMAL);
    EXPECT_NEAR(tlm.road_wheel_angle_meas_deg, tlm.road_wheel_angle_cmd_deg, 0.5f);
}

// ---------------------------------------------------------------------------
// Safety
// ---------------------------------------------------------------------------

TEST(Safety, OverCurrentLatchesOnlyItsBitAndFailsafe) {
    sbw_safety_t s;
    sbw_safety_init(&s);
    DriveToNormal(&s);

    sbw_safety_in_t in{};
    in.dt_s = DtS();
    in.rack_current_a = sbw_from_int(195);   // above 180, still within the 200 sensor range
    for (unsigned i = 0; i < SBW_OC_DEBOUNCE + 2; ++i) {
        sbw_safety_kick(&s);
        sbw_safety_step(&s, &in);
    }
    EXPECT_EQ(s.fault_code, SBW_FAULT_RACK_OVERCURRENT);
    EXPECT_EQ(s.state, SBW_FAILSAFE);   // over current is severe
}

TEST(Safety, SensorRangeLatchesOnlyItsBitAndDegrades) {
    sbw_safety_t s;
    sbw_safety_init(&s);
    DriveToNormal(&s);

    sbw_safety_in_t in{};
    in.dt_s = DtS();
    in.handwheel_rate_dps = sbw_from_int(2000);   // beyond the 1200 dps range
    for (unsigned i = 0; i < SBW_RANGE_DEBOUNCE + 2; ++i) {
        sbw_safety_kick(&s);
        sbw_safety_step(&s, &in);
    }
    EXPECT_EQ(s.fault_code, SBW_FAULT_SENSOR_RANGE);
    EXPECT_EQ(s.state, SBW_DEGRADED);
    // Authority is cut in DEGRADED.
    EXPECT_EQ(sbw_state_authority(SBW_DEGRADED), SBW_DEGRADED_AUTHORITY);
    EXPECT_LT(sbw_state_authority(SBW_DEGRADED), sbw_state_authority(SBW_NORMAL));
}

TEST(Safety, CommandRateLatchesOnlyItsBit) {
    sbw_safety_t s;
    sbw_safety_init(&s);
    DriveToNormal(&s);

    sbw_safety_in_t in{};
    in.dt_s = DtS();
    for (unsigned i = 0; i < SBW_CMD_DEBOUNCE + 2; ++i) {
        // A large discontinuity in the command angle every step.
        in.handwheel_angle_deg = (i % 2 == 0) ? sbw_from_int(0) : sbw_from_int(100);
        sbw_safety_kick(&s);
        sbw_safety_step(&s, &in);
    }
    EXPECT_EQ(s.fault_code, SBW_FAULT_CMD_RATE);
    EXPECT_EQ(s.state, SBW_DEGRADED);
}

TEST(Safety, RackPositionImplausibleLatchesOnlyItsBit) {
    sbw_safety_t s;
    sbw_safety_init(&s);
    DriveToNormal(&s);

    sbw_safety_in_t in{};
    in.dt_s = DtS();
    in.rack_pos_mm = 0;                          // rack is stuck at zero
    in.rack_vel_cmd_mms = sbw_from_int(100);     // but we keep commanding motion
    for (int i = 0; i < 600; ++i) {
        sbw_safety_kick(&s);
        sbw_safety_step(&s, &in);
    }
    EXPECT_EQ(s.fault_code, SBW_FAULT_RACK_POS_IMPLAUSIBLE);
    EXPECT_EQ(s.state, SBW_DEGRADED);
}

TEST(Safety, WatchdogLatchesWhenNotKickedAndFailsafe) {
    sbw_safety_t s;
    sbw_safety_init(&s);
    DriveToNormal(&s);

    sbw_safety_in_t in{};
    in.dt_s = DtS();
    for (unsigned i = 0; i < SBW_WD_DEBOUNCE + 2; ++i) {
        // Deliberately do not kick the watchdog.
        sbw_safety_step(&s, &in);
    }
    EXPECT_EQ(s.fault_code, SBW_FAULT_WATCHDOG);
    EXPECT_EQ(s.state, SBW_FAILSAFE);   // watchdog is severe
}

TEST(Safety, DebounceIgnoresSingleSampleButLatchesConsecutive) {
    sbw_safety_t s;
    sbw_safety_init(&s);
    DriveToNormal(&s);

    sbw_safety_in_t in{};
    in.dt_s = DtS();

    // One bad over current sample surrounded by good ones does not latch.
    in.rack_current_a = sbw_from_int(195);
    sbw_safety_kick(&s);
    sbw_safety_step(&s, &in);
    in.rack_current_a = 0;
    sbw_safety_kick(&s);
    sbw_safety_step(&s, &in);
    EXPECT_EQ(s.fault_code, SBW_FAULT_NONE);

    // A run of consecutive bad samples does latch.
    in.rack_current_a = sbw_from_int(195);
    for (unsigned i = 0; i < SBW_OC_DEBOUNCE + 2; ++i) {
        sbw_safety_kick(&s);
        sbw_safety_step(&s, &in);
    }
    EXPECT_NE(s.fault_code & SBW_FAULT_RACK_OVERCURRENT, 0);
}

TEST(Safety, FailsafeHoldsRackAndGivesPassiveDamping) {
    sbw_control_t c;
    sbw_control_init(&c);

    sbw_control_in_t in{};
    in.dt_s = DtS();
    in.authority = 0;
    in.failsafe = true;
    in.handwheel_angle_deg = sbw_from_int(90);   // driver is displaced
    in.handwheel_rate_dps = sbw_from_int(50);    // and moving the wheel
    in.rack_pos_mm = 0;                          // rack is at rest, no measured motion

    sbw_control_out_t out{};
    sbw_control_step(&c, &in, &out);

    // The feedback torque is passive damping only, so it opposes the hand wheel rate and
    // is far smaller than a full return to centre torque at this displacement.
    EXPECT_LT(out.handwheel_torque_nm, 0);
    q16_t rtc_magnitude = q16_mul_sat(SBW_FB_RETURN_NM_PER_DEG, sbw_from_int(5));
    EXPECT_LT(q16_abs_sat(out.handwheel_torque_nm), rtc_magnitude);

    // With the rack at rest the hold voltage is zero, the rack is not driven to a target.
    EXPECT_EQ(out.rack_voltage_v, 0);
}

// ---------------------------------------------------------------------------
// Determinism
// ---------------------------------------------------------------------------

TEST(Determinism, IdenticalInputsGiveIdenticalOutputs) {
    sbw_ecu_t a, b;
    sbw_ecu_init(&a);
    sbw_ecu_init(&b);
    Plant pa, pb;

    for (int i = 0; i < 3000; ++i) {
        float angle = 120.0f * std::sin(0.01f * static_cast<float>(i));

        sbw_sensors_t sa{}, sb{};
        sa.vehicle_speed_kmh = sb.vehicle_speed_kmh = 40.0f;
        sa.handwheel_angle_deg = sb.handwheel_angle_deg = angle;
        sa.measured_rack_pos_mm = static_cast<float>(pa.pos);
        sb.measured_rack_pos_mm = static_cast<float>(pb.pos);
        sa.measured_rack_current_a = static_cast<float>(pa.last_current);
        sb.measured_rack_current_a = static_cast<float>(pb.last_current);

        sbw_commands_t ca{}, cb{};
        sbw_telemetry_t ta{}, tb{};
        sbw_ecu_step(&a, &sa, kDtUs, &ca, &ta);
        sbw_ecu_step(&b, &sb, kDtUs, &cb, &tb);

        ASSERT_EQ(ca.rack_motor_voltage_v, cb.rack_motor_voltage_v) << "step " << i;
        ASSERT_EQ(ca.handwheel_motor_torque_nm, cb.handwheel_motor_torque_nm) << "step " << i;
        ASSERT_EQ(ta.state, tb.state);
        ASSERT_EQ(ta.fault_code, tb.fault_code);

        pa.Step(ca.rack_motor_voltage_v, 0.001);
        pb.Step(cb.rack_motor_voltage_v, 0.001);
    }
}
