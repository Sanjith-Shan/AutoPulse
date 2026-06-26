/*
 * sbw_sim_main.c
 *
 * Standalone host runner. It closes the steer by wire loop against a simple second order
 * rack plant, feeds a driver steering profile, steps the ECU at 1 kHz, and prints a CSV
 * trace. It is a demonstration and a manual integration test, so unlike the firmware it is
 * free to use stdio and the math library.
 *
 * The plant is a lumped mass, damping, and centering spring driven by a motor. The motor
 * turns commanded voltage into current through the winding resistance and back emf, and
 * current into rack force through the torque constant and mechanism ratio. It is not a
 * high fidelity model, it exists only to give the controller something to track and to let
 * an injected fault drive the safety state machine.
 */
#include "sbw_ecu.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

/* M_PI is not part of the C standard and a strict -std=c11 build hides it on glibc
 * even though it appears on some other platforms. Defining it here keeps the host
 * runner portable without relaxing the standard the firmware is held to. */
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* Plant parameters. Chosen for a stable well damped rack, not for physical exactness. */
#define PLANT_R          0.5     /* ohm, winding resistance */
#define PLANT_KE         0.02    /* V per mm/s, back emf */
#define PLANT_KT_FORCE   60.0    /* N per A, matches the ECU force estimate */
#define PLANT_MASS       6.0     /* effective inertia, N per (mm/s^2) */
#define PLANT_DAMPING    30.0    /* N per mm/s */
#define PLANT_CENTERING  5.0     /* N per mm, tie rod and caster self centering */
#define RACK_TRAVEL_MM   80.0

typedef struct {
    double pos_mm;
    double vel_mms;
} plant_t;

static double plant_step(plant_t *p, double voltage_v, double dt_s, double *current_out)
{
    double current = (voltage_v - PLANT_KE * p->vel_mms) / PLANT_R;
    double force = PLANT_KT_FORCE * current;
    double accel = (force - PLANT_DAMPING * p->vel_mms - PLANT_CENTERING * p->pos_mm)
                   / PLANT_MASS;
    p->vel_mms += accel * dt_s;
    p->pos_mm += p->vel_mms * dt_s;
    if (p->pos_mm > RACK_TRAVEL_MM) {
        p->pos_mm = RACK_TRAVEL_MM;
        p->vel_mms = 0.0;
    } else if (p->pos_mm < -RACK_TRAVEL_MM) {
        p->pos_mm = -RACK_TRAVEL_MM;
        p->vel_mms = 0.0;
    }
    *current_out = current;
    return p->pos_mm;
}

/* Driver hand wheel angle command for a given profile at time t. */
static double driver_angle(const char *profile, double t, double duration)
{
    if (strcmp(profile, "center") == 0) {
        return 0.0;
    }
    if (strcmp(profile, "step") == 0) {
        return (t >= 0.5) ? 180.0 : 0.0;
    }
    if (strcmp(profile, "sine") == 0) {
        return 120.0 * sin(2.0 * M_PI * 0.5 * t);
    }
    /* sweep. A sine whose frequency rises linearly from 0.2 Hz to 1.5 Hz. */
    double f0 = 0.2;
    double f1 = 1.5;
    double k = (f1 - f0) / (duration > 0.0 ? duration : 1.0);
    double phase = 2.0 * M_PI * (f0 * t + 0.5 * k * t * t);
    return 90.0 * sin(phase);
}

static const char *state_name(uint8_t s)
{
    switch (s) {
    case 0: return "INIT";
    case 1: return "SELFTEST";
    case 2: return "NORMAL";
    case 3: return "DEGRADED";
    case 4: return "FAILSAFE";
    default: return "UNKNOWN";
    }
}

int main(int argc, char **argv)
{
    double duration = 5.0;
    const char *profile = "sweep";
    int inject_fault = 0;

    for (int i = 1; i < argc; ++i) {
        if (strcmp(argv[i], "--duration") == 0 && i + 1 < argc) {
            duration = atof(argv[++i]);
        } else if (strcmp(argv[i], "--profile") == 0 && i + 1 < argc) {
            profile = argv[++i];
        } else if (strcmp(argv[i], "--inject-fault") == 0) {
            inject_fault = 1;
        } else {
            fprintf(stderr, "usage: %s [--duration s] [--profile center|step|sine|sweep] "
                            "[--inject-fault]\n", argv[0]);
            return 2;
        }
    }

    sbw_ecu_t ecu;
    sbw_ecu_init(&ecu);

    plant_t plant = {0.0, 0.0};

    const double dt_s = 0.001;
    const double dt_us = 1000.0;
    const double speed_kmh = 50.0;

    /* Inject the current sensor fault in a window in the second half of the run. */
    double fault_start = duration * 0.5;
    double fault_end = duration;

    double prev_angle = 0.0;
    double sensed_current = 0.0;

    printf("t_s,handwheel_deg,speed_kmh,rw_cmd_deg,rw_meas_deg,rack_pos_mm,"
           "voltage_v,current_a,rack_force_n,hw_torque_nm,util_pct,state,fault\n");

    long steps = (long)(duration / dt_s);
    int fault_announced = 0;

    for (long n = 0; n <= steps; ++n) {
        double t = (double)n * dt_s;

        double angle = driver_angle(profile, t, duration);
        double rate = (angle - prev_angle) / dt_s;
        prev_angle = angle;

        /* The current the ECU sees. Normally the plant current, forced high during a fault. */
        double reported_current = sensed_current;
        if (inject_fault && t >= fault_start && t < fault_end) {
            reported_current = 195.0;   /* above the 180 A over current limit */
        }

        sbw_sensors_t sensors;
        sensors.handwheel_angle_deg = (float)angle;
        sensors.handwheel_rate_dps = (float)rate;
        sensors.vehicle_speed_kmh = (float)speed_kmh;
        sensors.measured_rack_pos_mm = (float)plant.pos_mm;
        sensors.measured_rack_current_a = (float)reported_current;
        sensors.lateral_accel_mps2 = 0.0f;

        sbw_commands_t cmd;
        sbw_telemetry_t tlm;
        sbw_ecu_step(&ecu, &sensors, (float)dt_us, &cmd, &tlm);

        /* Drive the plant with the commanded voltage and read back the real current. */
        double icur = 0.0;
        plant_step(&plant, (double)cmd.rack_motor_voltage_v, dt_s, &icur);
        sensed_current = icur;

        if (inject_fault && !fault_announced && tlm.fault_code != 0) {
            fprintf(stderr, "# fault latched at t=%.3f state=%s fault=0x%02X\n",
                    t, state_name(tlm.state), tlm.fault_code);
            fault_announced = 1;
        }

        /* Decimate the trace to 100 Hz so the CSV stays readable. */
        if ((n % 10) == 0) {
            printf("%.3f,%.3f,%.1f,%.4f,%.4f,%.4f,%.4f,%.4f,%.1f,%.4f,%.1f,%u,0x%02X\n",
                   t, angle, speed_kmh,
                   (double)tlm.road_wheel_angle_cmd_deg,
                   (double)tlm.road_wheel_angle_meas_deg,
                   (double)tlm.rack_position_mm,
                   (double)cmd.rack_motor_voltage_v,
                   (double)tlm.rack_motor_current_a,
                   (double)tlm.rack_force_n,
                   (double)tlm.handwheel_torque_nm,
                   (double)tlm.control_loop_util_pct,
                   (unsigned)tlm.state,
                   (unsigned)tlm.fault_code);
        }
    }

    return 0;
}
