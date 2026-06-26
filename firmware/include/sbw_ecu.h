/*
 * sbw_ecu.h
 *
 * The public interface that the C++ simulator and the host runner both use. The boundary
 * is SI float for testability. The float is converted to fixed point on entry and back to
 * float on exit, so the conversion is isolated at the edge and the control law itself
 * stays entirely in Q16.16.
 *
 * The ecu struct is exposed in full so the caller can allocate it on the stack. There is
 * no malloc anywhere in the module and there is no global mutable state, so any number of
 * ECUs can run side by side and each one is reentrant given its own struct.
 */
#ifndef SBW_ECU_H
#define SBW_ECU_H

#include "sbw_fixed.h"
#include "sbw_control.h"
#include "sbw_safety.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float handwheel_angle_deg;      /* driver command from the steering column */
    float handwheel_rate_dps;       /* hand wheel angular rate */
    float vehicle_speed_kmh;
    float measured_rack_pos_mm;     /* rack position sensor */
    float measured_rack_current_a;  /* rack motor current sensor */
    float lateral_accel_mps2;       /* used for road feel */
} sbw_sensors_t;

typedef struct {
    float rack_motor_voltage_v;
    float handwheel_motor_torque_nm;
} sbw_commands_t;

typedef struct {
    float road_wheel_angle_cmd_deg;   /* maps to DBC RoadWheelAngleCmd */
    float road_wheel_angle_meas_deg;  /* maps to DBC RoadWheelAngleMeas */
    float rack_force_n;               /* maps to DBC RackForce */
    float handwheel_torque_nm;        /* maps to DBC HandwheelTorque */
    float rack_motor_current_a;       /* maps to DBC RackMotorCurrent */
    float rack_motor_temp_c;          /* maps to DBC RackMotorTemp */
    float feedback_motor_current_a;   /* maps to DBC FeedbackMotorCurrent */
    float rack_position_mm;           /* maps to DBC RackPosition */
    float control_loop_util_pct;      /* maps to DBC ControlLoopUtil, modelled estimate */
    uint8_t state;                    /* sbw_state_t, maps to DBC SbwState */
    uint8_t fault_code;               /* bit field, maps to DBC SbwFaultCode */
} sbw_telemetry_t;

/* Full struct is public so the caller allocates it. Treat the fields as private. */
typedef struct sbw_ecu {
    sbw_control_t control;
    sbw_safety_t  safety;
    q16_t rack_motor_temp_c;   /* thermal model state */
    uint32_t step_count;
} sbw_ecu_t;

/* Reset all state to a cold start. Leaves the ECU in SBW_INIT. */
void sbw_ecu_init(sbw_ecu_t *ecu);

/*
 * Advance the ECU one control step. dt_us is the loop period in microseconds, normally
 * 1000. The call runs the control law first and then the safety monitor, fills out with
 * the actuator commands, and fills tlm with the CAN telemetry. Safe to call at 1 kHz
 * forever with no allocation and no unbounded state growth.
 */
void sbw_ecu_step(sbw_ecu_t *ecu, const sbw_sensors_t *in, float dt_us,
                  sbw_commands_t *out, sbw_telemetry_t *tlm);

#ifdef __cplusplus
}
#endif

#endif /* SBW_ECU_H */
