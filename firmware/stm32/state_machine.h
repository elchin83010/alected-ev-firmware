#ifndef STATE_MACHINE_H
#define STATE_MACHINE_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    STATE_SAFE = 0,
    STATE_READY,
    STATE_DRIVE,
    STATE_FAULT
} VehicleState;

typedef enum {
    FAULT_NONE        = 0U,
    FAULT_THROTTLE    = (1U << 0),
    FAULT_OVERCURRENT = (1U << 1),
    FAULT_OVERTEMP    = (1U << 2),
    FAULT_GATE_DRIVER = (1U << 3),
    FAULT_SENSOR_LOSS = (1U << 4),
    FAULT_TIMING      = (1U << 5),
    FAULT_INTERNAL    = (1U << 6)
} FaultFlags;

typedef struct {
    /* TODO (Electronics Group 4): confirm the zero-throttle threshold and cycle timing */
    float throttle_zero_thresh_pct;
    uint32_t throttle_zero_confirm_ms;
    uint32_t max_step_dt_ms;      /* protection against a stalled loop or one tick standing in for 100 ms */

    /* TODO (Electronics Group 1, 2, 4): confirm the derating and emergency cutoff thresholds */
    float current_derate_start_a;
    float current_crit_a;
    float temp_derate_start_c;
    float temp_crit_c;
} StateMachineConfig;

typedef struct {
    uint32_t dt_ms;          /* time since the previous call, ms */
    bool arm_button;         /* ARM button (edge-triggered) */
    bool deadman_active;     /* dead-man pedal/button is held */
    bool brake_active;       /* brake is active */
    bool sensors_valid;      /* all required sensors are valid */
    float throttle_pct;      /* 0.0 .. 100.0 % */
    float bus_current_a;     /* measured current, A (for derating and protection) */
    float max_temp_c;        /* maximum motor/inverter temperature, °C */
    uint32_t active_faults;  /* external critical faults (DRV8353 nFAULT, Hall, etc.) */
    bool fault_ack_button;   /* reset FAULT (edge-triggered) */
} VehicleInputs;

typedef struct {
    VehicleState state;
    bool motor_permit;       /* permission to apply torque */
    float motor_cmd_pct;     /* 0.0 .. 100.0 %, strictly 0 outside DRIVE */
    float derating_factor;   /* 0.0 .. 1.0 (1.0 = no power limit) */
    uint32_t latched_faults; /* accumulated fault bitmask */
} VehicleOutputs;

typedef struct {
    uint32_t magic;          /* marker of valid initialization via sm_init */
    StateMachineConfig cfg;
    VehicleState state;
    uint32_t latched_faults;
    uint32_t zero_throttle_ms;
    bool prev_arm_button;
    bool prev_deadman_active;
    bool prev_fault_ack_button;
} StateMachine;

StateMachineConfig sm_default_config(void);
bool sm_config_is_valid(const StateMachineConfig *cfg);

/* Returns false for NULL or an invalid configuration (transitions sm to FAULT) */
bool sm_init(StateMachine *sm, const StateMachineConfig *cfg);
VehicleOutputs sm_step(StateMachine *sm, const VehicleInputs *in);
const char *sm_state_name(VehicleState state);

#endif /* STATE_MACHINE_H */