#include "state_machine.h"

#include <math.h>
#include <stddef.h>

#define SM_INIT_MAGIC 0xA1EC7ED1U

static bool is_finite_f(float x) {
    return isfinite(x) != 0;
}

static float clamp_f(float val, float lo, float hi) {
    if (!is_finite_f(val) || val < lo) {
        return lo;
    }
    if (val > hi) {
        return hi;
    }
    return val;
}

static float linear_derating(float value, float start, float crit) {
    if (!is_finite_f(value) || value >= crit) {
        return 0.0f;
    }
    if (value <= start) {
        return 1.0f;
    }
    return clamp_f((crit - value) / (crit - start), 0.0f, 1.0f);
}

static VehicleOutputs make_failsafe_output(VehicleState state, uint32_t faults) {
    VehicleOutputs out;
    out.state = state;
    out.motor_permit = false;
    out.motor_cmd_pct = 0.0f;
    out.derating_factor = 0.0f;
    out.latched_faults = faults;
    return out;
}

StateMachineConfig sm_default_config(void) {
    StateMachineConfig cfg = {
        /* TODO: confirm thresholds and timing with Electronics Groups 1, 2, and 4 */
        .throttle_zero_thresh_pct = 2.0f,
        .throttle_zero_confirm_ms = 100U,
        .max_step_dt_ms = 50U,          /* at least 2 valid steps to confirm 100 ms */
        .current_derate_start_a = 35.0f,
        .current_crit_a = 50.0f,
        .temp_derate_start_c = 65.0f,
        .temp_crit_c = 80.0f
    };
    return cfg;
}

bool sm_config_is_valid(const StateMachineConfig *cfg) {
    if (cfg == NULL) {
        return false;
    }
    if (!is_finite_f(cfg->throttle_zero_thresh_pct) ||
        !is_finite_f(cfg->current_derate_start_a) ||
        !is_finite_f(cfg->current_crit_a) ||
        !is_finite_f(cfg->temp_derate_start_c) ||
        !is_finite_f(cfg->temp_crit_c)) {
        return false;
    }
    if (!(cfg->throttle_zero_thresh_pct >= 0.0f &&
          cfg->throttle_zero_thresh_pct < 50.0f)) {
        return false;
    }
    if (cfg->throttle_zero_confirm_ms == 0U || cfg->max_step_dt_ms == 0U) {
        return false;
    }
    if (!(cfg->current_derate_start_a > 0.0f) ||
        !(cfg->current_derate_start_a < cfg->current_crit_a)) {
        return false;
    }
    if (!(cfg->temp_derate_start_c < cfg->temp_crit_c)) {
        return false;
    }
    return true;
}

bool sm_init(StateMachine *sm, const StateMachineConfig *cfg) {
    if (sm == NULL) {
        return false;
    }

    sm->state = STATE_SAFE;
    sm->latched_faults = FAULT_NONE;
    sm->zero_throttle_ms = 0U;
    /* Start as true so buttons held at power-on are not treated as new presses */
    sm->prev_arm_button = true;
    sm->prev_deadman_active = true;
    sm->prev_fault_ack_button = true;

    if (!sm_config_is_valid(cfg)) {
        sm->magic = 0U;
        sm->state = STATE_FAULT;
        sm->latched_faults = FAULT_INTERNAL;
        return false;
    }

    sm->cfg = *cfg;
    sm->magic = SM_INIT_MAGIC;
    return true;
}

VehicleOutputs sm_step(StateMachine *sm, const VehicleInputs *in) {
    if (sm == NULL || in == NULL) {
        return make_failsafe_output(STATE_FAULT, FAULT_INTERNAL);
    }

    if (sm->magic != SM_INIT_MAGIC || !sm_config_is_valid(&sm->cfg)) {
        sm->state = STATE_FAULT;
        sm->latched_faults |= FAULT_INTERNAL;
        return make_failsafe_output(STATE_FAULT, sm->latched_faults);
    }

    /* 1. Update edge detectors on every step */
    bool arm_rising = in->arm_button && !sm->prev_arm_button;
    bool deadman_rising = in->deadman_active && !sm->prev_deadman_active;
    bool ack_rising = in->fault_ack_button && !sm->prev_fault_ack_button;

    sm->prev_arm_button = in->arm_button;
    sm->prev_deadman_active = in->deadman_active;
    sm->prev_fault_ack_button = in->fault_ack_button;

    /* 2. Validate inputs and collect critical faults */
    uint32_t faults = in->active_faults;
    bool sensors_ok = in->sensors_valid;

    if (in->dt_ms > sm->cfg.max_step_dt_ms) {
        faults |= FAULT_TIMING;
    }

    bool throttle_in_bounds = is_finite_f(in->throttle_pct) &&
                              in->throttle_pct >= 0.0f &&
                              in->throttle_pct <= 100.0f;
    if (!throttle_in_bounds) {
        sensors_ok = false;
        if (in->sensors_valid) {
            faults |= FAULT_THROTTLE;
        }
    }

    if (sensors_ok) {
        if (!is_finite_f(in->bus_current_a) || !is_finite_f(in->max_temp_c)) {
            sensors_ok = false;
            faults |= FAULT_SENSOR_LOSS;
        } else {
            if (fabsf(in->bus_current_a) >= sm->cfg.current_crit_a) {
                faults |= FAULT_OVERCURRENT;
            }
            if (in->max_temp_c >= sm->cfg.temp_crit_c) {
                faults |= FAULT_OVERTEMP;
            }
        }
    }

    /* 3. Zero-throttle confirmation timer (without risking uint32_t overflow) */
    if (sensors_ok &&
        in->dt_ms > 0U &&
        in->dt_ms <= sm->cfg.max_step_dt_ms &&
        in->throttle_pct <= sm->cfg.throttle_zero_thresh_pct) {
        uint32_t rem = sm->cfg.throttle_zero_confirm_ms - sm->zero_throttle_ms;
        sm->zero_throttle_ms += (in->dt_ms < rem) ? in->dt_ms : rem;
    } else {
        sm->zero_throttle_ms = 0U;
    }

    bool throttle_confirmed_zero =
        (sm->zero_throttle_ms >= sm->cfg.throttle_zero_confirm_ms);

    /* 4. State machine transitions */
    if (faults != FAULT_NONE) {
        sm->latched_faults |= faults;
        sm->state = STATE_FAULT;
        sm->zero_throttle_ms = 0U;
    } else {
        switch (sm->state) {
            case STATE_SAFE:
                /* Do not allow arming if the dead-man is already held or stuck */
                if (sensors_ok &&
                    !in->brake_active &&
                    !in->deadman_active &&
                    throttle_confirmed_zero &&
                    arm_rising) {
                    sm->state = STATE_READY;
                }
                break;

            case STATE_READY:
                if (!sensors_ok || in->brake_active) {
                    sm->state = STATE_SAFE;
                    sm->zero_throttle_ms = 0U;
                } else if (deadman_rising) {
                    if (throttle_confirmed_zero) {
                        sm->state = STATE_DRIVE;
                    } else {
                        /* Pressing the dead-man with throttle applied returns to SAFE */
                        sm->state = STATE_SAFE;
                        sm->zero_throttle_ms = 0U;
                    }
                }
                break;

            case STATE_DRIVE:
                if (!sensors_ok) {
                    /* Sensor loss while driving latches FAULT */
                    sm->latched_faults |= FAULT_SENSOR_LOSS;
                    sm->state = STATE_FAULT;
                    sm->zero_throttle_ms = 0U;
                } else if (!in->deadman_active || in->brake_active) {
                    sm->state = STATE_SAFE;
                    sm->zero_throttle_ms = 0U;
                }
                break;

            case STATE_FAULT:
                /* The cause is gone (faults == 0) and the operator explicitly acknowledged the reset */
                if (ack_rising) {
                    sm->latched_faults = FAULT_NONE;
                    sm->state = STATE_SAFE;
                    sm->zero_throttle_ms = 0U;
                }
                break;

            default:
                /* Protect against a corrupted enum value in RAM */
                sm->latched_faults |= FAULT_INTERNAL;
                sm->state = STATE_FAULT;
                sm->zero_throttle_ms = 0U;
                break;
        }
    }

    /* 5. Calculate derating and the safe output signal */
    float derating = 0.0f;
    if (sensors_ok && sm->state != STATE_FAULT) {
        float scale_i = linear_derating(fabsf(in->bus_current_a),
                                        sm->cfg.current_derate_start_a,
                                        sm->cfg.current_crit_a);
        float scale_t = linear_derating(in->max_temp_c,
                                        sm->cfg.temp_derate_start_c,
                                        sm->cfg.temp_crit_c);
        derating = fminf(scale_i, scale_t);
    }

    VehicleOutputs out;
    out.state = sm->state;
    out.derating_factor = derating;
    out.latched_faults = sm->latched_faults;

    if (sm->state == STATE_DRIVE &&
        sensors_ok &&
        faults == FAULT_NONE &&
        sm->latched_faults == FAULT_NONE) {
        float norm_throttle = 0.0f;
        if (in->throttle_pct > sm->cfg.throttle_zero_thresh_pct) {
            float active_span = 100.0f - sm->cfg.throttle_zero_thresh_pct;
            norm_throttle = ((in->throttle_pct - sm->cfg.throttle_zero_thresh_pct) /
                             active_span) * 100.0f;
            norm_throttle = clamp_f(norm_throttle, 0.0f, 100.0f);
        }

        out.motor_permit = true;
        out.motor_cmd_pct = clamp_f(norm_throttle * derating, 0.0f, 100.0f);
    } else {
        out.motor_permit = false;
        out.motor_cmd_pct = 0.0f;
    }

    return out;
}

const char *sm_state_name(VehicleState state) {
    switch (state) {
        case STATE_SAFE:  return "SAFE";
        case STATE_READY: return "READY";
        case STATE_DRIVE: return "DRIVE";
        case STATE_FAULT: return "FAULT";
        default:          return "UNKNOWN";
    }
}