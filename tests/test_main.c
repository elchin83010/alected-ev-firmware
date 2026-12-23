#include <limits.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#include "../firmware/stm32/sensors.h"
#include "../firmware/stm32/state_machine.h"

static int tests_run = 0;
static int tests_failed = 0;

#define EXPECT_TRUE(cond) do { \
    tests_run++; \
    if (!(cond)) { \
        printf("FAIL [%s:%d]: %s\n", __func__, __LINE__, #cond); \
        tests_failed++; \
    } \
} while (0)

#define EXPECT_NEAR(actual, expected, eps) \
    EXPECT_TRUE(isfinite(actual) && fabsf((actual) - (expected)) <= (eps))

static uint16_t volts_to_raw(float v, float vdda) {
    float counts = (v / vdda) * (float)ADC_MAX_COUNTS;
    if (counts < 0.0f) {
        return 0U;
    }
    if (counts > (float)ADC_MAX_COUNTS) {
        return (uint16_t)ADC_MAX_COUNTS;
    }
    return (uint16_t)(counts + 0.5f);
}

static VehicleInputs idle_inputs(void) {
    VehicleInputs in = {
        .dt_ms = 50U,
        .arm_button = false,
        .deadman_active = false,
        .brake_active = false,
        .sensors_valid = true,
        .throttle_pct = 0.0f,
        .bus_current_a = 0.0f,
        .max_temp_c = 25.0f,
        .active_faults = FAULT_NONE,
        .fault_ack_button = false
    };
    return in;
}

static void init_default_sm(StateMachine *sm) {
    StateMachineConfig cfg = sm_default_config();
    EXPECT_TRUE(sm_init(sm, &cfg));
}

static void enter_ready(StateMachine *sm) {
    VehicleInputs in = idle_inputs();
    /* 100 ms of zero throttle: 2 steps of 50 ms */
    VehicleOutputs out = sm_step(sm, &in);
    EXPECT_TRUE(out.state == STATE_SAFE);
    out = sm_step(sm, &in);
    EXPECT_TRUE(out.state == STATE_SAFE);

    in.arm_button = true;
    out = sm_step(sm, &in);
    EXPECT_TRUE(out.state == STATE_READY);
    EXPECT_TRUE(!out.motor_permit);
    EXPECT_NEAR(out.motor_cmd_pct, 0.0f, 1e-4f);
}

static void enter_drive(StateMachine *sm) {
    enter_ready(sm);
    VehicleInputs in = idle_inputs();
    in.deadman_active = true;
    VehicleOutputs out = sm_step(sm, &in);
    EXPECT_TRUE(out.state == STATE_DRIVE);
    EXPECT_TRUE(out.motor_permit);
}

static void test_sensors_adc_and_nan_guards(void) {
    SensorConfig cfg = sensors_default_config();
    EXPECT_TRUE(sensors_config_is_valid(&cfg));

    Measurement v_mid = adc_to_volts(2048U, 3.3f);
    EXPECT_TRUE(v_mid.valid && v_mid.status == SENSOR_OK);
    EXPECT_NEAR(v_mid.value, 1.65f, 0.01f);

    /* ADC overflow and invalid VDDA (including NaN and Inf) */
    EXPECT_TRUE(adc_to_volts(5000U, 3.3f).status == SENSOR_ERR_ADC_OVERFLOW);
    EXPECT_TRUE(adc_to_volts(2048U, NAN).status == SENSOR_ERR_VDDA_RANGE);
    EXPECT_TRUE(adc_to_volts(2048U, INFINITY).status == SENSOR_ERR_VDDA_RANGE);
    EXPECT_TRUE(adc_to_volts(2048U, 2.5f).status == SENSOR_ERR_VDDA_RANGE);

    /* NULL and invalid config */
    EXPECT_TRUE(sensor_bus_voltage(2048U, 3.3f, NULL).status == SENSOR_ERR_INVALID_ARG);
    SensorConfig bad_cfg = cfg;
    bad_cfg.current_sensitivity_v_per_a = 0.0f;
    EXPECT_TRUE(!sensors_config_is_valid(&bad_cfg));
    EXPECT_TRUE(sensor_bus_current(2048U, 3.3f, &bad_cfg).status == SENSOR_ERR_INVALID_ARG);
}

static void test_sensors_voltage_current_throttle_ntc_speed(void) {
    SensorConfig cfg = sensors_default_config();
    size_t lut_len = 0U;
    const NtcLutPoint *lut = sensors_default_ntc_lut(&lut_len);

    /* Bus voltage: 2.0 V * 15 = 30 V */
    Measurement mv = sensor_bus_voltage(volts_to_raw(2.0f, 3.3f), 3.3f, &cfg);
    EXPECT_TRUE(mv.valid);
    EXPECT_NEAR(mv.value, 30.0f, 0.1f);

    /* Current: 2.15 V -> (2.15 - 1.65) / 0.05 = 10 A */
    Measurement mi = sensor_bus_current(volts_to_raw(2.15f, 3.3f), 3.3f, &cfg);
    EXPECT_TRUE(mi.valid);
    EXPECT_NEAR(mi.value, 10.0f, 0.2f);

    /* Throttle: open circuit (0 V), short circuit (3.3 V), operating at 50% (1.65 V) */
    EXPECT_TRUE(sensor_throttle_pct(0U, 3.3f, &cfg).status == SENSOR_ERR_UNDER_RANGE);
    EXPECT_TRUE(sensor_throttle_pct(4095U, 3.3f, &cfg).status == SENSOR_ERR_OVER_RANGE);
    Measurement mt = sensor_throttle_pct(volts_to_raw(1.65f, 3.3f), 3.3f, &cfg);
    EXPECT_TRUE(mt.valid);
    EXPECT_NEAR(mt.value, 50.0f, 0.5f);

    /* Dual-channel throttle: agreement and disagreement */
    uint16_t raw_50 = volts_to_raw(1.65f, 3.3f);
    uint16_t raw_80 = volts_to_raw(2.34f, 3.3f);
    Measurement mt_dual_ok = sensor_throttle_dual_pct(raw_50, raw_50, 3.3f, &cfg);
    EXPECT_TRUE(mt_dual_ok.valid);
    EXPECT_NEAR(mt_dual_ok.value, 50.0f, 0.5f);

    Measurement mt_dual_bad = sensor_throttle_dual_pct(raw_50, raw_80, 3.3f, &cfg);
    EXPECT_TRUE(!mt_dual_bad.valid && mt_dual_bad.status == SENSOR_ERR_IMPLAUSIBLE);

    /* NTC: at 1.65 V (R_ntc == R_pullup == 10 kOhm), exactly 25 °C */
    Measurement m_ntc = sensor_ntc_temp_c(volts_to_raw(1.65f, 3.3f), 3.3f, &cfg, lut, lut_len);
    EXPECT_TRUE(m_ntc.valid);
    EXPECT_NEAR(m_ntc.value, 25.0f, 0.2f);
    /* NTC open circuit / short circuit */
    EXPECT_TRUE(sensor_ntc_temp_c(0U, 3.3f, &cfg, lut, lut_len).status == SENSOR_ERR_UNDER_RANGE);
    EXPECT_TRUE(sensor_ntc_temp_c(4095U, 3.3f, &cfg, lut, lut_len).status == SENSOR_ERR_OVER_RANGE);

    /* Wheel speed: 6 pulses in 1000 ms = 1 rev/s = 1.6 m/s = 5.76 km/h */
    Measurement m_spd = sensor_wheel_speed_kmh(6U, 1000U, &cfg);
    EXPECT_TRUE(m_spd.valid);
    EXPECT_NEAR(m_spd.value, 5.76f, 0.01f);
    /* Prevent division by zero when dt_ms == 0 */
    EXPECT_TRUE(sensor_wheel_speed_kmh(6U, 0U, &cfg).status == SENSOR_ERR_INVALID_ARG);
}

static void test_sm_defensive_null_uninit_corrupted_and_nan(void) {
    /* NULL pointers */
    VehicleInputs in = idle_inputs();
    VehicleOutputs out = sm_step(NULL, &in);
    EXPECT_TRUE(out.state == STATE_FAULT && !out.motor_permit);

    /* Uninitialized StateMachine (sm_init was forgotten) */
    StateMachine uninit = { 0 };
    out = sm_step(&uninit, &in);
    EXPECT_TRUE(out.state == STATE_FAULT && !out.motor_permit);
    EXPECT_TRUE((out.latched_faults & FAULT_INTERNAL) != 0U);

    /* Corrupted state enum in RAM */
    StateMachine sm;
    init_default_sm(&sm);
    sm.state = (VehicleState)99;
    out = sm_step(&sm, &in);
    EXPECT_TRUE(out.state == STATE_FAULT && !out.motor_permit);
    EXPECT_TRUE((out.latched_faults & FAULT_INTERNAL) != 0U);

    /* NaN throttle while driving -> immediate FAULT and zero command */
    init_default_sm(&sm);
    enter_drive(&sm);
    in = idle_inputs();
    in.deadman_active = true;
    in.throttle_pct = NAN;
    out = sm_step(&sm, &in);
    EXPECT_TRUE(out.state == STATE_FAULT);
    EXPECT_TRUE(!out.motor_permit);
    EXPECT_NEAR(out.motor_cmd_pct, 0.0f, 1e-4f);
    EXPECT_TRUE((out.latched_faults & FAULT_THROTTLE) != 0U);
}

static void test_sm_boot_and_stuck_switches(void) {
    StateMachine sm;
    init_default_sm(&sm);

    /* Start with throttle and ARM held */
    VehicleInputs in = idle_inputs();
    in.throttle_pct = 60.0f;
    in.arm_button = true;
    VehicleOutputs out = sm_step(&sm, &in);
    EXPECT_TRUE(out.state == STATE_SAFE && !out.motor_permit);

    /* Throttle is released for 100 ms, but ARM has been held since power-on -> does not arm */
    in.throttle_pct = 0.0f;
    sm_step(&sm, &in);
    out = sm_step(&sm, &in);
    EXPECT_TRUE(out.state == STATE_SAFE);

    /* Attempting to arm with a stuck dead-man leaves the state SAFE */
    in.arm_button = false;
    in.deadman_active = true;
    sm_step(&sm, &in);
    in.arm_button = true;
    out = sm_step(&sm, &in);
    EXPECT_TRUE(out.state == STATE_SAFE && !out.motor_permit);

    /* Pressing the dead-man in READY with throttle applied returns to SAFE */
    init_default_sm(&sm);
    enter_ready(&sm);
    in = idle_inputs();
    in.throttle_pct = 25.0f;
    in.deadman_active = true;
    out = sm_step(&sm, &in);
    EXPECT_TRUE(out.state == STATE_SAFE && !out.motor_permit);
}

static void test_sm_timing_guard_and_overflow(void) {
    StateMachine sm;
    init_default_sm(&sm);

    /* One huge tick (dt_ms = 200) must not confirm 100 ms -> FAULT_TIMING */
    VehicleInputs in = idle_inputs();
    in.dt_ms = 200U;
    VehicleOutputs out = sm_step(&sm, &in);
    EXPECT_TRUE(out.state == STATE_FAULT);
    EXPECT_TRUE((out.latched_faults & FAULT_TIMING) != 0U);

    /* Check protection against UINT32_MAX overflow */
    init_default_sm(&sm);
    in = idle_inputs();
    in.dt_ms = UINT32_MAX;
    out = sm_step(&sm, &in);
    EXPECT_TRUE(out.state == STATE_FAULT);
    EXPECT_TRUE((out.latched_faults & FAULT_TIMING) != 0U);
}

static void test_sm_deadman_brake_and_smooth_throttle(void) {
    StateMachine sm;
    init_default_sm(&sm);
    enter_drive(&sm);

    /* Within the deadband (2%), the command is exactly 0 */
    VehicleInputs in = idle_inputs();
    in.deadman_active = true;
    in.throttle_pct = 2.0f;
    VehicleOutputs out = sm_step(&sm, &in);
    EXPECT_TRUE(out.state == STATE_DRIVE && out.motor_permit);
    EXPECT_NEAR(out.motor_cmd_pct, 0.0f, 1e-4f);

    /* 51% throttle with a 2% deadband -> (51 - 2) / (100 - 2) * 100 = exactly 50% */
    in.throttle_pct = 51.0f;
    out = sm_step(&sm, &in);
    EXPECT_NEAR(out.motor_cmd_pct, 50.0f, 0.01f);

    /* Releasing the dead-man immediately returns to SAFE */
    in.deadman_active = false;
    out = sm_step(&sm, &in);
    EXPECT_TRUE(out.state == STATE_SAFE && !out.motor_permit);
    EXPECT_NEAR(out.motor_cmd_pct, 0.0f, 1e-4f);

    /* Braking in DRIVE immediately returns to SAFE */
    enter_drive(&sm);
    in = idle_inputs();
    in.deadman_active = true;
    in.brake_active = true;
    in.throttle_pct = 40.0f;
    out = sm_step(&sm, &in);
    EXPECT_TRUE(out.state == STATE_SAFE && !out.motor_permit);
}

static void test_sm_derating_and_critical_limits(void) {
    StateMachine sm;
    init_default_sm(&sm);
    enter_drive(&sm);

    /* Current of 42.5 A (halfway between 35 A and 50 A) -> derating = 0.5 */
    VehicleInputs in = idle_inputs();
    in.deadman_active = true;
    in.throttle_pct = 100.0f;
    in.bus_current_a = 42.5f;
    VehicleOutputs out = sm_step(&sm, &in);
    EXPECT_TRUE(out.state == STATE_DRIVE && out.motor_permit);
    EXPECT_NEAR(out.derating_factor, 0.5f, 0.01f);
    EXPECT_NEAR(out.motor_cmd_pct, 50.0f, 0.1f);

    /* Temperature of 72.5 °C (halfway between 65 and 80 °C) and current of 0 A -> derating = 0.5 */
    in.bus_current_a = 0.0f;
    in.max_temp_c = 72.5f;
    out = sm_step(&sm, &in);
    EXPECT_TRUE(out.state == STATE_DRIVE && out.motor_permit);
    EXPECT_NEAR(out.derating_factor, 0.5f, 0.01f);
    EXPECT_NEAR(out.motor_cmd_pct, 50.0f, 0.1f);

    /* Critical current of 50 A -> immediate FAULT_OVERCURRENT */
    in.max_temp_c = 30.0f;
    in.bus_current_a = 50.0f;
    out = sm_step(&sm, &in);
    EXPECT_TRUE(out.state == STATE_FAULT && !out.motor_permit);
    EXPECT_NEAR(out.motor_cmd_pct, 0.0f, 1e-4f);
    EXPECT_TRUE((out.latched_faults & FAULT_OVERCURRENT) != 0U);
}

static void test_sm_fault_from_every_state_and_recovery(void) {
    StateMachine sm;

    /* 1. SAFE -> FAULT */
    init_default_sm(&sm);
    VehicleInputs in = idle_inputs();
    in.active_faults = FAULT_GATE_DRIVER;
    VehicleOutputs out = sm_step(&sm, &in);
    EXPECT_TRUE(out.state == STATE_FAULT);

    /* 2. READY -> FAULT */
    init_default_sm(&sm);
    enter_ready(&sm);
    in = idle_inputs();
    in.max_temp_c = 85.0f;
    out = sm_step(&sm, &in);
    EXPECT_TRUE(out.state == STATE_FAULT);
    EXPECT_TRUE((out.latched_faults & FAULT_OVERTEMP) != 0U);

    /* 3. DRIVE -> FAULT (sensor validity lost while driving + fault masks are accumulated) */
    init_default_sm(&sm);
    enter_drive(&sm);
    in = idle_inputs();
    in.deadman_active = true;
    in.sensors_valid = false;
    out = sm_step(&sm, &in);
    EXPECT_TRUE(out.state == STATE_FAULT && !out.motor_permit);
    EXPECT_TRUE((out.latched_faults & FAULT_SENSOR_LOSS) != 0U);

    /* Holding ACK during an active fault does not reset FAULT after the fault is cleared */
    in.sensors_valid = true;
    in.active_faults = FAULT_GATE_DRIVER;
    in.fault_ack_button = true;
    out = sm_step(&sm, &in);
    EXPECT_TRUE(out.state == STATE_FAULT);
    EXPECT_TRUE((out.latched_faults & (FAULT_SENSOR_LOSS | FAULT_GATE_DRIVER)) ==
                (FAULT_SENSOR_LOSS | FAULT_GATE_DRIVER));

    in.active_faults = FAULT_NONE;
    out = sm_step(&sm, &in); /* ACK is still held -> fault is not reset */
    EXPECT_TRUE(out.state == STATE_FAULT);

    /* Release and press ACK again -> return to SAFE */
    in.fault_ack_button = false;
    sm_step(&sm, &in);
    in.fault_ack_button = true;
    out = sm_step(&sm, &in);
    EXPECT_TRUE(out.state == STATE_SAFE && out.latched_faults == FAULT_NONE);

    /* The full sequence back to DRIVE works after leaving FAULT */
    enter_drive(&sm);
}

int main(void) {
    test_sensors_adc_and_nan_guards();
    test_sensors_voltage_current_throttle_ntc_speed();
    test_sm_defensive_null_uninit_corrupted_and_nan();
    test_sm_boot_and_stuck_switches();
    test_sm_timing_guard_and_overflow();
    test_sm_deadman_brake_and_smooth_throttle();
    test_sm_derating_and_critical_limits();
    test_sm_fault_from_every_state_and_recovery();

    printf("Tests run: %d, Failed: %d\n", tests_run, tests_failed);
    return (tests_failed == 0) ? EXIT_SUCCESS : EXIT_FAILURE;
}