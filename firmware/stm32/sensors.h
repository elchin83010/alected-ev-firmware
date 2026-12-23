#ifndef SENSORS_H
#define SENSORS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* TODO (Electronics Group 3, 4): confirm the ADC resolution and VDDA reference voltage */
#define ADC_MAX_COUNTS          4095U     /* 12-bit ADC STM32G474 */
#define ADC_VDDA_MIN_V          2.90f
#define ADC_VDDA_MAX_V          3.60f

typedef enum {
    SENSOR_OK = 0,
    SENSOR_ERR_INVALID_ARG,   /* NULL, invalid config, or NaN/Inf */
    SENSOR_ERR_ADC_OVERFLOW,  /* raw > ADC_MAX_COUNTS */
    SENSOR_ERR_VDDA_RANGE,    /* VDDA outside the allowed range */
    SENSOR_ERR_UNDER_RANGE,   /* open circuit, short to ground, or below the operating range */
    SENSOR_ERR_OVER_RANGE,    /* short to supply or above the operating range */
    SENSOR_ERR_IMPLAUSIBLE    /* disagreement between the two throttle channels */
} SensorStatus;

typedef struct {
    float value;
    const char *unit;
    bool valid;
    SensorStatus status;
} Measurement;

/* Resistance-to-temperature table point for an NTC (sorted by descending resistance) */
typedef struct {
    float resistance_ohm;
    float temp_c;
} NtcLutPoint;

/* Sensor calibration table (passed explicitly, without global state) */
typedef struct {
    /* TODO (Electronics Group 4): power bus voltage divider and range */
    float bus_div_ratio;
    float bus_voltage_min_v;
    float bus_voltage_max_v;

    /* TODO (Electronics Group 2, 4): shunt/current sensor, zero offset, and range */
    float current_zero_offset_v;
    float current_sensitivity_v_per_a;
    float current_max_abs_a;

    /* TODO (Electronics Group 4): throttle open-circuit/short-circuit levels and operating range */
    float throttle_fault_low_v;
    float throttle_fault_high_v;
    float throttle_min_active_v;
    float throttle_max_active_v;
    bool throttle_ch2_inverted;       /* true if channel 2 is inverted (2.8..0.5 V) */
    float throttle_dual_max_diff_pct; /* maximum channel difference, % */

   
    float ntc_pullup_ohm;
    float ntc_fault_low_v;
    float ntc_fault_high_v;
    float ntc_temp_min_c;
    float ntc_temp_max_c;

    
    float wheel_circumference_m;
    uint32_t wheel_pulses_per_rev;
    float wheel_max_speed_kmh;
} SensorConfig;

SensorConfig sensors_default_config(void);
bool sensors_config_is_valid(const SensorConfig *cfg);

/* Default 10 kOhm NTC table (B=3950, TODO: replace with the curve from the electronics datasheet) */
const NtcLutPoint *sensors_default_ntc_lut(size_t *out_len);

/* Convert raw ADC value to volts with range and NaN/Inf checks */
Measurement adc_to_volts(uint16_t raw, float vdda_v);

/* Physical measurements */
Measurement sensor_bus_voltage(uint16_t raw, float vdda_v, const SensorConfig *cfg);
Measurement sensor_bus_current(uint16_t raw, float vdda_v, const SensorConfig *cfg);
Measurement sensor_throttle_pct(uint16_t raw, float vdda_v, const SensorConfig *cfg);
Measurement sensor_throttle_dual_pct(uint16_t raw_ch1, uint16_t raw_ch2,
                                     float vdda_v, const SensorConfig *cfg);
Measurement sensor_ntc_temp_c(uint16_t raw, float vdda_v, const SensorConfig *cfg,
                              const NtcLutPoint *lut, size_t lut_len);
Measurement sensor_wheel_speed_kmh(uint32_t pulse_count, uint32_t dt_ms,
                                   const SensorConfig *cfg);

const char *sensor_status_name(SensorStatus status);

#endif /* SENSORS_H */