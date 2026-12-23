#include "sensors.h"

#include <math.h>


static const NtcLutPoint k_default_ntc_lut[] = {
    { 96974.0f, -20.0f },
    { 55304.0f, -10.0f },
    { 32650.0f,   0.0f },
    { 19903.0f,  10.0f },
    { 10000.0f,  25.0f },
    {  5327.0f,  40.0f },
    {  2986.0f,  55.0f },
    {  1752.0f,  70.0f },
    {  1070.0f,  85.0f },
    {   678.0f, 100.0f },
    {   389.0f, 120.0f }
};

static bool is_finite_f(float x) {
    return isfinite(x) != 0;
}

static Measurement make_invalid(const char *unit, SensorStatus status) {
    Measurement m;
    m.value = 0.0f;
    m.unit = unit;
    m.valid = false;
    m.status = status;
    return m;
}

static Measurement make_valid(float value, const char *unit) {
    Measurement m;
    m.value = value;
    m.unit = unit;
    m.valid = true;
    m.status = SENSOR_OK;
    return m;
}

static bool ntc_lut_is_valid(const NtcLutPoint *lut, size_t lut_len) {
    if (lut == NULL || lut_len < 2U) {
        return false;
    }
    for (size_t i = 0U; i < lut_len; i++) {
        if (!is_finite_f(lut[i].resistance_ohm) || !is_finite_f(lut[i].temp_c)) {
            return false;
        }
        if (lut[i].resistance_ohm <= 0.0f) {
            return false;
        }
        if (i > 0U && !(lut[i - 1U].resistance_ohm > lut[i].resistance_ohm)) {
            return false;
        }
    }
    return true;
}

SensorConfig sensors_default_config(void) {
    SensorConfig cfg = {
        /* TODO: confirm all values with Electronics Groups 2 and 4 and Mechanical */
        .bus_div_ratio = 15.0f,
        .bus_voltage_min_v = 10.0f,
        .bus_voltage_max_v = 60.0f,

        .current_zero_offset_v = 1.65f,
        .current_sensitivity_v_per_a = 0.05f,
        .current_max_abs_a = 100.0f,

        .throttle_fault_low_v = 0.25f,
        .throttle_fault_high_v = 3.10f,
        .throttle_min_active_v = 0.50f,
        .throttle_max_active_v = 2.80f,
        .throttle_ch2_inverted = false,
        .throttle_dual_max_diff_pct = 10.0f,

        .ntc_pullup_ohm = 10000.0f,
        .ntc_fault_low_v = 0.10f,
        .ntc_fault_high_v = 3.20f,
        .ntc_temp_min_c = -20.0f,
        .ntc_temp_max_c = 120.0f,

        .wheel_circumference_m = 1.60f,
        .wheel_pulses_per_rev = 6U,
        .wheel_max_speed_kmh = 80.0f
    };
    return cfg;
}

bool sensors_config_is_valid(const SensorConfig *cfg) {
    if (cfg == NULL) {
        return false;
    }

    if (!is_finite_f(cfg->bus_div_ratio) ||
        !is_finite_f(cfg->bus_voltage_min_v) ||
        !is_finite_f(cfg->bus_voltage_max_v) ||
        !is_finite_f(cfg->current_zero_offset_v) ||
        !is_finite_f(cfg->current_sensitivity_v_per_a) ||
        !is_finite_f(cfg->current_max_abs_a) ||
        !is_finite_f(cfg->throttle_fault_low_v) ||
        !is_finite_f(cfg->throttle_fault_high_v) ||
        !is_finite_f(cfg->throttle_min_active_v) ||
        !is_finite_f(cfg->throttle_max_active_v) ||
        !is_finite_f(cfg->throttle_dual_max_diff_pct) ||
        !is_finite_f(cfg->ntc_pullup_ohm) ||
        !is_finite_f(cfg->ntc_fault_low_v) ||
        !is_finite_f(cfg->ntc_fault_high_v) ||
        !is_finite_f(cfg->ntc_temp_min_c) ||
        !is_finite_f(cfg->ntc_temp_max_c) ||
        !is_finite_f(cfg->wheel_circumference_m) ||
        !is_finite_f(cfg->wheel_max_speed_kmh)) {
        return false;
    }

    if (!(cfg->bus_div_ratio > 0.0f) ||
        !(cfg->bus_voltage_min_v < cfg->bus_voltage_max_v)) {
        return false;
    }

    if (!(fabsf(cfg->current_sensitivity_v_per_a) > 1e-6f) ||
        !(cfg->current_max_abs_a > 0.0f)) {
        return false;
    }

    if (!(cfg->throttle_fault_low_v >= 0.0f) ||
        !(cfg->throttle_fault_low_v < cfg->throttle_min_active_v) ||
        !(cfg->throttle_min_active_v < cfg->throttle_max_active_v) ||
        !(cfg->throttle_max_active_v < cfg->throttle_fault_high_v) ||
        !(cfg->throttle_dual_max_diff_pct > 0.0f &&
          cfg->throttle_dual_max_diff_pct <= 100.0f)) {
        return false;
    }

    if (!(cfg->ntc_pullup_ohm > 0.0f) ||
        !(cfg->ntc_fault_low_v > 0.0f) ||
        !(cfg->ntc_fault_low_v < cfg->ntc_fault_high_v) ||
        !(cfg->ntc_temp_min_c < cfg->ntc_temp_max_c)) {
        return false;
    }

    if (!(cfg->wheel_circumference_m > 0.0f) ||
        cfg->wheel_pulses_per_rev == 0U ||
        !(cfg->wheel_max_speed_kmh > 0.0f)) {
        return false;
    }

    return true;
}

const NtcLutPoint *sensors_default_ntc_lut(size_t *out_len) {
    if (out_len != NULL) {
        *out_len = sizeof(k_default_ntc_lut) / sizeof(k_default_ntc_lut[0]);
    }
    return k_default_ntc_lut;
}

Measurement adc_to_volts(uint16_t raw, float vdda_v) {
    if (raw > ADC_MAX_COUNTS) {
        return make_invalid("V", SENSOR_ERR_ADC_OVERFLOW);
    }
    if (!is_finite_f(vdda_v) ||
        !(vdda_v >= ADC_VDDA_MIN_V && vdda_v <= ADC_VDDA_MAX_V)) {
        return make_invalid("V", SENSOR_ERR_VDDA_RANGE);
    }

    float volts = ((float)raw * vdda_v) / (float)ADC_MAX_COUNTS;
    if (!is_finite_f(volts)) {
        return make_invalid("V", SENSOR_ERR_INVALID_ARG);
    }
    return make_valid(volts, "V");
}

Measurement sensor_bus_voltage(uint16_t raw, float vdda_v, const SensorConfig *cfg) {
    if (!sensors_config_is_valid(cfg)) {
        return make_invalid("V", SENSOR_ERR_INVALID_ARG);
    }

    Measurement v_adc = adc_to_volts(raw, vdda_v);
    if (!v_adc.valid) {
        return make_invalid("V", v_adc.status);
    }

    float v_bus = v_adc.value * cfg->bus_div_ratio;
    if (!is_finite_f(v_bus)) {
        return make_invalid("V", SENSOR_ERR_INVALID_ARG);
    }
    if (v_bus < cfg->bus_voltage_min_v) {
        return make_invalid("V", SENSOR_ERR_UNDER_RANGE);
    }
    if (v_bus > cfg->bus_voltage_max_v) {
        return make_invalid("V", SENSOR_ERR_OVER_RANGE);
    }

    return make_valid(v_bus, "V");
}

Measurement sensor_bus_current(uint16_t raw, float vdda_v, const SensorConfig *cfg) {
    if (!sensors_config_is_valid(cfg)) {
        return make_invalid("A", SENSOR_ERR_INVALID_ARG);
    }

    Measurement v_adc = adc_to_volts(raw, vdda_v);
    if (!v_adc.valid) {
        return make_invalid("A", v_adc.status);
    }

    float amps = (v_adc.value - cfg->current_zero_offset_v) /
                 cfg->current_sensitivity_v_per_a;
    if (!is_finite_f(amps)) {
        return make_invalid("A", SENSOR_ERR_INVALID_ARG);
    }
    if (amps < -cfg->current_max_abs_a) {
        return make_invalid("A", SENSOR_ERR_UNDER_RANGE);
    }
    if (amps > cfg->current_max_abs_a) {
        return make_invalid("A", SENSOR_ERR_OVER_RANGE);
    }

    return make_valid(amps, "A");
}

Measurement sensor_throttle_pct(uint16_t raw, float vdda_v, const SensorConfig *cfg) {
    if (!sensors_config_is_valid(cfg)) {
        return make_invalid("%", SENSOR_ERR_INVALID_ARG);
    }

    Measurement v_adc = adc_to_volts(raw, vdda_v);
    if (!v_adc.valid) {
        return make_invalid("%", v_adc.status);
    }

    if (v_adc.value < cfg->throttle_fault_low_v) {
        return make_invalid("%", SENSOR_ERR_UNDER_RANGE);
    }
    if (v_adc.value > cfg->throttle_fault_high_v) {
        return make_invalid("%", SENSOR_ERR_OVER_RANGE);
    }

    float span = cfg->throttle_max_active_v - cfg->throttle_min_active_v;
    float pct = ((v_adc.value - cfg->throttle_min_active_v) / span) * 100.0f;

    if (pct < 0.0f) {
        pct = 0.0f;
    } else if (pct > 100.0f) {
        pct = 100.0f;
    }

    return make_valid(pct, "%");
}

Measurement sensor_throttle_dual_pct(uint16_t raw_ch1, uint16_t raw_ch2,
                                     float vdda_v, const SensorConfig *cfg) {
    if (!sensors_config_is_valid(cfg)) {
        return make_invalid("%", SENSOR_ERR_INVALID_ARG);
    }

    Measurement m1 = sensor_throttle_pct(raw_ch1, vdda_v, cfg);
    if (!m1.valid) {
        return m1;
    }

    Measurement m2 = sensor_throttle_pct(raw_ch2, vdda_v, cfg);
    if (!m2.valid) {
        return m2;
    }

    float pct2 = cfg->throttle_ch2_inverted ? (100.0f - m2.value) : m2.value;
    if (fabsf(m1.value - pct2) > cfg->throttle_dual_max_diff_pct) {
        return make_invalid("%", SENSOR_ERR_IMPLAUSIBLE);
    }

   
    return make_valid(0.5f * (m1.value + pct2), "%");
}

Measurement sensor_ntc_temp_c(uint16_t raw, float vdda_v, const SensorConfig *cfg,
                              const NtcLutPoint *lut, size_t lut_len) {
    if (!sensors_config_is_valid(cfg) || !ntc_lut_is_valid(lut, lut_len)) {
        return make_invalid("C", SENSOR_ERR_INVALID_ARG);
    }

    Measurement v_adc = adc_to_volts(raw, vdda_v);
    if (!v_adc.valid) {
        return make_invalid("C", v_adc.status);
    }

    if (v_adc.value < cfg->ntc_fault_low_v) {
        return make_invalid("C", SENSOR_ERR_UNDER_RANGE);
    }
    if (v_adc.value > cfg->ntc_fault_high_v || (vdda_v - v_adc.value) <= 1e-4f) {
        return make_invalid("C", SENSOR_ERR_OVER_RANGE);
    }

    /* Low-side NTC: VDDA -- R_pullup -- V_adc -- R_ntc -- GND */
    float r_ntc = cfg->ntc_pullup_ohm * (v_adc.value / (vdda_v - v_adc.value));
    if (!is_finite_f(r_ntc)) {
        return make_invalid("C", SENSOR_ERR_INVALID_ARG);
    }

    /* R decreases as temperature rises: lut[0] is the lowest temperature, lut[last] the highest */
    if (r_ntc > lut[0].resistance_ohm) {
        return make_invalid("C", SENSOR_ERR_UNDER_RANGE);
    }
    if (r_ntc < lut[lut_len - 1U].resistance_ohm) {
        return make_invalid("C", SENSOR_ERR_OVER_RANGE);
    }

    /* Binary search for the [lo, hi] interval in O(log N) */
    size_t lo = 0U;
    size_t hi = lut_len - 1U;
    while ((hi - lo) > 1U) {
        size_t mid = lo + ((hi - lo) / 2U);
        if (r_ntc <= lut[mid].resistance_ohm) {
            lo = mid;
        } else {
            hi = mid;
        }
    }

    float r_high = lut[lo].resistance_ohm;
    float r_low = lut[hi].resistance_ohm;
    float frac = (r_high - r_ntc) / (r_high - r_low);
    float temp_c = lut[lo].temp_c + frac * (lut[hi].temp_c - lut[lo].temp_c);

    if (!is_finite_f(temp_c)) {
        return make_invalid("C", SENSOR_ERR_INVALID_ARG);
    }
    if (temp_c < cfg->ntc_temp_min_c) {
        return make_invalid("C", SENSOR_ERR_UNDER_RANGE);
    }
    if (temp_c > cfg->ntc_temp_max_c) {
        return make_invalid("C", SENSOR_ERR_OVER_RANGE);
    }

    return make_valid(temp_c, "C");
}

Measurement sensor_wheel_speed_kmh(uint32_t pulse_count, uint32_t dt_ms,
                                   const SensorConfig *cfg) {
    if (!sensors_config_is_valid(cfg) || dt_ms == 0U) {
        return make_invalid("km/h", SENSOR_ERR_INVALID_ARG);
    }

    float revs = (float)pulse_count / (float)cfg->wheel_pulses_per_rev;
    float dist_m = revs * cfg->wheel_circumference_m;
    float dt_s = (float)dt_ms * 0.001f;
    float speed_kmh = (dist_m / dt_s) * 3.6f;

    if (!is_finite_f(speed_kmh) || speed_kmh < 0.0f) {
        return make_invalid("km/h", SENSOR_ERR_INVALID_ARG);
    }
    if (speed_kmh > cfg->wheel_max_speed_kmh) {
        return make_invalid("km/h", SENSOR_ERR_OVER_RANGE);
    }

    return make_valid(speed_kmh, "km/h");
}

const char *sensor_status_name(SensorStatus status) {
    switch (status) {
        case SENSOR_OK:               return "OK";
        case SENSOR_ERR_INVALID_ARG:  return "INVALID_ARG";
        case SENSOR_ERR_ADC_OVERFLOW: return "ADC_OVERFLOW";
        case SENSOR_ERR_VDDA_RANGE:   return "VDDA_RANGE";
        case SENSOR_ERR_UNDER_RANGE:  return "UNDER_RANGE";
        case SENSOR_ERR_OVER_RANGE:   return "OVER_RANGE";
        case SENSOR_ERR_IMPLAUSIBLE:  return "IMPLAUSIBLE";
        default:                      return "UNKNOWN";
    }
}