#include "can_decoder.h"

#include <limits.h>
#include <math.h>
#include <stddef.h>
#include <string.h>

#define CAN_U16_INVALID_SENTINEL 0xFFFFU
#define CAN_I16_INVALID_SENTINEL INT16_MIN
#define CAN_U32_INVALID_SENTINEL 0xFFFFFFFFU

static uint16_t read_u16_le(const uint8_t *b) {
    return (uint16_t)((uint16_t)b[0] | (uint16_t)((uint16_t)b[1] << 8U));
}

static int16_t read_i16_le(const uint8_t *b) {
    uint16_t raw = read_u16_le(b);
    int16_t signed_val = 0;
    memcpy(&signed_val, &raw, sizeof(signed_val));
    return signed_val;
}

static uint32_t read_u32_le(const uint8_t *b) {
    return ((uint32_t)b[0]) |
           ((uint32_t)b[1] << 8U) |
           ((uint32_t)b[2] << 16U) |
           ((uint32_t)b[3] << 24U);
}

static uint32_t sat_add_u32(uint32_t a, uint32_t b) {
    return (a > (UINT32_MAX - b)) ? UINT32_MAX : (a + b);
}

static bool is_finite_f(float x) {
    return isfinite(x) != 0;
}

bool can_frame_is_valid(const CanFrame *frame) {
    if (frame == NULL) {
        return false;
    }
    if (frame->id > CAN_STD_ID_MAX) {
        return false;
    }
    if (frame->dlc > CAN_MAX_DLC) {
        return false;
    }
    return true;
}

CanMsgStatus can_decode_status(const CanFrame *frame) {
    CanMsgStatus out = { 0 };
    if (frame == NULL) {
        out.status = CAN_DEC_ERR_NULL_ARG;
        return out;
    }
    if (!can_frame_is_valid(frame) || frame->id != CAN_ID_STATUS) {
        out.status = CAN_DEC_ERR_BAD_ID;
        return out;
    }
    if (frame->dlc < 4U) {
        out.status = CAN_DEC_ERR_BAD_DLC;
        return out;
    }

    uint8_t st = frame->data[0];
    if (st > 3U) {
        out.status = CAN_DEC_ERR_BAD_ENUM;
        return out;
    }

    out.vehicle_state = st;
    out.fault_bits = read_u16_le(&frame->data[1]);
    out.seq = frame->data[3];
    out.valid = true;
    out.status = CAN_DEC_OK;
    return out;
}

CanMsgEnergy can_decode_energy(const CanFrame *frame) {
    CanMsgEnergy out = { 0 };
    if (frame == NULL) {
        out.status = CAN_DEC_ERR_NULL_ARG;
        return out;
    }
    if (!can_frame_is_valid(frame) || frame->id != CAN_ID_ENERGY) {
        out.status = CAN_DEC_ERR_BAD_ID;
        return out;
    }
    if (frame->dlc < 8U) {
        out.status = CAN_DEC_ERR_BAD_DLC;
        return out;
    }

    uint16_t raw_v = read_u16_le(&frame->data[0]);
    int16_t raw_i = read_i16_le(&frame->data[2]);
    uint32_t raw_e = read_u32_le(&frame->data[4]);

    if (raw_v == CAN_U16_INVALID_SENTINEL ||
        raw_i == CAN_I16_INVALID_SENTINEL ||
        raw_e == CAN_U32_INVALID_SENTINEL) {
        out.status = CAN_DEC_ERR_SENTINEL_INVALID;
        return out;
    }

    float v = (float)raw_v * 0.01f;
    float i = (float)raw_i * 0.01f;
    float e = (float)raw_e * 0.001f;
    float p = v * i;

    if (!is_finite_f(v) || !is_finite_f(i) || !is_finite_f(e) || !is_finite_f(p)) {
        out.status = CAN_DEC_ERR_OUT_OF_RANGE;
        return out;
    }
    if (v > CAN_ENERGY_V_MAX || fabsf(i) > CAN_ENERGY_I_MAX_ABS) {
        out.status = CAN_DEC_ERR_OUT_OF_RANGE;
        return out;
    }

    out.voltage_v = v;
    out.current_a = i;
    out.power_w = p;
    out.energy_wh = e;
    out.valid = true;
    out.status = CAN_DEC_OK;
    return out;
}

CanMsgTempSpeed can_decode_temp_speed(const CanFrame *frame) {
    CanMsgTempSpeed out = { 0 };
    if (frame == NULL) {
        out.status = CAN_DEC_ERR_NULL_ARG;
        return out;
    }
    if (!can_frame_is_valid(frame) || frame->id != CAN_ID_TEMP_SPEED) {
        out.status = CAN_DEC_ERR_BAD_ID;
        return out;
    }
    if (frame->dlc < 7U) {
        out.status = CAN_DEC_ERR_BAD_DLC;
        return out;
    }

    int16_t raw_tm = read_i16_le(&frame->data[0]);
    int16_t raw_ti = read_i16_le(&frame->data[2]);
    uint16_t raw_spd = read_u16_le(&frame->data[4]);
    uint8_t flags = frame->data[6];

    if (raw_tm == CAN_I16_INVALID_SENTINEL ||
        raw_ti == CAN_I16_INVALID_SENTINEL ||
        raw_spd == CAN_U16_INVALID_SENTINEL) {
        out.status = CAN_DEC_ERR_SENTINEL_INVALID;
        return out;
    }

    float tm = (float)raw_tm * 0.1f;
    float ti = (float)raw_ti * 0.1f;
    float spd = (float)raw_spd * 0.01f;

    if (!is_finite_f(tm) || !is_finite_f(ti) || !is_finite_f(spd)) {
        out.status = CAN_DEC_ERR_OUT_OF_RANGE;
        return out;
    }
    if (tm < CAN_TEMP_MIN_C || tm > CAN_TEMP_MAX_C ||
        ti < CAN_TEMP_MIN_C || ti > CAN_TEMP_MAX_C ||
        spd > CAN_SPEED_MAX_KMH) {
        out.status = CAN_DEC_ERR_OUT_OF_RANGE;
        return out;
    }

    out.motor_temp_c = tm;
    out.inverter_temp_c = ti;
    out.speed_kmh = spd;
    out.validity_flags = flags;
    out.valid = true;
    out.status = CAN_DEC_OK;
    return out;
}

void can_freshness_init(CanFreshnessTracker *tr, uint32_t timeout_ms) {
    if (tr == NULL) {
        return;
    }
    memset(tr, 0, sizeof(*tr));
    tr->timeout_ms = (timeout_ms > 0U) ? timeout_ms : CAN_DEFAULT_TIMEOUT_MS;
}

void can_freshness_on_rx(CanFreshnessTracker *tr, uint32_t now_ms, uint8_t seq) {
    if (tr == NULL) {
        return;
    }

    if (!tr->has_received) {
        tr->has_received = true;
        tr->last_rx_ms = now_ms;
        tr->last_seq = seq;
        tr->rx_count = 1U;
        return;
    }

    /* Unsigned modulo-256 difference: 255 -> 0 yields delta == 1 (normal wraparound) */
    uint8_t delta = (uint8_t)(seq - tr->last_seq);
    if (delta == 0U) {
        tr->duplicate_count = sat_add_u32(tr->duplicate_count, 1U);
    } else if (delta > 1U) {
        /* Sequence reset to 0 not following 255 indicates a likely sender restart */
        if (seq == 0U) {
            tr->restart_count = sat_add_u32(tr->restart_count, 1U);
        } else {
            tr->missed_count = sat_add_u32(tr->missed_count, (uint32_t)(delta - 1U));
        }
    }

    tr->last_rx_ms = now_ms;
    tr->last_seq = seq;
    tr->rx_count = sat_add_u32(tr->rx_count, 1U);
}

CanFreshnessState can_freshness_check(const CanFreshnessTracker *tr, uint32_t now_ms) {
    if (tr == NULL || !tr->has_received) {
        return CAN_FRESH_NEVER_RX;
    }
    /* Unsigned subtraction safely handles uint32_t timer wraparound (~49.7 days) */
    uint32_t age_ms = (uint32_t)(now_ms - tr->last_rx_ms);
    return (age_ms <= tr->timeout_ms) ? CAN_FRESH_OK : CAN_FRESH_STALE;
}

const char *can_decode_status_name(CanDecodeStatus status) {
    switch (status) {
        case CAN_DEC_OK:                   return "OK";
        case CAN_DEC_ERR_NULL_ARG:         return "NULL_ARG";
        case CAN_DEC_ERR_BAD_ID:           return "BAD_ID";
        case CAN_DEC_ERR_BAD_DLC:          return "BAD_DLC";
        case CAN_DEC_ERR_SENTINEL_INVALID: return "SENTINEL_INVALID";
        case CAN_DEC_ERR_OUT_OF_RANGE:     return "OUT_OF_RANGE";
        case CAN_DEC_ERR_BAD_ENUM:         return "BAD_ENUM";
        default:                           return "UNKNOWN";
    }
}