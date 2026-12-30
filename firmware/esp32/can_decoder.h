#ifndef CAN_DECODER_H
#define CAN_DECODER_H

#include <stdbool.h>
#include <stdint.h>

/* Draft message IDs from the ALECTED plan (TODO Group 3: confirm in DBC) */
#define CAN_ID_STATUS           0x180U
#define CAN_ID_ENERGY           0x181U
#define CAN_ID_TEMP_SPEED       0x182U

#define CAN_MAX_DLC             8U
#define CAN_STD_ID_MAX          0x7FFU

/* Telemetry freshness timeout per plan: 300 ms at 100 ms publish period */
#define CAN_DEFAULT_TIMEOUT_MS  300U

/* TODO (Group 3 DBC): confirm physical limits and invalid sentinel values */
#define CAN_ENERGY_V_MAX        100.0f
#define CAN_ENERGY_I_MAX_ABS    200.0f
#define CAN_TEMP_MIN_C          (-40.0f)
#define CAN_TEMP_MAX_C          150.0f
#define CAN_SPEED_MAX_KMH       120.0f

typedef enum {
    CAN_DEC_OK = 0,
    CAN_DEC_ERR_NULL_ARG,
    CAN_DEC_ERR_BAD_ID,
    CAN_DEC_ERR_BAD_DLC,
    CAN_DEC_ERR_SENTINEL_INVALID,
    CAN_DEC_ERR_OUT_OF_RANGE,
    CAN_DEC_ERR_BAD_ENUM
} CanDecodeStatus;

typedef enum {
    CAN_FRESH_NEVER_RX = 0,
    CAN_FRESH_OK,
    CAN_FRESH_STALE
} CanFreshnessState;

typedef struct {
    uint32_t id;
    uint8_t dlc;
    uint8_t data[CAN_MAX_DLC];
    uint32_t rx_time_ms;
} CanFrame;

/* 0x180 Status (TODO DBC: byte0=state, byte1..2=fault_bits LE, byte3=seq) */
typedef struct {
    uint8_t vehicle_state;   /* 0=SAFE, 1=READY, 2=DRIVE, 3=FAULT */
    uint16_t fault_bits;
    uint8_t seq;
    bool valid;
    CanDecodeStatus status;
} CanMsgStatus;

/* 0x181 Energy (TODO DBC: u16 V*0.01, i16 I*0.01, u32 Wh*0.001, all LE) */
typedef struct {
    float voltage_v;
    float current_a;
    float power_w;
    float energy_wh;
    bool valid;
    CanDecodeStatus status;
} CanMsgEnergy;

/* 0x182 Temp & Speed (TODO DBC: i16 T_mot*0.1, i16 T_inv*0.1, u16 kmh*0.01, u8 flags) */
typedef struct {
    float motor_temp_c;
    float inverter_temp_c;
    float speed_kmh;
    uint8_t validity_flags;  /* bit0=motor_temp, bit1=inv_temp, bit2=speed */
    bool valid;
    CanDecodeStatus status;
} CanMsgTempSpeed;

/* Freshness and sequence counter tracker for a single CAN message */
typedef struct {
    bool has_received;
    uint32_t last_rx_ms;
    uint32_t timeout_ms;
    uint8_t last_seq;
    uint32_t rx_count;
    uint32_t missed_count;
    uint32_t duplicate_count;
    uint32_t restart_count;
} CanFreshnessTracker;

bool can_frame_is_valid(const CanFrame *frame);

CanMsgStatus can_decode_status(const CanFrame *frame);
CanMsgEnergy can_decode_energy(const CanFrame *frame);
CanMsgTempSpeed can_decode_temp_speed(const CanFrame *frame);

void can_freshness_init(CanFreshnessTracker *tr, uint32_t timeout_ms);
void can_freshness_on_rx(CanFreshnessTracker *tr, uint32_t now_ms, uint8_t seq);
CanFreshnessState can_freshness_check(const CanFreshnessTracker *tr, uint32_t now_ms);

const char *can_decode_status_name(CanDecodeStatus status);

#endif /* CAN_DECODER_H */