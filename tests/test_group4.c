#include <limits.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "../firmware/esp32/can_decoder.h"
#include "../firmware/esp32/csv_logger.h"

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

static void test_decode_energy_0x181_positive_and_negative(void) {
    /* V = 48.25 V (4825 = 0x12D9), I = +15.30 A (1530 = 0x05FA), E = 123.456 Wh (123456 = 0x0001E240) */
    CanFrame f = {
        .id = CAN_ID_ENERGY,
        .dlc = 8U,
        .data = { 0xD9U, 0x12U, 0xFAU, 0x05U, 0x40U, 0xE2U, 0x01U, 0x00U },
        .rx_time_ms = 1000U
    };

    CanMsgEnergy msg = can_decode_energy(&f);
    EXPECT_TRUE(msg.valid && msg.status == CAN_DEC_OK);
    EXPECT_NEAR(msg.voltage_v, 48.25f, 0.001f);
    EXPECT_NEAR(msg.current_a, 15.30f, 0.001f);
    EXPECT_NEAR(msg.power_w, 48.25f * 15.30f, 0.05f);
    EXPECT_NEAR(msg.energy_wh, 123.456f, 0.001f);

    /* Negative current: -12.50 A (-1250 = 0xFB1E) */
    f.data[2] = 0x1EU;
    f.data[3] = 0xFBU;
    msg = can_decode_energy(&f);
    EXPECT_TRUE(msg.valid && msg.status == CAN_DEC_OK);
    EXPECT_NEAR(msg.current_a, -12.50f, 0.001f);

    /* Short DLC -> error */
    f.dlc = 6U;
    msg = can_decode_energy(&f);
    EXPECT_TRUE(!msg.valid && msg.status == CAN_DEC_ERR_BAD_DLC);

    /* Invalid sentinel (0xFFFF in voltage) -> error */
    f.dlc = 8U;
    f.data[0] = 0xFFU;
    f.data[1] = 0xFFU;
    msg = can_decode_energy(&f);
    EXPECT_TRUE(!msg.valid && msg.status == CAN_DEC_ERR_SENTINEL_INVALID);

    /* Wrong ID and NULL pointer */
    f.id = 0x180U;
    EXPECT_TRUE(can_decode_energy(&f).status == CAN_DEC_ERR_BAD_ID);
    EXPECT_TRUE(can_decode_energy(NULL).status == CAN_DEC_ERR_NULL_ARG);
}

static void test_decode_status_0x180_and_temp_0x182(void) {
    /* 0x180: state=2 (DRIVE), faults=0x0005, seq=255 */
    CanFrame fs = {
        .id = CAN_ID_STATUS,
        .dlc = 4U,
        .data = { 2U, 0x05U, 0x00U, 255U, 0U, 0U, 0U, 0U },
        .rx_time_ms = 500U
    };
    CanMsgStatus st = can_decode_status(&fs);
    EXPECT_TRUE(st.valid && st.status == CAN_DEC_OK);
    EXPECT_TRUE(st.vehicle_state == 2U);
    EXPECT_TRUE(st.fault_bits == 0x0005U);
    EXPECT_TRUE(st.seq == 255U);

    /* Invalid state enum = 9 */
    fs.data[0] = 9U;
    EXPECT_TRUE(can_decode_status(&fs).status == CAN_DEC_ERR_BAD_ENUM);

    /* 0x182: motor=45.5 C (455=0x01C7), inv=-5.0 C (-50=0xFFCE), speed=32.45 km/h (3245=0x0CAD), flags=0x07 */
    CanFrame ft = {
        .id = CAN_ID_TEMP_SPEED,
        .dlc = 7U,
        .data = { 0xC7U, 0x01U, 0xCEU, 0xFFU, 0xADU, 0x0CU, 0x07U, 0U },
        .rx_time_ms = 600U
    };
    CanMsgTempSpeed ts = can_decode_temp_speed(&ft);
    EXPECT_TRUE(ts.valid && ts.status == CAN_DEC_OK);
    EXPECT_NEAR(ts.motor_temp_c, 45.5f, 0.01f);
    EXPECT_NEAR(ts.inverter_temp_c, -5.0f, 0.01f);
    EXPECT_NEAR(ts.speed_kmh, 32.45f, 0.01f);
    EXPECT_TRUE(ts.validity_flags == 0x07U);

    /* Over-temperature above physical limit (200.0 C = 2000 = 0x07D0) */
    ft.data[0] = 0xD0U;
    ft.data[1] = 0x07U;
    EXPECT_TRUE(can_decode_temp_speed(&ft).status == CAN_DEC_ERR_OUT_OF_RANGE);
}

static void test_freshness_and_counter_wraparound(void) {
    CanFreshnessTracker tr;
    can_freshness_init(&tr, 300U);

    /* Before first frame -> NEVER_RX */
    EXPECT_TRUE(can_freshness_check(&tr, 100U) == CAN_FRESH_NEVER_RX);

    /* Received seq=255 at t=1000 */
    can_freshness_on_rx(&tr, 1000U, 255U);
    EXPECT_TRUE(can_freshness_check(&tr, 1300U) == CAN_FRESH_OK);
    EXPECT_TRUE(can_freshness_check(&tr, 1301U) == CAN_FRESH_STALE);

    /* Normal counter wraparound 255 -> 0: 0 missed, 0 restarts */
    can_freshness_on_rx(&tr, 1100U, 0U);
    EXPECT_TRUE(tr.missed_count == 0U);
    EXPECT_TRUE(tr.restart_count == 0U);
    EXPECT_TRUE(tr.duplicate_count == 0U);

    /* Duplicate seq=0 */
    can_freshness_on_rx(&tr, 1200U, 0U);
    EXPECT_TRUE(tr.duplicate_count == 1U);

    /* Two missed frames: 0 -> 3 (1 and 2 skipped) */
    can_freshness_on_rx(&tr, 1300U, 3U);
    EXPECT_TRUE(tr.missed_count == 2U);

    /* Sender restart: 3 -> 0 */
    can_freshness_on_rx(&tr, 1400U, 0U);
    EXPECT_TRUE(tr.restart_count == 1U);

    /* uint32_t timer wraparound: rx at UINT32_MAX - 50, check at t = 100 (age 151 ms <= 300) */
    can_freshness_init(&tr, 300U);
    can_freshness_on_rx(&tr, UINT32_MAX - 50U, 10U);
    EXPECT_TRUE(can_freshness_check(&tr, 100U) == CAN_FRESH_OK);
    EXPECT_TRUE(can_freshness_check(&tr, 260U) == CAN_FRESH_STALE);
}

static void test_queue_fifo_and_drop_counter(void) {
    TelemetryQueue q;
    tq_init(&q);
    EXPECT_TRUE(tq_count(&q) == 0U && tq_dropped(&q) == 0U);

    TelemetryRecord rec = {
        .t_ms = 0U,
        .seq = 0U,
        .id = CAN_ID_ENERGY,
        .dlc = 8U,
        .raw = { 1U, 2U, 3U, 4U, 5U, 6U, 7U, 8U },
        .valid = true
    };

    /* Fill queue to capacity (32 items) */
    for (uint32_t i = 0U; i < TELEMETRY_QUEUE_CAPACITY; i++) {
        rec.t_ms = i * 100U;
        rec.seq = i;
        EXPECT_TRUE(tq_push(&q, &rec));
    }
    EXPECT_TRUE(tq_count(&q) == TELEMETRY_QUEUE_CAPACITY);
    EXPECT_TRUE(tq_dropped(&q) == 0U);

    /* 3 more pushes while full -> dropped, dropped_count == 3 */
    EXPECT_TRUE(!tq_push(&q, &rec));
    EXPECT_TRUE(!tq_push(&q, &rec));
    EXPECT_TRUE(!tq_push(&q, &rec));
    EXPECT_TRUE(tq_dropped(&q) == 3U);

    /* Pop in strict FIFO order */
    TelemetryRecord out = { 0 };
    EXPECT_TRUE(tq_pop(&q, &out));
    EXPECT_TRUE(out.seq == 0U && out.t_ms == 0U);
    EXPECT_TRUE(tq_count(&q) == TELEMETRY_QUEUE_CAPACITY - 1U);

    /* Invalid DLC=9 must be rejected */
    rec.dlc = 9U;
    EXPECT_TRUE(!tq_push(&q, &rec));
}

static void test_csv_format_and_file_roundtrip(void) {
    TelemetryRecord rec = {
        .t_ms = 1050U,
        .seq = 42U,
        .id = CAN_ID_ENERGY,
        .dlc = 8U,
        .raw = { 0xD9U, 0x12U, 0xFAU, 0x05U, 0x40U, 0xE2U, 0x01U, 0x00U },
        .valid = true
    };

    char line[CSV_LINE_MAX_LEN];
    EXPECT_TRUE(csv_format_record(&rec, line, sizeof(line)));
    EXPECT_TRUE(strcmp(line, "1050,42,0x181,D912FA0540E20100,1") == 0);

    /* Guard against undersized output buffer */
    char tiny[10];
    EXPECT_TRUE(!csv_format_record(&rec, tiny, sizeof(tiny)));

    /* Write to disk and verify roundtrip read */
    const char *path = "test_group4_log.csv";
    CsvLogger log;
    EXPECT_TRUE(csv_logger_open(&log, path));
    EXPECT_TRUE(csv_logger_write_record(&log, &rec));

    TelemetryRecord rec_bad = rec;
    rec_bad.t_ms = 1150U;
    rec_bad.seq = 43U;
    rec_bad.dlc = 2U;
    rec_bad.raw[0] = 0xAAU;
    rec_bad.raw[1] = 0x55U;
    rec_bad.valid = false;
    EXPECT_TRUE(csv_logger_write_record(&log, &rec_bad));
    EXPECT_TRUE(csv_logger_flush(&log));
    EXPECT_TRUE(log.records_written == 2U && log.write_errors == 0U);
    EXPECT_TRUE(csv_logger_close(&log));

    FILE *fp = fopen(path, "r");
    EXPECT_TRUE(fp != NULL);
    if (fp != NULL) {
        char buf[128];
        EXPECT_TRUE(fgets(buf, (int)sizeof(buf), fp) != NULL);
        EXPECT_TRUE(strcmp(buf, "t_ms,seq,id,raw,valid\n") == 0);

        EXPECT_TRUE(fgets(buf, (int)sizeof(buf), fp) != NULL);
        EXPECT_TRUE(strcmp(buf, "1050,42,0x181,D912FA0540E20100,1\n") == 0);

        EXPECT_TRUE(fgets(buf, (int)sizeof(buf), fp) != NULL);
        EXPECT_TRUE(strcmp(buf, "1150,43,0x181,AA55,0\n") == 0);

        (void)fclose(fp);
    }
    (void)remove(path);
}

int main(void) {
    test_decode_energy_0x181_positive_and_negative();
    test_decode_status_0x180_and_temp_0x182();
    test_freshness_and_counter_wraparound();
    test_queue_fifo_and_drop_counter();
    test_csv_format_and_file_roundtrip();

    printf("Group 4 Tests run: %d, Failed: %d\n", tests_run, tests_failed);
    return (tests_failed == 0) ? EXIT_SUCCESS : EXIT_FAILURE;
}