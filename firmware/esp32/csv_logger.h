#ifndef CSV_LOGGER_H
#define CSV_LOGGER_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>

#include "can_decoder.h"

#define TELEMETRY_QUEUE_CAPACITY  32U
#define CSV_LINE_MAX_LEN          96U

typedef struct {
    uint32_t t_ms;
    uint32_t seq;
    uint32_t id;
    uint8_t dlc;
    uint8_t raw[CAN_MAX_DLC];
    bool valid;
} TelemetryRecord;

/* Non-blocking ring buffer with drop counter (PC counterpart to ESP32 xQueue) */
typedef struct {
    TelemetryRecord items[TELEMETRY_QUEUE_CAPACITY];
    size_t head;
    size_t tail;
    size_t count;
    uint32_t dropped_count;
} TelemetryQueue;

typedef struct {
    FILE *fp;
    uint32_t records_written;
    uint32_t write_errors;
} CsvLogger;

/* Queue operations */
void tq_init(TelemetryQueue *q);
bool tq_push(TelemetryQueue *q, const TelemetryRecord *rec);
bool tq_pop(TelemetryQueue *q, TelemetryRecord *out_rec);
size_t tq_count(const TelemetryQueue *q);
uint32_t tq_dropped(const TelemetryQueue *q);

/* Format a single CSV line: t_ms,seq,id,raw,valid */
bool csv_format_record(const TelemetryRecord *rec, char *out_buf, size_t out_size);

/* Write CSV log to disk on PC (or microSD via VFS in ESP-IDF) */
bool csv_logger_open(CsvLogger *log, const char *filepath);
bool csv_logger_write_record(CsvLogger *log, const TelemetryRecord *rec);
bool csv_logger_flush(CsvLogger *log);
bool csv_logger_close(CsvLogger *log);

#endif /* CSV_LOGGER_H */