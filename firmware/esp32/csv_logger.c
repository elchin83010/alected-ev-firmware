#include "csv_logger.h"

#include <inttypes.h>
#include <limits.h>
#include <string.h>

static const char k_hex_chars[] = "0123456789ABCDEF";
static const char k_csv_header[] = "t_ms,seq,id,raw,valid\n";

void tq_init(TelemetryQueue *q) {
    if (q == NULL) {
        return;
    }
    memset(q, 0, sizeof(*q));
}

bool tq_push(TelemetryQueue *q, const TelemetryRecord *rec) {
    if (q == NULL || rec == NULL) {
        return false;
    }
    if (rec->dlc > CAN_MAX_DLC || rec->id > CAN_STD_ID_MAX) {
        return false;
    }
    if (q->count >= TELEMETRY_QUEUE_CAPACITY) {
        if (q->dropped_count < UINT32_MAX) {
            q->dropped_count++;
        }
        return false;
    }

    q->items[q->tail] = *rec;
    q->tail = (q->tail + 1U) % TELEMETRY_QUEUE_CAPACITY;
    q->count++;
    return true;
}

bool tq_pop(TelemetryQueue *q, TelemetryRecord *out_rec) {
    if (q == NULL || out_rec == NULL || q->count == 0U) {
        return false;
    }

    *out_rec = q->items[q->head];
    q->head = (q->head + 1U) % TELEMETRY_QUEUE_CAPACITY;
    q->count--;
    return true;
}

size_t tq_count(const TelemetryQueue *q) {
    return (q != NULL) ? q->count : 0U;
}

uint32_t tq_dropped(const TelemetryQueue *q) {
    return (q != NULL) ? q->dropped_count : 0U;
}

bool csv_format_record(const TelemetryRecord *rec, char *out_buf, size_t out_size) {
    if (rec == NULL || out_buf == NULL || out_size == 0U) {
        return false;
    }
    if (rec->dlc > CAN_MAX_DLC || rec->id > CAN_STD_ID_MAX) {
        return false;
    }

    char hex_raw[(CAN_MAX_DLC * 2U) + 1U];
    for (uint8_t i = 0U; i < rec->dlc; i++) {
        uint8_t byte = rec->raw[i];
        hex_raw[(size_t)i * 2U] = k_hex_chars[(byte >> 4U) & 0x0FU];
        hex_raw[((size_t)i * 2U) + 1U] = k_hex_chars[byte & 0x0FU];
    }
    hex_raw[(size_t)rec->dlc * 2U] = '\0';

    int written = snprintf(out_buf, out_size,
                           "%" PRIu32 ",%" PRIu32 ",0x%03" PRIX32 ",%s,%u",
                           rec->t_ms,
                           rec->seq,
                           rec->id,
                           hex_raw,
                           rec->valid ? 1U : 0U);

    if (written < 0 || (size_t)written >= out_size) {
        out_buf[0] = '\0';
        return false;
    }
    return true;
}

bool csv_logger_open(CsvLogger *log, const char *filepath) {
    if (log == NULL || filepath == NULL || filepath[0] == '\0') {
        return false;
    }

    memset(log, 0, sizeof(*log));
    FILE *fp = fopen(filepath, "w");
    if (fp == NULL) {
        return false;
    }

    if (fputs(k_csv_header, fp) == EOF || ferror(fp) != 0) {
        (void)fclose(fp);
        return false;
    }

    log->fp = fp;
    return true;
}

bool csv_logger_write_record(CsvLogger *log, const TelemetryRecord *rec) {
    if (log == NULL || log->fp == NULL || rec == NULL) {
        return false;
    }

    char line[CSV_LINE_MAX_LEN];
    if (!csv_format_record(rec, line, sizeof(line))) {
        if (log->write_errors < UINT32_MAX) {
            log->write_errors++;
        }
        return false;
    }

    if (fprintf(log->fp, "%s\n", line) < 0 || ferror(log->fp) != 0) {
        if (log->write_errors < UINT32_MAX) {
            log->write_errors++;
        }
        return false;
    }

    if (log->records_written < UINT32_MAX) {
        log->records_written++;
    }
    return true;
}

bool csv_logger_flush(CsvLogger *log) {
    if (log == NULL || log->fp == NULL) {
        return false;
    }
    if (fflush(log->fp) != 0) {
        if (log->write_errors < UINT32_MAX) {
            log->write_errors++;
        }
        return false;
    }
    return true;
}

bool csv_logger_close(CsvLogger *log) {
    if (log == NULL || log->fp == NULL) {
        return false;
    }
    int rc = fclose(log->fp);
    log->fp = NULL;
    return (rc == 0);
}