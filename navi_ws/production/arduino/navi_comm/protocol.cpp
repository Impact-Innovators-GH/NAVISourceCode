#include "protocol.h"
#include <stdio.h>
#include <string.h>

// ─── send_message ─────────────────────────────────────────────────────────────

void send_message(const char* type, uint16_t seq,
                  const char* sensor_id, const char* data) {
    // Build into a stack buffer so we do one Serial.println() call
    char buf[MAX_MSG_LEN];

    // TYPE,SEQ,SENSOR_ID,DATA
    if (data != nullptr && data[0] != '\0') {
        snprintf(buf, sizeof(buf), "%s,%03u,%s,%s",
                 type, (unsigned)seq, sensor_id, data);
    } else {
        snprintf(buf, sizeof(buf), "%s,%03u,%s",
                 type, (unsigned)seq, sensor_id);
    }

    Serial.println(buf);   // println appends \r\n; Python strips it
}

// ─── parse_message ────────────────────────────────────────────────────────────
//
// Splits "TYPE,SEQ,SENSOR_ID,DATA..." by comma.
// We do this manually (no strtok) to avoid re-entrancy issues and to keep
// the data tail intact (it may contain its own commas).

bool parse_message(const char* raw, Message* out) {
    if (raw == nullptr || out == nullptr) return false;

    const char* p = raw;

    // ── Field 0: TYPE ──────────────────────────────────────────────────────
    const char* comma1 = strchr(p, ',');
    if (comma1 == nullptr) return false;
    size_t type_len = (size_t)(comma1 - p);
    if (type_len == 0 || type_len >= sizeof(out->type)) return false;
    memcpy(out->type, p, type_len);
    out->type[type_len] = '\0';

    // ── Field 1: SEQ ───────────────────────────────────────────────────────
    p = comma1 + 1;
    const char* comma2 = strchr(p, ',');
    if (comma2 == nullptr) return false;
    out->seq = (uint16_t)atoi(p);

    // ── Field 2: SENSOR_ID ─────────────────────────────────────────────────
    p = comma2 + 1;
    const char* comma3 = strchr(p, ',');

    if (comma3 == nullptr) {
        // No data field — sensor_id is the rest of the string
        size_t sid_len = strlen(p);
        if (sid_len >= sizeof(out->sensor_id)) sid_len = sizeof(out->sensor_id) - 1;
        memcpy(out->sensor_id, p, sid_len);
        out->sensor_id[sid_len] = '\0';
        out->data[0] = '\0';
    } else {
        size_t sid_len = (size_t)(comma3 - p);
        if (sid_len >= sizeof(out->sensor_id)) sid_len = sizeof(out->sensor_id) - 1;
        memcpy(out->sensor_id, p, sid_len);
        out->sensor_id[sid_len] = '\0';

        // ── Field 3+: DATA (everything after the third comma) ──────────────
        p = comma3 + 1;
        size_t data_len = strlen(p);
        if (data_len >= sizeof(out->data)) data_len = sizeof(out->data) - 1;
        memcpy(out->data, p, data_len);
        out->data[data_len] = '\0';
    }

    return true;
}
