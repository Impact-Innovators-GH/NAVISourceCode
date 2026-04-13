#ifndef PROTOCOL_H
#define PROTOCOL_H

#include <Arduino.h>

// ─── Baud rate ────────────────────────────────────────────────────────────────
// Change this one constant on both sides to scale up for high-rate sensors.
#define BAUD_RATE       115200

// ─── Message type strings ─────────────────────────────────────────────────────
// Keep in sync with pythonFiles/navi_comm/constants.py
#define MSG_HBT         "HBT"   // Heartbeat:  Arduino → Pi,  data = uptime_ms
#define MSG_DAT         "DAT"   // Sensor data: Arduino → Pi,  sensor_id = sensor name
#define MSG_CMD         "CMD"   // Command:     Pi → Arduino,  sensor_id = cmd name
#define MSG_ACK         "ACK"   // Acknowledge: either dir,    data = seq being acked
#define MSG_ERR         "ERR"   // Error:       either dir,    data = code,description
#define MSG_DBG         "DBG"   // Debug string: either dir,   data = human text

// ─── Known sensor IDs ─────────────────────────────────────────────────────────
#define SENSOR_IMU      "IMU"
#define SENSOR_ENCODER  "ENC"
#define SENSOR_LIDAR    "LIDAR"
#define SENSOR_ULTRA    "ULTRA"

// ─── Known command names ──────────────────────────────────────────────────────
#define CMD_PING        "PING"
#define CMD_STOP        "STOP"
#define CMD_DRIVE       "DRIVE"
#define CMD_CONFIG      "CONFIG"

// ─── Frame limits ─────────────────────────────────────────────────────────────
#define MAX_MSG_LEN     256     // Maximum total message length including newline
#define MAX_PAYLOAD_LEN 220     // Maximum data payload (rest is type+seq+sensor+commas)
#define SEQ_MAX         999

// ─── Wire format ──────────────────────────────────────────────────────────────
// Every message is one UTF-8 line terminated by '\n':
//
//   TYPE,SEQ,SENSOR_ID,DATA...\n
//
// Fields:
//   TYPE      3-char string: HBT | DAT | CMD | ACK | ERR | DBG
//   SEQ       3-digit zero-padded integer 000-999, wraps to 000
//   SENSOR_ID sensor name string, or empty string for non-sensor messages
//   DATA      zero or more comma-separated value fields
//
// Examples:
//   HBT,001,,12345\n              → heartbeat, seq 1, uptime 12345 ms
//   DAT,002,IMU,-0.01,9.80,0.02,0.001,-0.002,0.000\n
//   CMD,003,,PING\n               → ping command from Pi
//   ACK,004,,003\n                → ack for seq 003
//   ERR,005,,UNKNOWN_CMD\n

// ─── Parsed message struct ────────────────────────────────────────────────────
struct Message {
    char     type[8];           // MSG_HBT, MSG_DAT, etc.
    uint16_t seq;               // 0-999
    char     sensor_id[16];     // sensor name or empty
    char     data[MAX_PAYLOAD_LEN]; // raw data tail (everything after sensor_id field)
};

// ─── API ──────────────────────────────────────────────────────────────────────

/**
 * Send a message over Serial.
 *
 * @param type      One of MSG_HBT, MSG_DAT, MSG_CMD, MSG_ACK, MSG_ERR, MSG_DBG
 * @param seq       Sequence number 0-999
 * @param sensor_id Sensor name string, or "" for non-sensor messages
 * @param data      Data payload string (may contain commas), or ""
 */
void send_message(const char* type, uint16_t seq,
                  const char* sensor_id, const char* data);

/**
 * Parse a raw null-terminated line (without the trailing '\n') into a Message.
 *
 * @param raw   Input line, e.g. "DAT,002,IMU,9.81,0.00,0.00"
 * @param out   Output struct filled on success
 * @return      true on successful parse, false on malformed input
 */
bool parse_message(const char* raw, Message* out);

/**
 * Increment a sequence number with wrap-around at SEQ_MAX.
 */
inline uint16_t next_seq(uint16_t seq) {
    return (seq >= SEQ_MAX) ? 0 : seq + 1;
}

#endif // PROTOCOL_H
