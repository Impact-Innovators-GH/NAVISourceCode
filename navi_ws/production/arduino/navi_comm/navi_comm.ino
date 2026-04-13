// navi_comm.ino
// ─────────────────────────────────────────────────────────────────────────────
// Serial communication framework — Arduino Uno R4 Minima
//
// Responsibilities:
//   • Receive newline-terminated messages from the Raspberry Pi
//   • Parse and dispatch them to registered command handlers
//   • Periodically broadcast sensor data and heartbeat
//
// To add a new sensor:
//   1. Add its read/format functions to sensors.h / sensors.cpp
//   2. Add a timer variable below and a send block in loop()
//   3. That's it — no changes to protocol or message_handler needed
// ─────────────────────────────────────────────────────────────────────────────

#include "protocol.h"
#include "message_handler.h"
#include "sensors.h"
#include "motors.h"

// ─── Globals ──────────────────────────────────────────────────────────────────

MessageHandler handler;

// Rolling sequence number for outgoing messages (shared across all senders)
static uint16_t tx_seq = 0;

// Serial line-receive buffer
static char     rx_buf[MAX_MSG_LEN];
static uint16_t rx_pos = 0;

// ─── Periodic send intervals (milliseconds) ───────────────────────────────────
static const uint32_t HEARTBEAT_INTERVAL_MS = 1000;
static const uint32_t IMU_INTERVAL_MS       = 50;    // 20 Hz
static const uint32_t ENCODER_INTERVAL_MS   = 100;   // 10 Hz
static const uint32_t ULTRASONIC_INTERVAL_MS= 200;   //  5 Hz

static uint32_t last_heartbeat_ms  = 0;
static uint32_t last_imu_ms        = 0;
static uint32_t last_encoder_ms    = 0;
static uint32_t last_ultrasonic_ms = 0;

// ─── Command handlers ─────────────────────────────────────────────────────────

void on_cmd(const Message& msg) {
    // msg.data holds the command name and any arguments after it,
    // e.g. data = "PING" or data = "DRIVE,150,-150"

    if (strncmp(msg.data, CMD_PING, strlen(CMD_PING)) == 0) {
        // Reply with ACK carrying the incoming seq number
        char ack_data[16];
        snprintf(ack_data, sizeof(ack_data), "%03u", msg.seq);
        send_message(MSG_ACK, tx_seq, "", ack_data);
        tx_seq = next_seq(tx_seq);

    } else if (strncmp(msg.data, CMD_STOP, strlen(CMD_STOP)) == 0) {
        motor_stop();
        char ack_data[16];
        snprintf(ack_data, sizeof(ack_data), "%03u", msg.seq);
        send_message(MSG_ACK, tx_seq, "", ack_data);
        tx_seq = next_seq(tx_seq);

    } else if (strncmp(msg.data, CMD_DRIVE, strlen(CMD_DRIVE)) == 0) {
        // Expected format: "DRIVE,<left_pwm>,<right_pwm>"
        // e.g. data = "DRIVE,150,-150"
        int left_pwm = 0, right_pwm = 0;
        sscanf(msg.data, "DRIVE,%d,%d", &left_pwm, &right_pwm);
        motor_drive(left_pwm, right_pwm);
        char ack_data[16];
        snprintf(ack_data, sizeof(ack_data), "%03u", msg.seq);
        send_message(MSG_ACK, tx_seq, "", ack_data);
        tx_seq = next_seq(tx_seq);

    } else {
        // Unknown command
        char err[48];
        snprintf(err, sizeof(err), "UNKNOWN_CMD,%s", msg.data);
        send_message(MSG_ERR, tx_seq, "", err);
        tx_seq = next_seq(tx_seq);
    }
}

void on_dbg(const Message& msg) {
    // Echo debug messages back with a prefix so we can see them on both ends
    char echo[MAX_PAYLOAD_LEN];
    snprintf(echo, sizeof(echo), "ECHO:%s", msg.data);
    send_message(MSG_DBG, tx_seq, "", echo);
    tx_seq = next_seq(tx_seq);
}

// ─── setup ────────────────────────────────────────────────────────────────────

void setup() {
    Serial.begin(BAUD_RATE);
    // Note: while (!Serial) omitted — blocks forever on Zephyr USB CDC.
    // On the R4 Minima (production) this line can be restored if needed.

    // Initialise motor driver
    motor_init();

    // Initialise sensor subsystems (stubs until real hardware is connected)
    imu_init();
    encoder_init();
    ultrasonic_init();

    // Register incoming message handlers
    handler.register_handler(MSG_CMD, on_cmd);
    handler.register_handler(MSG_DBG, on_dbg);

    // Brief startup message — useful when connecting a serial terminal
    send_message(MSG_DBG, tx_seq, "", "navi_comm ready");
    tx_seq = next_seq(tx_seq);
}

// ─── loop ─────────────────────────────────────────────────────────────────────

void loop() {
    // ── 1. Receive and dispatch incoming messages ──────────────────────────
    while (Serial.available()) {
        char c = (char)Serial.read();

        if (c == '\n' || c == '\r') {
            if (rx_pos > 0) {
                rx_buf[rx_pos] = '\0';
                Message m;
                if (parse_message(rx_buf, &m)) {
                    handler.dispatch(m);
                } else {
                    send_message(MSG_ERR, tx_seq, "", "PARSE_FAIL");
                    tx_seq = next_seq(tx_seq);
                }
                rx_pos = 0;
            }
        } else {
            if (rx_pos < MAX_MSG_LEN - 1) {
                rx_buf[rx_pos++] = c;
            } else {
                // Overflow — discard and report
                rx_pos = 0;
                send_message(MSG_ERR, tx_seq, "", "RX_OVERFLOW");
                tx_seq = next_seq(tx_seq);
            }
        }
    }

    // ── 2. Periodic outgoing messages ─────────────────────────────────────
    uint32_t now = millis();

    // Heartbeat
    if (now - last_heartbeat_ms >= HEARTBEAT_INTERVAL_MS) {
        last_heartbeat_ms = now;
        char uptime[16];
        snprintf(uptime, sizeof(uptime), "%lu", (unsigned long)now);
        send_message(MSG_HBT, tx_seq, "", uptime);
        tx_seq = next_seq(tx_seq);
    }

    // IMU data
    if (now - last_imu_ms >= IMU_INTERVAL_MS) {
        last_imu_ms = now;
        ImuData imu = imu_read();
        char payload[MAX_PAYLOAD_LEN];
        format_imu_payload(imu, payload, sizeof(payload));
        send_message(MSG_DAT, tx_seq, SENSOR_IMU, payload);
        tx_seq = next_seq(tx_seq);
    }

    // Encoder data
    if (now - last_encoder_ms >= ENCODER_INTERVAL_MS) {
        last_encoder_ms = now;
        EncoderData enc = encoder_read();
        char payload[MAX_PAYLOAD_LEN];
        format_encoder_payload(enc, payload, sizeof(payload));
        send_message(MSG_DAT, tx_seq, SENSOR_ENCODER, payload);
        tx_seq = next_seq(tx_seq);
    }

    // Ultrasonic data
    if (now - last_ultrasonic_ms >= ULTRASONIC_INTERVAL_MS) {
        last_ultrasonic_ms = now;
        UltrasonicData ultra = ultrasonic_read();
        char payload[MAX_PAYLOAD_LEN];
        format_ultrasonic_payload(ultra, payload, sizeof(payload));
        send_message(MSG_DAT, tx_seq, SENSOR_ULTRA, payload);
        tx_seq = next_seq(tx_seq);
    }

    // ── 3. Add future sensors here — one if-block per sensor ──────────────
    // if (now - last_lidar_ms >= LIDAR_INTERVAL_MS) { ... }
}
