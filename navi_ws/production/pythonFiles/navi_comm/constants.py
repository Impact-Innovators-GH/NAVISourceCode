"""
constants.py — Wire protocol constants shared across the navi_comm package.
Keep in sync with arduino/navi_comm/protocol.h
"""

# ─── Baud rate ────────────────────────────────────────────────────────────────
BAUD_RATE = 115200

# ─── Message type strings ─────────────────────────────────────────────────────
MSG_HBT = "HBT"   # Heartbeat:   Arduino → Pi,  data[0] = uptime_ms string
MSG_DAT = "DAT"   # Sensor data: Arduino → Pi,  sensor_id = sensor name
MSG_CMD = "CMD"   # Command:     Pi → Arduino,  data[0] = command name
MSG_ACK = "ACK"   # Acknowledge: either dir,    data[0] = seq being acked
MSG_ERR = "ERR"   # Error:       either dir,    data[0] = code, data[1] = description
MSG_DBG = "DBG"   # Debug string: either dir,   data[0] = human text

# ─── Known sensor IDs ─────────────────────────────────────────────────────────
SENSOR_IMU      = "IMU"
SENSOR_ENCODER  = "ENC"
SENSOR_LIDAR    = "LIDAR"
SENSOR_ULTRA    = "ULTRA"

# ─── Known command names ──────────────────────────────────────────────────────
CMD_PING   = "PING"
CMD_STOP   = "STOP"
CMD_DRIVE  = "DRIVE"
CMD_CONFIG = "CONFIG"

# ─── Sequence number range ────────────────────────────────────────────────────
SEQ_MAX = 999
