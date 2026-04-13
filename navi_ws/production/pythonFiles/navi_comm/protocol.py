"""
protocol.py — Message encoding/decoding for the navi_comm serial protocol.

Wire format (one UTF-8 line per message):
    TYPE,SEQ,SENSOR_ID,DATA...\n

Fields:
    TYPE      3-char string: HBT | DAT | CMD | ACK | ERR | DBG
    SEQ       3-digit zero-padded integer 000-999, wraps at 999
    SENSOR_ID sensor name string, or empty for non-sensor messages
    DATA      zero or more comma-separated value fields

Examples:
    HBT,001,,12345
    DAT,002,IMU,-0.01,9.80,0.02,0.001,-0.002,0.000
    CMD,003,,PING
    ACK,004,,003
    ERR,005,,UNKNOWN_CMD
"""

from __future__ import annotations
from dataclasses import dataclass, field
from typing import Optional
from .constants import SEQ_MAX


@dataclass
class Message:
    msg_type:  str          # One of MSG_HBT, MSG_DAT, etc.
    seq:       int          # 0–999
    sensor_id: str          # Sensor name or empty string
    data:      list[str] = field(default_factory=list)  # Remaining CSV fields

    def __str__(self) -> str:
        parts = [self.msg_type, f"{self.seq:03d}", self.sensor_id] + self.data
        return ",".join(parts)


def encode_message(msg: Message) -> bytes:
    """Encode a Message to a newline-terminated bytes object ready for Serial write."""
    return (str(msg) + "\n").encode("utf-8")


def decode_message(line: str) -> Optional[Message]:
    """
    Parse one line (with or without trailing \\r\\n) into a Message.
    Returns None if the line is malformed or empty.
    """
    line = line.strip()
    if not line:
        return None

    parts = line.split(",")
    if len(parts) < 3:
        return None  # Need at least TYPE, SEQ, SENSOR_ID

    msg_type  = parts[0]
    try:
        seq = int(parts[1])
    except ValueError:
        return None

    sensor_id = parts[2]
    data      = parts[3:]   # May be empty list

    return Message(msg_type=msg_type, seq=seq, sensor_id=sensor_id, data=data)


def next_seq(seq: int) -> int:
    """Increment sequence with wrap-around matching the Arduino side."""
    return 0 if seq >= SEQ_MAX else seq + 1


def seq_distance(a: int, b: int) -> int:
    """
    Signed distance from seq a to seq b accounting for wrap-around.
    Positive means b is ahead of a, negative means b is behind a.
    Used for drop-rate calculations in tests.
    """
    half = SEQ_MAX // 2
    diff = (b - a) % (SEQ_MAX + 1)
    return diff if diff <= half else diff - (SEQ_MAX + 1)
