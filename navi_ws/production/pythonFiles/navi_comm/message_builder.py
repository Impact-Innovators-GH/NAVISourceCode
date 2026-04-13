"""
message_builder.py — Convenience constructors for outgoing messages.

These are thin wrappers around Message() that ensure the correct type string
and payload format.  Use them instead of constructing Message objects directly
so that payload formats stay consistent.
"""

from __future__ import annotations
from .protocol import Message
from .constants import (
    MSG_CMD, MSG_ACK, MSG_DBG,
    CMD_PING, CMD_STOP, CMD_DRIVE, CMD_CONFIG,
)


def build_ping(seq: int) -> Message:
    """Send a PING — Arduino should reply with ACK carrying this seq."""
    return Message(msg_type=MSG_CMD, seq=seq, sensor_id="", data=[CMD_PING])


def build_stop(seq: int) -> Message:
    """Emergency stop command."""
    return Message(msg_type=MSG_CMD, seq=seq, sensor_id="", data=[CMD_STOP])


def build_drive(seq: int, left_pwm: int, right_pwm: int) -> Message:
    """
    Drive command.  PWM values are signed integers -255 to 255.
    Positive = forward, negative = reverse (convention matches motor driver).
    """
    left_pwm  = max(-255, min(255, left_pwm))
    right_pwm = max(-255, min(255, right_pwm))
    return Message(
        msg_type=MSG_CMD,
        seq=seq,
        sensor_id="",
        data=[CMD_DRIVE, str(left_pwm), str(right_pwm)],
    )


def build_config(seq: int, key: str, value: str) -> Message:
    """Set a named configuration parameter on the Arduino."""
    return Message(msg_type=MSG_CMD, seq=seq, sensor_id="", data=[CMD_CONFIG, key, value])


def build_ack(seq: int, acking_seq: int) -> Message:
    """Acknowledge a message from the Arduino."""
    return Message(msg_type=MSG_ACK, seq=seq, sensor_id="", data=[f"{acking_seq:03d}"])


def build_debug(seq: int, text: str) -> Message:
    """Send a human-readable debug string to the Arduino."""
    return Message(msg_type=MSG_DBG, seq=seq, sensor_id="", data=[text])
