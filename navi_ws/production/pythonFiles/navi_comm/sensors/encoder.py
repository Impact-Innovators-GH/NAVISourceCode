"""
encoder.py — Parser for MSG_DAT / SENSOR_ENCODER messages.

Arduino payload format:
    left_ticks,right_ticks
    e.g. "1234,-567"
"""

from __future__ import annotations
from dataclasses import dataclass
from typing import Optional
from ..protocol import Message


@dataclass
class EncoderReading:
    left:  int   # Cumulative left wheel ticks (signed)
    right: int   # Cumulative right wheel ticks (signed)

    def __str__(self) -> str:
        return f"ENC  left={self.left:+d}  right={self.right:+d} ticks"


def parse_encoder(msg: Message) -> Optional[EncoderReading]:
    """
    Parse a DAT/ENC Message into an EncoderReading.
    Returns None if the message payload is malformed.
    """
    if len(msg.data) < 2:
        return None
    try:
        return EncoderReading(
            left=int(msg.data[0]),
            right=int(msg.data[1]),
        )
    except ValueError:
        return None
