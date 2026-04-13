"""
lidar.py — Placeholder parser for MSG_DAT / SENSOR_LIDAR messages.

The LIDAR sensor is not yet implemented on the Arduino side.  This file
exists so the import in sensors/__init__.py works and to document the
intended payload contract when it is added.

Planned Arduino payload format (ASCII, one scan point per message):
    angle_deg,distance_mm,quality
    e.g. "90.00,1234,200"

For high-rate scanning (thousands of points/second), the protocol can be
extended to use a binary envelope:  send a single MSG_DAT with sensor_id=LIDAR
where data[0]="BIN" and data[1]=<base64-encoded scan packet>.  The FrameScanner
on the Python side would then base64-decode and unpack the binary struct.
This upgrade requires no changes to SerialManager or MessageRouter.
"""

from __future__ import annotations
from dataclasses import dataclass, field
from typing import Optional
from ..protocol import Message


@dataclass
class LidarPacket:
    """One point or stub packet from the LIDAR sensor."""
    angle_deg:   float = 0.0
    distance_mm: float = 0.0
    quality:     int   = 0

    def __str__(self) -> str:
        return (
            f"LIDAR  angle={self.angle_deg:.2f}°  "
            f"dist={self.distance_mm:.1f}mm  quality={self.quality}"
        )


def parse_lidar(msg: Message) -> Optional[LidarPacket]:
    """
    Parse a DAT/LIDAR Message.
    Returns None if the payload is missing or malformed.
    """
    if len(msg.data) < 3:
        return None
    try:
        return LidarPacket(
            angle_deg=float(msg.data[0]),
            distance_mm=float(msg.data[1]),
            quality=int(msg.data[2]),
        )
    except ValueError:
        return None
