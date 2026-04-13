"""
imu.py — Parser for MSG_DAT / SENSOR_IMU messages.

Arduino payload format (BNO055):
    ax,ay,az,gx,gy,gz,qw,qx,qy,qz
    e.g. "-0.0100,9.8100,0.0200,0.0010,-0.0020,0.0010,1.0000,0.0000,0.0000,0.0000"
"""

from __future__ import annotations
from dataclasses import dataclass
from typing import Optional
from ..protocol import Message


@dataclass
class ImuReading:
    ax: float   # Accelerometer X (m/s²)
    ay: float   # Accelerometer Y (m/s²)
    az: float   # Accelerometer Z (m/s²)
    gx: float   # Gyroscope X (rad/s)
    gy: float   # Gyroscope Y (rad/s)
    gz: float   # Gyroscope Z (rad/s)
    qw: float   # Orientation quaternion W
    qx: float   # Orientation quaternion X
    qy: float   # Orientation quaternion Y
    qz: float   # Orientation quaternion Z

    def __str__(self) -> str:
        return (
            f"IMU  accel=({self.ax:+.3f}, {self.ay:+.3f}, {self.az:+.3f}) m/s²  "
            f"gyro=({self.gx:+.4f}, {self.gy:+.4f}, {self.gz:+.4f}) rad/s  "
            f"quat=({self.qw:+.4f}, {self.qx:+.4f}, {self.qy:+.4f}, {self.qz:+.4f})"
        )


def parse_imu(msg: Message) -> Optional[ImuReading]:
    """
    Parse a DAT/IMU Message into an ImuReading.
    Returns None if the message payload is malformed.
    """
    if len(msg.data) < 10:
        return None
    try:
        return ImuReading(
            ax=float(msg.data[0]),
            ay=float(msg.data[1]),
            az=float(msg.data[2]),
            gx=float(msg.data[3]),
            gy=float(msg.data[4]),
            gz=float(msg.data[5]),
            qw=float(msg.data[6]),
            qx=float(msg.data[7]),
            qy=float(msg.data[8]),
            qz=float(msg.data[9]),
        )
    except ValueError:
        return None
