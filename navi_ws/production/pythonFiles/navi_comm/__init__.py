"""
navi_comm — Serial communication framework for Arduino ↔ Raspberry Pi.

Quick start:
    from navi_comm import SerialManager, MessageRouter
    from navi_comm.constants import MSG_HBT, MSG_DAT
    from navi_comm.message_builder import build_ping
    from navi_comm.protocol import next_seq

    seq = 0
    with SerialManager("/dev/ttyACM0") as mgr:
        router = MessageRouter(mgr)
        router.register(MSG_HBT, lambda m: print("heartbeat", m.data))
        router.register(MSG_DAT, lambda m: print("data", m.sensor_id, m.data))

        mgr.send(build_ping(seq))
        seq = next_seq(seq)

        router.spin_forever()
"""

from .serial_manager import SerialManager
from .message_router import MessageRouter
from .protocol import Message, encode_message, decode_message, next_seq
from .message_builder import build_ping, build_stop, build_drive, build_config, build_ack
from . import constants
from . import sensors

__all__ = [
    "SerialManager",
    "MessageRouter",
    "Message",
    "encode_message",
    "decode_message",
    "next_seq",
    "build_ping",
    "build_stop",
    "build_drive",
    "build_config",
    "build_ack",
    "constants",
    "sensors",
]
