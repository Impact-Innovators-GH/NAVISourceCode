"""
message_router.py — Dispatches received messages to registered handlers.

Usage:
    router = MessageRouter(mgr)
    router.register(MSG_HBT, on_heartbeat)
    router.register(MSG_DAT, on_sensor_data)
    router.spin_forever()           # blocking
    # or: router.spin(timeout=0.1)  # call in your own loop
"""

from __future__ import annotations

import logging
from typing import Callable, Optional

from .protocol import Message
from .serial_manager import SerialManager

logger = logging.getLogger(__name__)

HandlerFn = Callable[[Message], None]


class MessageRouter:
    """
    Pulls messages from a SerialManager and dispatches them to callbacks.

    Multiple handlers can be registered for the same message type — all are
    called in registration order.  An unhandled message type is logged at DEBUG
    level (not an error; the framework purposely ignores unknown types so new
    firmware features don't break old Python code).

    Adding a new sensor handler:
        router.register(MSG_DAT, my_handler)
        # Inside my_handler: check msg.sensor_id to distinguish sensors
    """

    def __init__(self, serial_mgr: SerialManager):
        self._serial: SerialManager = serial_mgr
        self._handlers: dict[str, list[HandlerFn]] = {}

    def register(self, msg_type: str, handler: HandlerFn) -> None:
        """Register a callback for a message type string (e.g. MSG_DAT)."""
        self._handlers.setdefault(msg_type, []).append(handler)

    def spin(self, timeout: float = 0.1) -> Optional[Message]:
        """
        Pull one message from the serial manager and dispatch it.
        Returns the message (or None if nothing arrived within timeout).
        Non-blocking relative to the rest of your loop.
        """
        msg = self._serial.recv(timeout=timeout)
        if msg is not None:
            self._dispatch(msg)
        return msg

    def spin_forever(self) -> None:
        """
        Block and continuously dispatch messages until KeyboardInterrupt.
        Suitable for a dedicated receive thread or a simple main loop.
        """
        logger.info("MessageRouter spinning")
        try:
            while True:
                self.spin(timeout=0.1)
        except KeyboardInterrupt:
            logger.info("MessageRouter stopped by KeyboardInterrupt")

    # ─── Internal ─────────────────────────────────────────────────────────────

    def _dispatch(self, msg: Message) -> None:
        handlers = self._handlers.get(msg.msg_type)
        if handlers:
            for h in handlers:
                try:
                    h(msg)
                except Exception as e:
                    logger.error("Handler for %s raised: %s", msg.msg_type, e)
        else:
            logger.debug("No handler for message type: %s", msg.msg_type)
