"""
serial_manager.py — Threaded serial I/O engine.

SerialManager owns a pyserial port and runs two daemon threads:
  • RX thread: reads lines → decodes → pushes Message objects to an internal Queue
  • TX thread: pulls bytes from a write Queue → writes to Serial

All public methods are thread-safe.  Multiple application threads may call
send() concurrently; recv() may be called from any thread.
"""

from __future__ import annotations

import queue
import threading
import logging
from typing import Optional

import serial

from .protocol import Message, decode_message, encode_message
from .constants import BAUD_RATE

logger = logging.getLogger(__name__)


class SerialManager:
    """
    Manages a serial port connection to the Arduino.

    Usage:
        mgr = SerialManager("/dev/ttyACM0")
        mgr.open()
        mgr.send(build_ping(seq=0))
        msg = mgr.recv(timeout=2.0)
        mgr.close()

    Context manager is also supported:
        with SerialManager("/dev/ttyACM0") as mgr:
            ...
    """

    def __init__(self, port: str, baud: int = BAUD_RATE, timeout: float = 1.0):
        self._port    = port
        self._baud    = baud
        self._timeout = timeout
        self._ser: Optional[serial.Serial] = None
        self._rx_q: queue.Queue[Message] = queue.Queue()
        self._tx_q: queue.Queue[bytes]   = queue.Queue()
        self._running = False
        self._rx_thread: Optional[threading.Thread] = None
        self._tx_thread: Optional[threading.Thread] = None

    # ─── Connection lifecycle ─────────────────────────────────────────────────

    def open(self) -> None:
        """Open the serial port and start background threads."""
        self._ser = serial.Serial(
            port=self._port,
            baudrate=self._baud,
            timeout=self._timeout,
        )
        self._running = True
        self._rx_thread = threading.Thread(target=self._rx_worker, daemon=True, name="navi-rx")
        self._tx_thread = threading.Thread(target=self._tx_worker, daemon=True, name="navi-tx")
        self._rx_thread.start()
        self._tx_thread.start()
        logger.info("SerialManager opened %s @ %d baud", self._port, self._baud)

    def close(self) -> None:
        """Stop background threads and close the port."""
        self._running = False
        # Unblock the TX worker
        self._tx_q.put(b"")
        if self._rx_thread:
            self._rx_thread.join(timeout=2.0)
        if self._tx_thread:
            self._tx_thread.join(timeout=2.0)
        if self._ser and self._ser.is_open:
            self._ser.close()
        logger.info("SerialManager closed %s", self._port)

    def __enter__(self) -> "SerialManager":
        self.open()
        return self

    def __exit__(self, *_) -> None:
        self.close()

    # ─── Public I/O API ───────────────────────────────────────────────────────

    def send(self, msg: Message) -> None:
        """Enqueue a message for transmission. Non-blocking."""
        self._tx_q.put(encode_message(msg))

    def recv(self, timeout: float = 0.1) -> Optional[Message]:
        """
        Dequeue the next received message.
        Returns None if no message arrives within timeout seconds.
        """
        try:
            return self._rx_q.get(timeout=timeout)
        except queue.Empty:
            return None

    @property
    def is_open(self) -> bool:
        return self._ser is not None and self._ser.is_open

    # ─── Background workers ───────────────────────────────────────────────────

    def _rx_worker(self) -> None:
        """Read lines from Serial, decode them, push to rx_q."""
        while self._running:
            try:
                raw = self._ser.readline()
                if not raw:
                    continue
                line = raw.decode("utf-8", errors="replace")
                msg = decode_message(line)
                if msg is not None:
                    self._rx_q.put(msg)
                else:
                    logger.debug("RX: malformed line: %r", line.strip())
            except serial.SerialException as e:
                if self._running:
                    logger.error("RX serial error: %s", e)
                break
            except Exception as e:
                logger.error("RX unexpected error: %s", e)

    def _tx_worker(self) -> None:
        """Drain tx_q and write bytes to Serial."""
        while self._running:
            try:
                data = self._tx_q.get(timeout=0.1)
                if data and self._ser and self._ser.is_open:
                    self._ser.write(data)
                    self._ser.flush()
            except queue.Empty:
                continue
            except serial.SerialException as e:
                if self._running:
                    logger.error("TX serial error: %s", e)
                break
            except Exception as e:
                logger.error("TX unexpected error: %s", e)
