#!/usr/bin/env python3
"""
test_connection.py — End-to-end serial communication test.

Runs a structured sequence of tests against a live Arduino running navi_comm.ino
and reports pass/fail for each stage.

Usage:
    python test_connection.py --port /dev/ttyACM0
    python test_connection.py --port /dev/ttyACM0 --baud 115200 --timeout 10

Exit codes:
    0  All tests passed
    1  One or more tests failed
    2  Could not open serial port
"""

import argparse
import sys
import time
from typing import Optional

# Allow running from pythonFiles/ directly without installing the package
import os
sys.path.insert(0, os.path.dirname(__file__))

from navi_comm import SerialManager, MessageRouter, next_seq, build_ping
from navi_comm.constants import MSG_HBT, MSG_DAT, MSG_ACK, MSG_ERR, MSG_DBG
from navi_comm.protocol import Message, seq_distance
from navi_comm.sensors import parse_imu, parse_encoder

# ─── Test result tracking ─────────────────────────────────────────────────────

_results: list[tuple[str, bool, str]] = []

def record(name: str, passed: bool, detail: str = "") -> bool:
    _results.append((name, passed, detail))
    status = "PASS" if passed else "FAIL"
    marker = "✓" if passed else "✗"
    print(f"  [{status}] {marker} {name}" + (f" — {detail}" if detail else ""))
    return passed


def print_report() -> int:
    total  = len(_results)
    passed = sum(1 for _, ok, _ in _results if ok)
    failed = total - passed
    print()
    print("─" * 50)
    print(f"  Results: {passed}/{total} passed", end="")
    if failed:
        print(f"  ({failed} FAILED)")
    else:
        print("  — all good!")
    print("─" * 50)
    return 0 if failed == 0 else 1


# ─── Individual tests ─────────────────────────────────────────────────────────

def test_port_opens(port: str, baud: int) -> Optional[SerialManager]:
    """TEST 1: Serial port opens without error."""
    try:
        mgr = SerialManager(port, baud)
        mgr.open()
        record("Port opens", True, f"{port} @ {baud}")
        return mgr
    except Exception as e:
        record("Port opens", False, str(e))
        return None


def test_receives_heartbeat(mgr: SerialManager, timeout: float) -> bool:
    """TEST 2: Arduino sends a HBT message within timeout seconds."""
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        msg = mgr.recv(timeout=0.2)
        if msg and msg.msg_type == MSG_HBT:
            uptime = msg.data[0] if msg.data else "?"
            return record("Heartbeat received", True, f"uptime={uptime}ms")
    return record("Heartbeat received", False, f"no HBT within {timeout}s")


def test_sequence_numbers(mgr: SerialManager, timeout: float, count: int = 6) -> bool:
    """TEST 3: Collect N messages and verify sequences are monotonically increasing."""
    seqs: list[int] = []
    deadline = time.monotonic() + timeout
    while len(seqs) < count and time.monotonic() < deadline:
        msg = mgr.recv(timeout=0.2)
        if msg:
            seqs.append(msg.seq)

    if len(seqs) < count:
        return record("Sequence numbers", False,
                      f"only got {len(seqs)}/{count} messages")

    # Allow wrap-around: each step must be forward (distance 1–50)
    bad_steps = []
    for i in range(1, len(seqs)):
        dist = seq_distance(seqs[i - 1], seqs[i])
        if dist < 1 or dist > 50:
            bad_steps.append(f"seq {seqs[i-1]}→{seqs[i]} (gap={dist})")

    if bad_steps:
        return record("Sequence numbers", False, "; ".join(bad_steps))
    return record("Sequence numbers", True, f"seqs {seqs}")


def test_ping_roundtrip(mgr: SerialManager, timeout: float) -> bool:
    """TEST 4: Send PING command, receive ACK with matching seq."""
    ping_seq = 42
    mgr.send(build_ping(ping_seq))

    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        msg = mgr.recv(timeout=0.2)
        if msg and msg.msg_type == MSG_ACK:
            acked = int(msg.data[0]) if msg.data else -1
            if acked == ping_seq:
                return record("PING roundtrip", True, f"ACK for seq {ping_seq}")
            # Keep waiting — the ACK might be for a different seq
    return record("PING roundtrip", False,
                  f"no ACK for seq {ping_seq} within {timeout}s")


def test_sensor_data_received(mgr: SerialManager, timeout: float) -> bool:
    """TEST 5: Receive and successfully parse at least one DAT message."""
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        msg = mgr.recv(timeout=0.2)
        if msg and msg.msg_type == MSG_DAT:
            sensor = msg.sensor_id
            # Try to parse known sensor types
            if sensor == "IMU":
                reading = parse_imu(msg)
                if reading:
                    return record("Sensor data parsed", True,
                                  f"IMU  ay={reading.ay:.3f} m/s²")
            elif sensor == "ENC":
                reading = parse_encoder(msg)
                if reading:
                    return record("Sensor data parsed", True,
                                  f"ENC  L={reading.left} R={reading.right}")
            else:
                return record("Sensor data parsed", True,
                              f"{sensor}: {','.join(msg.data)}")
    return record("Sensor data parsed", False,
                  f"no parseable DAT message within {timeout}s")


def test_drop_rate(mgr: SerialManager, duration: float = 5.0) -> bool:
    """
    TEST 6: Monitor messages for `duration` seconds.
    Fails if the drop rate (gaps in sequence numbers) exceeds 1%.
    """
    first_seq: Optional[int] = None
    last_seq:  Optional[int] = None
    received   = 0
    deadline   = time.monotonic() + duration

    while time.monotonic() < deadline:
        msg = mgr.recv(timeout=0.1)
        if msg:
            if first_seq is None:
                first_seq = msg.seq
            last_seq = msg.seq
            received += 1

    if received < 5:
        return record("Drop rate", False,
                      f"too few messages to measure ({received})")

    # Expected count based on seq range (accounting for wrap)
    expected = seq_distance(first_seq, last_seq) + 1
    if expected <= 0:
        return record("Drop rate", False, "sequence wrap made measurement ambiguous")

    drops      = expected - received
    drop_rate  = drops / expected * 100.0
    passed     = drop_rate <= 1.0
    return record("Drop rate", passed,
                  f"{received}/{expected} msgs, {drop_rate:.1f}% drops "
                  f"over {duration:.0f}s")


# ─── Main ─────────────────────────────────────────────────────────────────────

def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(description="navi_comm end-to-end test")
    p.add_argument("--port",    default="/dev/ttyACM0", help="Serial port")
    p.add_argument("--baud",    type=int, default=115200, help="Baud rate")
    p.add_argument("--timeout", type=float, default=10.0,
                   help="Per-test timeout in seconds")
    return p.parse_args()


def main() -> int:
    args = parse_args()

    print()
    print("navi_comm connection test")
    print(f"  port={args.port}  baud={args.baud}  timeout={args.timeout}s")
    print("─" * 50)

    mgr = test_port_opens(args.port, args.baud)
    if mgr is None:
        print_report()
        return 2

    # Give the Arduino a moment to finish its reset/enumerate cycle
    time.sleep(2.0)

    try:
        test_receives_heartbeat(mgr, args.timeout)
        test_sequence_numbers(mgr, args.timeout)
        test_ping_roundtrip(mgr, args.timeout)
        test_sensor_data_received(mgr, args.timeout)
        test_drop_rate(mgr, duration=5.0)
    finally:
        mgr.close()

    return print_report()


if __name__ == "__main__":
    sys.exit(main())
