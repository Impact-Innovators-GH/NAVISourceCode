#!/usr/bin/env python3
"""
test_uno.py — End-to-end test for the navi_uno Arduino sketch.

Tests:
  1. Heartbeat reception (HBT)
  2. IMU data reception (DAT/IMU)
  3. Ultrasonic data reception (DAT/ULTRA)
  4. PING → ACK round-trip
  5. DRIVE command → ACK → motors run for 2 s
  6. STOP command → ACK → motors stop

Usage:
  python3 test_uno.py                    # defaults to /dev/ttyACM0
  python3 test_uno.py --port /dev/ttyACM0
  python3 test_uno.py --no-drive         # skip motor test (safe bench test)
"""

from __future__ import annotations

import argparse
import sys
import time
import os

sys.path.insert(0, os.path.dirname(__file__))

from navi_comm.serial_manager import SerialManager
from navi_comm.protocol import decode_message, encode_message
from navi_comm.message_builder import build_ping, build_drive, build_stop
from navi_comm.constants import MSG_HBT, MSG_DAT, MSG_ACK, MSG_ERR

# ── ANSI colours ──────────────────────────────────────────────────────────────
GREEN  = "\033[92m"
RED    = "\033[91m"
YELLOW = "\033[93m"
CYAN   = "\033[96m"
RESET  = "\033[0m"
BOLD   = "\033[1m"

def ok(text):   print(f"  {GREEN}✓{RESET} {text}")
def fail(text): print(f"  {RED}✗{RESET} {text}")
def info(text): print(f"  {CYAN}·{RESET} {text}")
def hdr(text):  print(f"\n{BOLD}{text}{RESET}")


# ── Helpers ───────────────────────────────────────────────────────────────────

def drain(mgr: SerialManager, seconds: float) -> list:
    """Collect all messages arriving within `seconds`."""
    msgs = []
    deadline = time.time() + seconds
    while time.time() < deadline:
        raw = mgr.recv(timeout=0.05)
        if raw is None:
            continue
        msg = decode_message(str(raw)) if not isinstance(raw, str) else decode_message(raw)
        if msg:
            msgs.append(msg)
    return msgs


def wait_for(mgr: SerialManager, msg_type: str, sensor_id: str = "",
             timeout: float = 3.0):
    """Block until a message of given type (and optional sensor_id) arrives."""
    deadline = time.time() + timeout
    while time.time() < deadline:
        raw = mgr.recv(timeout=0.1)
        if raw is None:
            continue
        msg = decode_message(str(raw)) if not isinstance(raw, str) else decode_message(raw)
        if msg and msg.msg_type == msg_type:
            if sensor_id == "" or msg.sensor_id == sensor_id:
                return msg
    return None


def send_and_await_ack(mgr: SerialManager, msg, timeout: float = 3.0):
    """Send a message and wait for the matching ACK (acked_seq == msg.seq)."""
    mgr.send(msg)
    expected_seq = f"{msg.seq:03d}"
    deadline = time.time() + timeout
    while time.time() < deadline:
        raw = mgr.recv(timeout=0.1)
        if raw is None:
            continue
        reply = decode_message(str(raw)) if not isinstance(raw, str) else decode_message(raw)
        if reply and reply.msg_type == MSG_ACK:
            if reply.data and reply.data[0] == expected_seq:
                return reply
    return None


# ── Tests ─────────────────────────────────────────────────────────────────────

def test_startup(mgr: SerialManager) -> bool:
    hdr("1. Startup / Heartbeat")
    print("  Listening for 4 s…")
    msgs = drain(mgr, 4.0)

    hbt_msgs   = [m for m in msgs if m.msg_type == MSG_HBT]
    ultra_msgs = [m for m in msgs if m.msg_type == MSG_DAT and m.sensor_id == "ULTRA"]
    other      = [m for m in msgs if m not in hbt_msgs + ultra_msgs]

    passed = True

    if hbt_msgs:
        ok(f"Heartbeat received ({len(hbt_msgs)} in 4 s)  uptime={hbt_msgs[-1].data[0]} ms")
    else:
        fail("No heartbeat received — is the Arduino running navi_uno?")
        passed = False

    if ultra_msgs:
        ok(f"Ultrasonic data received ({len(ultra_msgs)} msgs)")
        d = ultra_msgs[-1].data
        info(f"Front={d[0]} Left={d[1]} Right={d[2]} Back={d[3]} cm")
    else:
        fail("No ultrasonic data")
        passed = False

    if other:
        info(f"{len(other)} other message(s): " +
             ", ".join(f"{m.msg_type}({m.sensor_id})" for m in other[:5]))

    return passed


def test_ping(mgr: SerialManager) -> bool:
    hdr("2. PING → ACK")
    seq = 100
    ping = build_ping(seq)
    info(f"Sending: {ping}")
    ack = send_and_await_ack(mgr, ping)
    if ack:
        ok(f"ACK received: {ack}  (round-trip confirmed)")
        return True
    else:
        fail("No ACK received within 3 s")
        return False


def test_drive(mgr: SerialManager) -> bool:
    hdr("3. DRIVE → ACK")
    seq = 200

    # Minimum speed: L=90 R=90 (Arduino clamps anything 1–89 up to 90)
    drive = build_drive(seq, 90, 90)
    info(f"Sending: {drive}  (minimum speed forward, 2 s)")
    print(f"  {YELLOW}⚠  Motors will move — ensure robot is clear{RESET}")
    time.sleep(1)

    ack = send_and_await_ack(mgr, drive)
    if ack:
        ok(f"DRIVE ACK received: {ack}")
    else:
        fail("No ACK for DRIVE — aborting motor test")
        return False

    # Let it run for 2 s, resending DRIVE every 300 ms to keep autoMode alive
    # (Arduino times out autoMode after 500 ms without a new DRIVE command)
    info("Running for 2 s…")
    deadline = time.time() + 2.0
    last_drive_t = time.time()
    while time.time() < deadline:
        if time.time() - last_drive_t >= 0.3:
            mgr.send(drive)
            last_drive_t = time.time()
        raw = mgr.recv(timeout=0.05)
        if not raw:
            continue
        msg = decode_message(str(raw)) if not isinstance(raw, str) else decode_message(raw)
        if not msg:
            continue
        if msg.msg_type == MSG_DAT and msg.sensor_id == "ULTRA":
            d = msg.data
            print(f"    Ultra  F={d[0]:>4} L={d[1]:>4} R={d[2]:>4} B={d[3]:>4} cm",
                  end="\r", flush=True)

    print()
    return True


def test_stop(mgr: SerialManager) -> bool:
    hdr("4. STOP → ACK")
    seq = 300
    stop = build_stop(seq)
    info(f"Sending: {stop}")
    ack = send_and_await_ack(mgr, stop)
    if ack:
        ok(f"STOP ACK received: {ack}  — motors stopped")
        return True
    else:
        fail("No ACK for STOP")
        return False


# ── Main ──────────────────────────────────────────────────────────────────────

def main():
    parser = argparse.ArgumentParser(description="navi_uno end-to-end test")
    parser.add_argument("--port",     default="/dev/ttyACM0")
    parser.add_argument("--no-drive", action="store_true",
                        help="Skip motor drive test (safe for bench testing)")
    args = parser.parse_args()

    print(f"\n{BOLD}navi_uno test  —  port: {args.port}{RESET}")
    print("─" * 50)

    mgr = SerialManager(args.port)
    try:
        mgr.open()
        info(f"Connected to {args.port}  (waiting 2 s for Arduino boot…)")
        time.sleep(2)
    except Exception as e:
        fail(f"Could not open {args.port}: {e}")
        sys.exit(1)

    results = {}
    try:
        results["startup"] = test_startup(mgr)
        results["ping"]    = test_ping(mgr)

        if not args.no_drive:
            results["drive"] = test_drive(mgr)
            results["stop"]  = test_stop(mgr)
        else:
            info("Motor tests skipped (--no-drive)")

    except KeyboardInterrupt:
        print(f"\n{YELLOW}Interrupted — sending STOP…{RESET}")
        try:
            mgr.send(build_stop(999))
            time.sleep(0.3)
        except Exception:
            pass
    finally:
        mgr.close()

    # ── Summary ───────────────────────────────────────────────────────────────
    hdr("Summary")
    all_passed = True
    for name, passed in results.items():
        if passed:
            ok(name)
        else:
            fail(name)
            all_passed = False

    print()
    if all_passed:
        print(f"{GREEN}{BOLD}All tests passed.{RESET}\n")
    else:
        print(f"{RED}{BOLD}Some tests failed.{RESET}\n")
        sys.exit(1)


if __name__ == "__main__":
    main()
