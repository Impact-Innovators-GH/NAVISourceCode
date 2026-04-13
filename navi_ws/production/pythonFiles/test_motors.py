#!/usr/bin/env python3
"""
test_motors.py — Serial test for the motor_test Arduino sketch.

Tests:
  1. Connection / heartbeat
  2. PING → ACK round-trip
  3. Live joystick monitor (5 s)
  4. DRIVE → ACK  (skipped with --no-drive)
  5. STOP  → ACK  (skipped with --no-drive)

Usage:
  python3 test_motors.py                   # full test
  python3 test_motors.py --no-drive        # skip motor movement
  python3 test_motors.py --port /dev/ttyACM0
"""

from __future__ import annotations
import argparse
import sys
import time
import os

sys.path.insert(0, os.path.dirname(__file__))

from navi_comm.serial_manager import SerialManager
from navi_comm.protocol import decode_message
from navi_comm.message_builder import build_ping, build_drive, build_stop
from navi_comm.constants import MSG_HBT, MSG_ACK, MSG_DBG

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

def wait_for(mgr: SerialManager, msg_type: str, timeout: float = 5.0):
    deadline = time.time() + timeout
    while time.time() < deadline:
        msg = mgr.recv(timeout=0.1)
        if msg and msg.msg_type == msg_type:
            return msg
    return None


def send_and_await_ack(mgr: SerialManager, msg, timeout: float = 3.0):
    mgr.send(msg)
    expected = f"{msg.seq:03d}"
    deadline = time.time() + timeout
    while time.time() < deadline:
        reply = mgr.recv(timeout=0.1)
        if reply and reply.msg_type == MSG_ACK:
            if reply.data and reply.data[0] == expected:
                return reply
    return None


# ── Tests ─────────────────────────────────────────────────────────────────────

def test_connection(mgr: SerialManager) -> bool:
    hdr("1. Connection / Heartbeat")
    info("Waiting up to 5 s for heartbeat…")
    hbt = wait_for(mgr, MSG_HBT, timeout=5.0)
    if hbt:
        ok(f"Heartbeat received  uptime={hbt.data[0]} ms")
        return True
    else:
        fail("No heartbeat — is motor_test.ino flashed and running?")
        return False


def test_ping(mgr: SerialManager) -> bool:
    hdr("2. PING → ACK")
    ping = build_ping(seq=1)
    info(f"Sending: {ping}")
    ack = send_and_await_ack(mgr, ping)
    if ack:
        ok(f"ACK received: {ack}")
        return True
    else:
        fail("No ACK within 3 s")
        return False


def test_joystick_monitor(mgr: SerialManager) -> bool:
    hdr("3. Joystick monitor  (5 s — move the stick)")
    info("jX = left/right  jY = forward/back  L/R = motor PWM")
    print()
    deadline = time.time() + 5.0
    seen = 0
    while time.time() < deadline:
        msg = mgr.recv(timeout=0.05)
        if not msg or msg.msg_type != MSG_DBG:
            continue
        d = msg.data
        if len(d) < 4:
            continue
        jx, jy, ml, mr = d[0], d[1], d[2], d[3]
        bar_l = _pwm_bar(int(ml))
        bar_r = _pwm_bar(int(mr))
        print(f"  jX={int(jx):+4d}  jY={int(jy):+4d}  "
              f"L={int(ml):+4d} {bar_l}  R={int(mr):+4d} {bar_r}",
              end="\r")
        seen += 1
    print()
    if seen:
        ok(f"Received {seen} DBG frames")
        return True
    else:
        fail("No DBG frames received")
        return False


def _pwm_bar(pwm: int) -> str:
    """Tiny ASCII bar for PWM value -255..255."""
    width = 10
    filled = int(abs(pwm) / 255 * width)
    if pwm >= 0:
        return "[" + "█" * filled + "░" * (width - filled) + "]"
    else:
        return "[" + "░" * (width - filled) + "█" * filled + "]"


MOVES = [
    ("forward",        100,  100, 1.5),
    ("reverse",       -100, -100, 1.5),
    ("turn left",     -100,  100, 1.0),
    ("turn right",     100, -100, 1.0),
]

def _run_move(mgr: SerialManager, label: str, l: int, r: int,
              duration: float, seq: int) -> bool:
    drive = build_drive(seq=seq, left_pwm=l, right_pwm=r)
    ack = send_and_await_ack(mgr, drive)
    if not ack:
        fail(f"{label}: no ACK")
        return False

    deadline = time.time() + duration
    while time.time() < deadline:
        msg = mgr.recv(timeout=0.05)
        if msg and msg.msg_type == MSG_DBG and len(msg.data) >= 4:
            ml, mr = msg.data[2], msg.data[3]
            bar_l = _pwm_bar(int(ml))
            bar_r = _pwm_bar(int(mr))
            print(f"  {label:<12}  L={int(ml):+4d} {bar_l}  R={int(mr):+4d} {bar_r}",
                  end="\r")
    print()
    ok(f"{label}")
    return True


def test_drive(mgr: SerialManager) -> bool:
    hdr("4. Motor movement")
    print(f"  {YELLOW}⚠  Motors will move — ensure robot is clear{RESET}")
    time.sleep(2)

    passed = True
    for i, (label, l, r, dur) in enumerate(MOVES):
        info(f">>> {label}  L={l:+d}  R={r:+d}  ({dur:.1f} s)")
        if not _run_move(mgr, label, l, r, dur, seq=10 + i):
            passed = False
        # brief stop between moves
        mgr.send(build_stop(seq=90 + i))
        time.sleep(0.4)

    return passed


def test_stop(mgr: SerialManager) -> bool:
    hdr("5. STOP → ACK")
    stop = build_stop(seq=20)
    info(f"Sending: {stop}")
    ack = send_and_await_ack(mgr, stop)
    if ack:
        ok(f"STOP ACK: {ack}  — motors stopped")
        return True
    else:
        fail("No ACK for STOP")
        return False


# ── Main ──────────────────────────────────────────────────────────────────────

def main():
    parser = argparse.ArgumentParser(description="motor_test sketch verifier")
    parser.add_argument("--port",     default="/dev/ttyACM0")
    parser.add_argument("--no-drive", action="store_true",
                        help="Skip DRIVE/STOP tests (safe bench mode)")
    args = parser.parse_args()

    print(f"\n{BOLD}motor test  —  port: {args.port}{RESET}")
    print("─" * 50)

    mgr = SerialManager(args.port)
    try:
        mgr.open()
        info(f"Connected to {args.port}")
    except Exception as e:
        fail(f"Could not open {args.port}: {e}")
        sys.exit(1)

    results = {}
    try:
        results["connection"] = test_connection(mgr)
        results["ping"]       = test_ping(mgr)
        results["joystick"]   = test_joystick_monitor(mgr)

        if not args.no_drive:
            results["drive"] = test_drive(mgr)
            results["stop"]  = test_stop(mgr)
        else:
            info("Motor drive tests skipped (--no-drive)")

    except KeyboardInterrupt:
        print(f"\n{YELLOW}Interrupted — sending STOP…{RESET}")
        try:
            mgr.send(build_stop(999))
            time.sleep(0.3)
        except Exception:
            pass
    finally:
        mgr.close()

    hdr("Summary")
    all_passed = True
    for name, passed in results.items():
        if passed: ok(name)
        else:      fail(name); all_passed = False

    print()
    if all_passed:
        print(f"{GREEN}{BOLD}All tests passed.{RESET}\n")
    else:
        print(f"{RED}{BOLD}Some tests failed.{RESET}\n")
        sys.exit(1)


if __name__ == "__main__":
    main()
