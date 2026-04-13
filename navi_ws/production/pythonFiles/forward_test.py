#!/usr/bin/env python3
"""
forward_test.py — Drive the robot forward at minimum speed for 2 seconds.

Sends speed 20 to match the Arduino's SPEED_LIMIT (same as joystick max).
driveMotor() clamps anything below 90 up to 90 internally.
DRIVE is resent every 300 ms to keep autonomous
mode alive (Arduino times out after 500 ms without a new command).

Usage:
  python3 forward_test.py
  python3 forward_test.py --port /dev/ttyACM1
  python3 forward_test.py --duration 4    # run for 4 s instead
"""

from __future__ import annotations

import argparse
import sys
import time
import os

sys.path.insert(0, os.path.dirname(__file__))

from navi_comm.serial_manager import SerialManager
from navi_comm.message_builder import build_drive, build_stop
from navi_comm.protocol import decode_message
from navi_comm.constants import MSG_HBT, MSG_ACK

MIN_PWM  = 20    # matches SPEED_LIMIT on the Arduino (driveMotor clamps to 90 PWM internally)
DURATION = 2.0   # seconds to drive forward
RESEND_INTERVAL = 0.3   # resend DRIVE every 300 ms (timeout is 500 ms)

GREEN  = "\033[92m"
RED    = "\033[91m"
YELLOW = "\033[93m"
CYAN   = "\033[96m"
RESET  = "\033[0m"
BOLD   = "\033[1m"


def main():
    parser = argparse.ArgumentParser(description="Drive forward at minimum speed for N seconds")
    parser.add_argument("--port",     default="/dev/ttyACM0")
    parser.add_argument("--duration", type=float, default=DURATION,
                        help="seconds to drive forward (default: 2)")
    args = parser.parse_args()

    print(f"\n{BOLD}forward_test  —  port: {args.port}{RESET}")
    print(f"  Speed: {MIN_PWM}/{MIN_PWM} (left/right) — matches joystick SPEED_LIMIT")
    print(f"  Duration: {args.duration} s")
    print(f"  {YELLOW}⚠  Robot will move forward — clear the path{RESET}\n")

    mgr = SerialManager(args.port)
    try:
        mgr.open()
    except Exception as e:
        print(f"{RED}Could not open {args.port}: {e}{RESET}")
        sys.exit(1)

    print(f"  {CYAN}·{RESET} Connected. Waiting for Arduino READY…")

    # New sketch prints "READY" on startup, then HBT at 1 Hz.
    # Accept either as confirmation the Arduino is alive.
    deadline = time.time() + 6.0
    ready = False
    while time.time() < deadline:
        raw = mgr.recv(timeout=0.1)
        if not raw:
            continue
        line = str(raw).strip()
        if line == "READY":
            print(f"  {GREEN}✓{RESET} Arduino ready")
            ready = True
            break
        msg = decode_message(line)
        if msg and msg.msg_type == MSG_HBT:
            print(f"  {GREEN}✓{RESET} Heartbeat received")
            ready = True
            break

    if not ready:
        print(f"  {RED}✗{RESET} No response from Arduino — is it running?")
        mgr.close()
        sys.exit(1)

    drive_msg = build_drive(0, MIN_PWM, -MIN_PWM)
    stop_msg  = build_stop(1)

    try:
        print(f"\n  {BOLD}GO — driving forward for {args.duration} s…{RESET}")
        deadline = time.time() + args.duration
        last_send = 0.0
        seq = 0

        while time.time() < deadline:
            now = time.time()
            remaining = deadline - now

            if now - last_send >= RESEND_INTERVAL:
                drive_msg = build_drive(seq % 1000, MIN_PWM, -MIN_PWM)
                mgr.send(drive_msg)
                last_send = now
                seq += 1

            print(f"    {remaining:4.1f} s remaining…", end="\r", flush=True)
            time.sleep(0.05)

        print()
        print(f"  {BOLD}STOP{RESET}")
        mgr.send(stop_msg)
        time.sleep(0.3)   # let stop command land before closing port
        print(f"  {GREEN}✓{RESET} Done.")

    except KeyboardInterrupt:
        print(f"\n  {YELLOW}Interrupted — sending STOP{RESET}")
        mgr.send(build_stop(999))
        time.sleep(0.3)
    finally:
        mgr.close()


if __name__ == "__main__":
    main()
