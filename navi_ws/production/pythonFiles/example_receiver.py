#!/usr/bin/env python3
"""
example_receiver.py — Minimal working example: receive and print all messages.

This is the simplest possible usage of the navi_comm framework.
Run it to see live data from the Arduino in a readable format and hear
spoken status/warnings via pyttsx3.

Usage:
    python example_receiver.py
    python example_receiver.py --port /dev/ttyUSB0
    python example_receiver.py --port /dev/ttyACM0 --send-ping

Press Ctrl+C to stop.
"""

import argparse
import queue
import sys
import threading
import time
import os

sys.path.insert(0, os.path.dirname(__file__))

import pyttsx3

from navi_comm import SerialManager, MessageRouter, next_seq, build_ping
from navi_comm.constants import MSG_HBT, MSG_DAT, MSG_ACK, MSG_ERR, MSG_DBG
from navi_comm.sensors import parse_imu, parse_encoder

seq = 0

# ─── TTS setup ────────────────────────────────────────────────────────────────

_tts_queue: queue.Queue = queue.Queue()


def _tts_worker():
    """Background thread: drains the TTS queue one utterance at a time."""
    engine = pyttsx3.init()
    engine.setProperty("voice", "en+f3")
    engine.setProperty("rate", 160)
    while True:
        text = _tts_queue.get()
        if text is None:          # sentinel → exit
            break
        try:
            engine.say(text)
            engine.runAndWait()
        except Exception as e:
            print(f"[TTS ERROR] {e}", file=sys.stderr)
        finally:
            _tts_queue.task_done()


_tts_thread = threading.Thread(target=_tts_worker, daemon=True)
_tts_thread.start()


def speak(text: str) -> None:
    """Enqueue a phrase for non-blocking TTS playback."""
    _tts_queue.put(text)


# ─── Obstacle thresholds ──────────────────────────────────────────────────────

OBSTACLE_WARN_CM  = 50   # warn when any sensor reads below this
OBSTACLE_CRIT_CM  = 20   # critical stop zone (matches Arduino hardware cutoff)

# Track last warned distances to avoid repeating the same warning every 200 ms
_last_warned: dict[str, int] = {}


def _obstacle_speech(label: str, dist_cm: int) -> None:
    """Speak an obstacle warning, suppressing repeats until distance changes."""
    if dist_cm <= 0:   # sensor returned 0 (no echo / out of range)
        return
    prev = _last_warned.get(label)
    if dist_cm <= OBSTACLE_CRIT_CM:
        if prev != "crit":
            speak(f"Warning! {label} obstacle at {dist_cm} centimetres. Motor stop active.")
            _last_warned[label] = "crit"
    elif dist_cm <= OBSTACLE_WARN_CM:
        if prev != "warn":
            speak(f"Caution. {label} sensor reads {dist_cm} centimetres.")
            _last_warned[label] = "warn"
    else:
        if prev is not None:
            speak(f"{label} clear.")
            _last_warned.pop(label, None)


# ─── Message handlers ─────────────────────────────────────────────────────────

_heartbeat_count = 0


def on_heartbeat(msg):
    global _heartbeat_count
    uptime = msg.data[0] if msg.data else "?"
    print(f"[HBT  seq={msg.seq:03d}]  uptime={uptime}ms")

    _heartbeat_count += 1
    if _heartbeat_count == 1:
        speak("Arduino connected. Receiving heartbeat.")
    elif _heartbeat_count % 60 == 0:
        # Speak a brief alive notice once per minute (≈1 Hz heartbeat)
        mins = _heartbeat_count // 60
        speak(f"Still running. {mins} minute{'s' if mins != 1 else ''} elapsed.")


def on_sensor_data(msg):
    sensor = msg.sensor_id

    if sensor == "IMU":
        r = parse_imu(msg)
        if r:
            print(f"[DAT  seq={msg.seq:03d}]  {r}")
        else:
            print(f"[DAT  seq={msg.seq:03d}]  IMU: {','.join(msg.data)}")
        # IMU arrives at 20 Hz — do not speak to avoid flooding audio

    elif sensor == "ENC":
        r = parse_encoder(msg)
        if r:
            print(f"[DAT  seq={msg.seq:03d}]  {r}")
        else:
            print(f"[DAT  seq={msg.seq:03d}]  ENC: {','.join(msg.data)}")
        # Encoder data — print only, no speech

    elif sensor == "ULTRA":
        # Expected payload order: front, left, right, back  (cm)
        fields = msg.data
        labels = ["front", "left", "right", "back"]
        parts = []
        for i, label in enumerate(labels):
            try:
                dist = int(fields[i])
                parts.append(f"{label}={dist}")
                _obstacle_speech(label, dist)
            except (IndexError, ValueError):
                parts.append(f"{label}=?")
        print(f"[DAT  seq={msg.seq:03d}]  ULTRA  {' '.join(parts)}")

    else:
        # Unknown sensor — print raw and speak a notice
        raw = ",".join(msg.data)
        print(f"[DAT  seq={msg.seq:03d}]  {sensor}: {raw}")
        speak(f"Received data from unknown sensor: {sensor}.")


def on_ack(msg):
    acked = msg.data[0] if msg.data else "?"
    print(f"[ACK  seq={msg.seq:03d}]  acks seq {acked}")
    speak(f"Acknowledgement received for sequence {acked}.")


def on_error(msg):
    text = ",".join(msg.data)
    print(f"[ERR  seq={msg.seq:03d}]  {text}", file=sys.stderr)
    speak(f"Arduino error: {text.replace(',', ', ')}.")


def on_debug(msg):
    text = " ".join(msg.data)
    print(f"[DBG  seq={msg.seq:03d}]  {text}")
    speak(f"Debug: {text}.")


# ─── Entry point ──────────────────────────────────────────────────────────────

def main():
    global seq

    p = argparse.ArgumentParser(description="navi_comm live receiver")
    p.add_argument("--port",      default="/dev/ttyACM0")
    p.add_argument("--baud",      type=int, default=115200)
    p.add_argument("--send-ping", action="store_true",
                   help="Send a PING command after connecting")
    args = p.parse_args()

    print(f"Connecting to {args.port} @ {args.baud} baud …  (Ctrl+C to stop)")
    speak(f"Connecting to Arduino on port {args.port}.")

    with SerialManager(args.port, args.baud) as mgr:
        router = MessageRouter(mgr)
        router.register(MSG_HBT, on_heartbeat)
        router.register(MSG_DAT, on_sensor_data)
        router.register(MSG_ACK, on_ack)
        router.register(MSG_ERR, on_error)
        router.register(MSG_DBG, on_debug)

        # Let the Arduino finish its reset/enumerate cycle
        time.sleep(2.0)

        if args.send_ping:
            mgr.send(build_ping(seq))
            print(f"[SENT]  PING seq={seq:03d}")
            speak(f"Sending ping, sequence {seq}.")
            seq = next_seq(seq)

        try:
            router.spin_forever()
        finally:
            # Drain TTS queue before exiting
            _tts_queue.put(None)
            _tts_thread.join(timeout=5.0)


if __name__ == "__main__":
    main()
