import asyncio
import subprocess
import tempfile
import os
import time
import serial

# -------------------------
# CONFIG
# -------------------------
SERIAL_PORT = "/dev/ttyACM0"
BAUD = 115200
VOICE = "en-US-JennyNeural"

# -------------------------
# VOICE MAP
# -------------------------
VOICE_MAP = {
    "OBSTACLE_FRONT": "Hey... there is something in front.",
    "OBSTACLE_BACK": "Something is behind me.",
    "OBSTACLE_LEFT": "Something is on my left.",
    "OBSTACLE_RIGHT": "Something is on my right.",
    "FRONT_BUMPER_HIT": "Oops... I touched something. Stopping.",
    "PATH_BLOCKED": "Stop! Path blocked.",
    "OBSTACLE_CLEARED": "Path clear.",

    "AUTONOMOUS_MODE_ACTIVATED": "Autonomous mode activated.",
    "PROMPT_DESTINATION_OPTIONS":
        "Choose a destination. Forward for bathroom. "
        "Right for living room. Left for bed. Back to cancel.",

    "MANUAL_OVERRIDE": "Manual override activated.",
    "RETURN_TO_MANUAL": "Manual mode."
}

# -------------------------
# TONE PROFILES
# -------------------------
TONE_PROFILES = {
    "normal": {"rate": "-10%", "pitch": "0Hz", "volume": "+0%"},
    "calm": {"rate": "-15%", "pitch": "-2Hz", "volume": "-5%"},
    "warning": {"rate": "+10%", "pitch": "+3Hz", "volume": "+5%"},
    "alert": {"rate": "+20%", "pitch": "+5Hz", "volume": "+10%"},
}

# -------------------------
# EVENT → TONE
# -------------------------
EVENT_TONE = {
    "OBSTACLE_FRONT": "warning",
    "OBSTACLE_BACK": "warning",
    "OBSTACLE_LEFT": "warning",
    "OBSTACLE_RIGHT": "warning",

    "PATH_BLOCKED": "alert",
    "FRONT_BUMPER_HIT": "alert",

    "OBSTACLE_CLEARED": "calm",

    "AUTONOMOUS_MODE_ACTIVATED": "normal",
    "DEST_SELECTED": "normal",
    "DEST_CONFIRMED": "normal",
    "AUTO_NAV_STARTED": "normal",

    "MANUAL_OVERRIDE": "alert",
    "RETURN_TO_MANUAL": "normal"
}

# -------------------------
# COOLDOWN SYSTEM
# -------------------------
EVENT_COOLDOWN = {
    "DEFAULT": 2.0,

    "OBSTACLE_FRONT": 3.0,
    "OBSTACLE_BACK": 3.0,
    "OBSTACLE_LEFT": 3.0,
    "OBSTACLE_RIGHT": 3.0,

    "PATH_BLOCKED": 4.0,

    "AUTONOMOUS_MODE_ACTIVATED": 999,
    "RETURN_TO_MANUAL": 999,

    "DEST_SELECTED": 1.5,
    "DEST_CONFIRMED": 5.0,
    "AUTO_NAV_STARTED": 5.0,

    "OBSTACLE_CLEARED": 1.0,
    "MANUAL_OVERRIDE": 2.0,
}

last_spoken_time = {}
event_active = {}

# -------------------------
# SOUND EFFECTS
# -------------------------
def play_beep(tone):
    try:
        if tone == "warning":
            subprocess.run(["paplay", "/usr/share/sounds/freedesktop/stereo/dialog-warning.oga"])
        elif tone == "alert":
            subprocess.run(["paplay", "/usr/share/sounds/freedesktop/stereo/alarm-clock-elapsed.oga"])
    except:
        pass

# -------------------------
# SPEECH ENGINE
# -------------------------
async def speak(text, tone="normal"):
    profile = TONE_PROFILES.get(tone, TONE_PROFILES["normal"])

    with tempfile.NamedTemporaryFile(suffix=".mp3", delete=False) as f:
        filename = f.name

    try:
        if tone in ["warning", "alert"]:
            play_beep(tone)

        subprocess.run([
            "edge-tts",
            "--voice", VOICE,
            f"--rate={profile['rate']}",
            f"--pitch={profile['pitch']}",
            f"--volume={profile['volume']}",
            "--text", text,
            "--write-media", filename
        ], check=True)

        subprocess.run([
            "ffplay",
            "-nodisp",
            "-autoexit",
            "-loglevel", "quiet",
            filename
        ], check=True)

    except Exception as e:
        print("TTS ERROR:", e)

    finally:
        if os.path.exists(filename):
            os.remove(filename)

# -------------------------
# ANTI-SPAM LOGIC
# -------------------------
def should_speak(key):
    now = time.time()
    base_key = key.split(":")[0]

    cooldown = EVENT_COOLDOWN.get(base_key, EVENT_COOLDOWN["DEFAULT"])

    last_time = last_spoken_time.get(key, 0)
    is_active = event_active.get(key, False)

    if not is_active:
        event_active[key] = True
        last_spoken_time[key] = now
        return True

    if now - last_time >= cooldown:
        last_spoken_time[key] = now
        return True

    return False

# -------------------------
# PARSER
# -------------------------
def parse_line(line):
    line = line.strip()
    if not line:
        return None, None

    print("UNO:", line)

    if line.startswith("VOICE:"):
        code = line.split("VOICE:")[1]

        if code == "OBSTACLE_CLEARED":
            for k in list(event_active.keys()):
                if "OBSTACLE" in k:
                    event_active[k] = False

        return code, VOICE_MAP.get(code)

    if line in VOICE_MAP:
        return line, VOICE_MAP[line]

    if line.startswith("DEST_SELECTED:"):
        dest = line.split(":")[1].replace("_", " ").title()
        return line, f"{dest} selected."

    if line.startswith("DEST_CONFIRMED:"):
        dest = line.split(":")[1].replace("_", " ").title()
        return line, f"Going to {dest}."

    if line.startswith("AUTO_NAV_STARTED:"):
        dest = line.split(":")[1].replace("_", " ").title()
        return line, f"Navigating to {dest}."

    return None, None

# -------------------------
# HANDSHAKE
# -------------------------
async def perform_handshake(ser):
    print("Waiting for handshake...")

    # Clear any garbage data (VERY IMPORTANT)
    ser.reset_input_buffer()

    for _ in range(15):  # ~7 seconds total
        try:
            print("Sending PI_READY")
            ser.write(b"PI_READY\n")

            await asyncio.sleep(0.5)

            while ser.in_waiting:
                response = ser.readline().decode(errors="ignore").strip()
                print("UNO:", response)

                if response == "UNO_ACK_READY":
                    print("Handshake complete")

                    # Clear anything after handshake
                    ser.reset_input_buffer()

                    await speak("Navi is ready to go.", "normal")
                    return True

        except Exception as e:
            print("Handshake error:", e)

    await speak("Warning. Arduino not responding.", "alert")
    return False
# -------------------------
# MAIN LOOP
# -------------------------
async def main():
    print("=== NAVI SYSTEM RUNNING ===")

    try:
        ser = serial.Serial(SERIAL_PORT, BAUD, timeout=0.1)
        print("Connected to UNO")
    except Exception as e:
        print("Serial error:", e)
        return

    success = await perform_handshake(ser)

    if not success:
        print("Continuing without handshake...")

    while True:
        try:
            raw = ser.readline().decode(errors="ignore").strip()

            if not raw:
                await asyncio.sleep(0.02)
                continue

            key, text = parse_line(raw)

            if text and should_speak(key):
                tone = EVENT_TONE.get(key.split(":")[0], "normal")
                await speak(text, tone)

        except Exception as e:
            print("Runtime error:", e)
            await asyncio.sleep(1)

# -------------------------
# ENTRY
# -------------------------
if __name__ == "__main__":
    asyncio.run(main())