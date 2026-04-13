import subprocess
import os

# Define the absolute path to your file
audio_path = "/home/navi/navi_ws/audio.wav"

if os.path.exists(audio_path):
    # Use ffplay with -autoexit to ensure it plays once and closes
    # -nodisp hides the visual window
    subprocess.run(["ffplay", "-nodisp", "-autoexit", audio_path])
else:
    print(f"Error: {audio_path} not found.")