from pydub import AudioSegment

# Load the MP3 file
audio = AudioSegment.from_mp3("final_output.mp3")

# Export as WAV
audio.export("output_file.wav", format="wav")