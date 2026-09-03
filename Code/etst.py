import sounddevice as sd
import numpy as np

def test_mic():
    print("Recording 2 seconds of audio...")
    # Record a short clip
    audio = sd.rec(int(2 * 44100), samplerate=44100, channels=1, dtype="float32")
    sd.wait()
    
    # Check if the array is completely empty
    if np.max(np.abs(audio)) == 0.0:
        print("ERROR: The audio array is completely silent (all zeroes).")
    else:
        print(f"SUCCESS: Audio picked up! Max amplitude: {np.max(np.abs(audio)):.4f}")

if __name__ == "__main__":
    test_mic()