import serial
import wave
import struct
import time
import os
import numpy as np

PORT = '/dev/cu.usbserial-1120' 
BAUD = 115200 
FOLDER_NAME = "Recordings"

print(f"Connecting to ESP32 on {PORT}...")
try:
    ser = serial.Serial(PORT, BAUD, timeout=3)
except Exception as e:
    print(f"Error opening port: {e}")
    exit()

time.sleep(2) 
ser.reset_input_buffer()

print("Sending 'R' command to start recording...")
ser.write(b'R')

print("Hunting for magic header...")
magic_target = b'\xde\xad\xbe\xef'
buffer = b''
found_magic = False

timeout = time.time() + 5
while time.time() < timeout:
    byte = ser.read(1)
    if byte:
        buffer += byte
        if magic_target in buffer:
            found_magic = True
            break
        if len(buffer) > 16:
            buffer = buffer[1:] 

if not found_magic:
    print("Error: Did not receive magic header.")
    ser.close()
    exit()

header_data = ser.read(7)
if len(header_data) < 7:
    print("Error: Incomplete header.")
    ser.close()
    exit()
    
num_samples, sample_rate, num_channels = struct.unpack('<IHB', header_data)
print(f"Header accepted: {num_samples} samples, {sample_rate} Hz, {num_channels} Channels")

bytes_per_sample = 2 
total_audio_bytes = num_samples * num_channels * bytes_per_sample

print(f"Receiving {total_audio_bytes} bytes of audio data...")
raw_audio = bytearray()

while len(raw_audio) < total_audio_bytes:
    bytes_to_read = total_audio_bytes - len(raw_audio)
    chunk = ser.read(min(4096, bytes_to_read)) 
    if not chunk:
        print(f"\nWarning: Serial timeout. Received {len(raw_audio)} / {total_audio_bytes} bytes.")
        break
    raw_audio.extend(chunk)

ser.close()

# --- AUDIO PROCESSING & CALIBRATION ---

total_samples_received = len(raw_audio) // 2 
valid_samples = (total_samples_received // num_channels) * num_channels
raw_audio = raw_audio[:valid_samples * 2] 

audio_data = np.frombuffer(raw_audio, dtype=np.int16)
audio_data = audio_data.reshape(-1, num_channels)

mic1 = audio_data[:, 0]
mic2 = audio_data[:, 1]
mic3 = audio_data[:, 2]

# 1. Remove DC Offset (Center the waves exactly at 0 to fix distortion)
mic1_clean = mic1.astype(np.float32) - np.mean(mic1)
mic2_clean = mic2.astype(np.float32) - np.mean(mic2)
mic3_clean = mic3.astype(np.float32) - np.mean(mic3)

# 2. Calculate Mean Absolute Value (MAV) for sustained volume
mav1 = np.mean(np.abs(mic1_clean))
mav2 = np.mean(np.abs(mic2_clean))
mav3 = np.mean(np.abs(mic3_clean))

mav1 = max(mav1, 0.001)
mav2 = max(mav2, 0.001)
mav3 = max(mav3, 0.001)

print("\n--- AMPLITUDE CALIBRATION RESULTS (NON-RMS) ---")
print(f"Mean Absolute Volume -> Mic 1: {mav1:.2f} | Mic 2: {mav2:.2f} | Mic 3: {mav3:.2f}")

print("\nCalibration Factors (Multiply incoming data by these to equalize average volume):")
print(f" - Mic 1 Multiplier: 1.000")
print(f" - Mic 2 Multiplier: {mav1/mav2:.3f}")
print(f" - Mic 3 Multiplier: {mav1/mav3:.3f}")

# --- CREATE FOLDER & SAVE WAV FILES ---

if not os.path.exists(FOLDER_NAME):
    os.makedirs(FOLDER_NAME)

def save_wav(filename, data, rate):
    filepath = os.path.join(FOLDER_NAME, filename)
    with wave.open(filepath, "wb") as wf:
        wf.setnchannels(1) 
        wf.setsampwidth(2)
        wf.setframerate(rate)
        # Convert back to 16-bit integer before saving
        wf.writeframes(data.astype(np.int16).tobytes())

print(f"\nSaving individual WAV files to the '{FOLDER_NAME}' folder...")
save_wav("mic1_only.wav", mic1_clean, sample_rate)
save_wav("mic2_only.wav", mic2_clean, sample_rate)
save_wav("mic3_only.wav", mic3_clean, sample_rate)
print("Transfer and save complete.")