import serial
import struct
import numpy as np
import time
import matplotlib.pyplot as plt
import pandas as pd
import soundfile as sf
from datetime import datetime
from openpyxl import load_workbook

# Packet structure (must match Teensy)
PACKET_FORMAT = '<I128h128h128h128h'  # uint32, then 4x128 int16s
MIC_SPACING = 0.06  # Distance between microphones (square side length)
FS = 44100  # Sampling rate (Hz)
SPEED_OF_SOUND = 343  # Speed of sound in air (m/s)
PACKET_SIZE = struct.calcsize(PACKET_FORMAT)
sample_rate = 44100  # Sample rate in Hz
duration = 4  # seconds

#file = pd.read_csv('mic_data.xlsx')


ser = serial.Serial('COM8', 2000000, timeout=1)  # Adjust COM port

time.sleep(2)  # Give Teensy time to initialize

ser.reset_input_buffer()   # Clear old data
# ser.write(b'S')            # Send start signal

def parse_packet(data):
    unpacked = struct.unpack(PACKET_FORMAT, data)
    timestamp = unpacked[0]
    mic1 = np.array(unpacked[1:129], dtype=np.int16)
    mic2 = np.array(unpacked[129:257], dtype=np.int16)
    mic3 = np.array(unpacked[257:385], dtype=np.int16)
    mic4 = np.array(unpacked[385:513], dtype=np.int16)
    return timestamp, mic1, mic2, mic3, mic4

def read_serial():
    buffer = bytearray()
    while True:
        buffer += ser.read(PACKET_SIZE - len(buffer))
        if len(buffer) == PACKET_SIZE:
            yield parse_packet(buffer)
            buffer = bytearray()

# Repeat recording 10 times with user input for angle each time
num_repeats = 1
all_dfs = []
#print("Enter the angle wrt body axis (in degrees):")
#angle = float(input())
#print("Enter distance from the body (in meters):")
#distance = float(input())
print("Starting recordings... press enter")
input()  # Wait for user to press enter

csv_filename = "loop_recording"
wait = True
print(f"\nTest Recording")
for repeat in range(num_repeats):
    print(f"\nRecording {repeat + 1} of {num_repeats}")
    if wait == True:
        print("Press a to autorecord, enter to manual")
        choice = input().strip().lower()
        if choice == 'a':
            wait = False
            

    # Record data for 4 seconds
    start_time = time.time()
    timestamps = []
    mic1_data = []
    mic2_data = []
    mic3_data = []
    mic4_data = []

    for timestamp, mic1, mic2, mic3, mic4 in read_serial():
        current_time = time.time()
        if current_time - start_time > duration:
            break
        timestamps.append(timestamp)
        mic1_data.append(mic1)
        mic2_data.append(mic2)
        mic3_data.append(mic3)
        mic4_data.append(mic4)

    mic1_data = np.concatenate(mic1_data)
    mic2_data = np.concatenate(mic2_data)
    mic3_data = np.concatenate(mic3_data)
    mic4_data = np.concatenate(mic4_data)

    num_packets = len(timestamps)
    samples_per_packet = 128
    expanded_timestamps = np.repeat(timestamps, samples_per_packet)
    # expanded_distance = np.repeat(distance, num_packets * samples_per_packet)

    # sheet_name = str(angle)

    recording_index = repeat + 1  # Use repeat number as index

    df = pd.DataFrame({
        'index': recording_index,
        # 'distance': expanded_distance,
        'timestamp': expanded_timestamps,
        'mic1': list(mic1_data),
        'mic2': list(mic2_data),
        'mic3': list(mic3_data),
        'mic4': list(mic4_data)
    })
    csv_filename = f"{csv_filename}_{recording_index}.csv"
    df.to_csv(csv_filename, index=False)
    print(f"Recording saved to {csv_filename}")

    Gain = 10.0
    mic1_samples = np.asarray(mic1_data, dtype=np.int16)
    mic2_samples = np.asarray(mic2_data, dtype=np.int16)
    mic3_samples = np.asarray(mic3_data, dtype=np.int16)
    mic4_samples = np.asarray(mic4_data, dtype=np.int16)

    channels = [
        ("mic1.wav", mic1_samples),
        ("mic2.wav", mic2_samples),
        ("mic3.wav", mic3_samples),
        ("mic4.wav", mic4_samples),
    ]

    for filename, ch in channels:
        if ch.size == 0:
            print(f"Skipping {filename}: no samples were recorded.")
            continue

        gain_linear = 10 ** (Gain / 20)
        samples = np.clip(ch.astype(np.float32) * gain_linear, np.iinfo(np.int16).min, np.iinfo(np.int16).max).astype(np.int16)
        sf.write(filename, samples, sample_rate)

    print("Audio files saved as mic1.wav, mic2.wav, mic3.wav, mic4.wav")

    if wait == True:
        input("Press enter to continue to next recording...")
    else:
        time.sleep(1)  # Short pause before next recording
        print("Auto-recording next...")
