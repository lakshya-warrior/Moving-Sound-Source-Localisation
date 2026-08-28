import numpy as np
import matplotlib.pyplot as plt
from scipy.io import wavfile
from scipy import signal

def calculate_tdoa(file1, file2):
    # 1. Load the audio data
    fs1, data1 = wavfile.read(file1)
    fs2, data2 = wavfile.read(file2)

    if fs1 != fs2:
        print("Warning: Sample rates do not match! TDOA will be inaccurate.")

    # 2. Ensure data is 1D (mono)
    if len(data1.shape) > 1: data1 = data1[:, 0]
    if len(data2.shape) > 1: data2 = data2[:, 0]

    # 3. Compute cross-correlation
    print("Computing cross-correlation...")
    correlation = signal.correlate(data1, data2, mode='full')
    
    # Create an array representing the lag (in samples) for each correlation value
    lags = signal.correlation_lags(len(data1), len(data2), mode='full')

    # 4. Find the index of the highest correlation peak
    max_corr_index = np.argmax(correlation)

    # 5. Extract the exact lag in samples and convert to time
    lag_in_samples = lags[max_corr_index]
    
    # Calculate TDOA in seconds and milliseconds
    tdoa_seconds = lag_in_samples / fs1
    tdoa_ms = tdoa_seconds * 1000

    return tdoa_seconds, tdoa_ms, lags, correlation, max_corr_index

# --- 1. Set Your Filenames ---
# Change these to match the names of the files you downloaded from your email
file_listener = 'output_listener.wav' 
file_trigger = 'output_trigger.wav' 

# --- 2. Calculate TDOA ---
# Calculate the exact time difference mathematically before plotting
tdoa_sec, tdoa_ms, lags, corr, peak_idx = calculate_tdoa(file_listener, file_trigger)

print(f"\n--- TDOA Results ---")
print(f"Sample Offset: {lags[peak_idx]} samples")
print(f"Time Difference of Arrival: {tdoa_sec:.5f} seconds ({tdoa_ms:.2f} ms)")

# --- 3. Setup Graph 1: The Waveforms ---
# READ BOTH FILES HERE
fs_trigger, rec_trigger = wavfile.read(file_trigger)
fs_listener, rec_listener = wavfile.read(file_listener)

# Ensure data is 1D for plotting
if len(rec_trigger.shape) > 1: rec_trigger = rec_trigger[:, 0]
if len(rec_listener.shape) > 1: rec_listener = rec_listener[:, 0]

# Automatically apply the calculated TDOA as the offset!
offset_seconds = tdoa_sec  

# Create the time arrays
time_listener = np.linspace(0., len(rec_listener) / fs_listener, len(rec_listener))
time_trigger = np.linspace(0., len(rec_trigger) / fs_trigger, len(rec_trigger)) + offset_seconds

# Create the first figure
plt.figure(figsize=(12, 5))
plt.plot(time_trigger, rec_trigger, color='#ff7f0e', alpha=0.7, label='Computer 2 (Trigger)')
plt.plot(time_listener, rec_listener, color='#007acc', alpha=0.7, label='Computer 1 (Listener)')
plt.title("Combined Sound Wave Recordings (Automatically Synced via TDOA)")
plt.xlabel("Time (seconds)")
plt.ylabel("Amplitude")
plt.legend(loc='upper right')
plt.grid(True, alpha=0.3)
plt.tight_layout()

# --- 4. Setup Graph 2: The Cross-Correlation ---
# Create the second figure
plt.figure(figsize=(10, 4))
plt.plot(lags, corr, color='#2ca02c')
plt.axvline(lags[peak_idx], color='red', linestyle='--', label=f'Peak Offset: {tdoa_ms:.2f} ms')
plt.title("Cross-Correlation (Finding the TDOA)")
plt.xlabel("Lag (samples)")
plt.ylabel("Correlation Coefficient")
plt.legend()
plt.grid(True, alpha=0.3)
plt.tight_layout()

# --- 5. Show Both Graphs ---
plt.show()
