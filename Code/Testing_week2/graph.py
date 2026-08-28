import numpy as np
import matplotlib.pyplot as plt
from scipy.io import wavfile

# Load the audio files
file_listener = 'output_listener.wav' 
file_trigger = 'output_trigger.wav'

fs1, data1 = wavfile.read(file_listener)
fs2, data2 = wavfile.read(file_trigger)

# Ensure data is 1D (mono)
if len(data1.shape) > 1: data1 = data1[:, 0]
if len(data2.shape) > 1: data2 = data2[:, 0]

# Create a figure with two side-by-side plots
fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(14, 5))

# Plot Spectrogram for Computer 1
# cmap='viridis' gives it the classic blue/green/yellow heat map look
Pxx1, freqs1, bins1, im1 = ax1.specgram(data1, Fs=fs1, cmap='viridis')
ax1.set_title("Computer 1 (Listener)")
ax1.set_xlabel("Time (seconds)")
ax1.set_ylabel("Frequency (Hz)")
ax1.set_ylim(0, 5000) # Limit Y-axis to 5000 Hz to see the clap clearly
fig.colorbar(im1, ax=ax1, label='Intensity (dB)')

# Plot Spectrogram for Computer 2
Pxx2, freqs2, bins2, im2 = ax2.specgram(data2, Fs=fs2, cmap='viridis')
ax2.set_title("Computer 2 (Trigger)")
ax2.set_xlabel("Time (seconds)")
ax2.set_ylabel("Frequency (Hz)")
ax2.set_ylim(0, 5000) 
fig.colorbar(im2, ax=ax2, label='Intensity (dB)')

plt.tight_layout()
plt.show()