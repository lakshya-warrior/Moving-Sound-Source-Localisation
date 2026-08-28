import numpy as np
import matplotlib.pyplot as plt
from scipy.io import wavfile

# Load the recordings
# Ensure both .wav files are in the same directory as this script
fs1, rec_trigger = wavfile.read('output_trigger.wav')
fs2, rec_listener = wavfile.read('output_listener.wav')

# Create time arrays for the x-axis
# (Assuming both were recorded at 44100 Hz for 3 seconds)
time_trigger = np.linspace(0., len(rec_trigger) / fs1, len(rec_trigger))
time_listener = np.linspace(0., len(rec_listener) / fs2, len(rec_listener))

# Set up the plot
plt.figure(figsize=(12, 5))

# Plot Trigger data (orange, slightly transparent so we can see overlaps)
plt.plot(time_trigger, rec_trigger, color='#ff7f0e', alpha=0.7, label='Computer 2 (Trigger)')

# Plot Listener data (blue, slightly transparent)
plt.plot(time_listener, rec_listener, color='#007acc', alpha=0.7, label='Computer 1 (Listener)')

# Add labels and styling
plt.title("Combined Sound Wave Recordings")
plt.xlabel("Time (seconds)")
plt.ylabel("Amplitude")
plt.legend(loc='upper right')
plt.grid(True, alpha=0.3)

# Display the graph
plt.tight_layout()
plt.show()