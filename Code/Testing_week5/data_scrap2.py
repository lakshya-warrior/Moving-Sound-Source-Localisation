#!/usr/bin/env python3
"""
Sound Source Localization using 3 INMP441 Microphones + ESP32
Uses Generalized Cross-Correlation (GCC) for TDOA estimation
and extracts the Direction of Arrival (Bearing).
"""

import argparse
import os
import struct
import sys
import time
from datetime import datetime

import numpy as np
import serial
import serial.tools.list_ports
import wave
from scipy.optimize import least_squares
from scipy.signal import butter, sosfilt, correlate, correlation_lags
import matplotlib
matplotlib.use('Agg')  # Headless backend (safe across all Linux setups)
import matplotlib.pyplot as plt

# ======================== Configuration ========================

BAUD_RATE = 1000000
SPEED_OF_SOUND = 34300.0  # cm/s at ~20°C

# Microphone positions in cm
MIC_POSITIONS = {
    'mic1': np.array([0.0, 15.45]),  # Now the long edge is the X-axis
    'mic2': np.array([0.0, 0.0]),    
    'mic3': np.array([-6.3, 0.0]),   # Now the short edge pointing at the speaker is the Y-axis
}

MAGIC = b'\xDE\xAD\xBE\xEF'

# ======================== Serial Communication ========================

def find_serial_port():
    """Auto-detect the ESP32 serial port."""
    ports = serial.tools.list_ports.comports()
    for p in ports:
        desc = (p.description or '').lower()
        if any(chip in desc for chip in ['cp210', 'ch340', 'ch910', 'ftdi', 'usb']):
            return p.device
    if ports:
        return ports[0].device
    return None


def receive_recording(ser):
    """
    Send 'R' command to ESP32 and receive 5-second binary audio data.
    """
    ser.reset_input_buffer()
    time.sleep(0.1)
    ser.reset_input_buffer()

    ser.write(b'R')
    print("  Sent 'R' — ESP32 is recording for 5 seconds...")

    # Wait for magic bytes (timeout 15s)
    buf = b''
    start = time.time()
    while time.time() - start < 15:
        chunk = ser.read(max(1, ser.in_waiting))
        if not chunk:
            continue
        buf += chunk
        idx = buf.find(MAGIC)
        if idx >= 0:
            buf = buf[idx + len(MAGIC):]
            break
    else:
        raise TimeoutError("Timed out waiting for data from ESP32. Is the sketch uploaded?")

    # Read header (4 + 2 + 1 = 7 bytes)
    while len(buf) < 7:
        buf += ser.read(7 - len(buf))

    num_samples = struct.unpack('<I', buf[0:4])[0]
    sample_rate = struct.unpack('<H', buf[4:6])[0]
    num_channels = buf[6]
    buf = buf[7:]

    data_size = num_samples * num_channels * 2
    print(f"  Header: {num_samples} samples, {sample_rate} Hz, {num_channels} channels")
    print(f"  Receiving {data_size / 1024:.1f} KB...")

    while len(buf) < data_size:
        remaining = data_size - len(buf)
        buf += ser.read(min(4096, remaining))
        pct = len(buf) / data_size * 100
        print(f"\r  Progress: {pct:.0f}%", end='', flush=True)

    print()
    data = buf[:data_size]
    samples = np.frombuffer(data, dtype=np.int16).reshape(num_samples, num_channels)
    return samples, sample_rate


# ======================== WAV File I/O ========================

def save_wav(samples, sample_rate, filepath):
    """Save audio as a 16-bit WAV file."""
    if samples.ndim == 1:
        samples = samples.reshape(-1, 1)

    num_samples, num_channels = samples.shape
    with wave.open(filepath, 'w') as wf:
        wf.setnchannels(num_channels)
        wf.setsampwidth(2)
        wf.setframerate(sample_rate)
        wf.writeframes(samples.astype(np.int16).tobytes())


# ======================== Audio Preprocessing ========================

def preprocess_audio(data, sample_rate):
    """
    Remove DC offset and apply bandpass filter (300 - 4000 Hz)
    to eliminate low-frequency rumble and room acoustics interference.
    """
    cleaned = np.zeros_like(data, dtype=np.float64)
    sos = butter(4, [300, 3900], btype='bandpass', fs=sample_rate, output='sos')
    for ch in range(data.shape[1]):
        sig = data[:, ch].astype(np.float64)
        sig -= np.mean(sig)
        cleaned[:, ch] = sosfilt(sos, sig)
    return cleaned


def extract_sound_event(cleaned_data, sample_rate, window_ms=150):
    """
    Automatically detect the loud sound event (clap/snap) within the recording
    and extract an optimal window around it for GCC processing.
    """
    chunk_len = 256
    n_chunks = len(cleaned_data) // chunk_len
    energies = [np.sum(cleaned_data[i * chunk_len:(i + 1) * chunk_len, :] ** 2) for i in range(n_chunks)]
    best_chunk = np.argmax(energies)
    event_center = best_chunk * chunk_len + chunk_len // 2

    win_samples = int((window_ms / 1000.0) * sample_rate)
    w_start = max(0, event_center - win_samples // 4)
    w_end = min(len(cleaned_data), w_start + win_samples)

    print(f"  Sound event detected at {event_center / sample_rate:.2f}s "
          f"(analyzing window: {w_start / sample_rate:.2f}s - {w_end / sample_rate:.2f}s)")

    return cleaned_data[w_start:w_end, :]


# ======================== GCC phat(Generalized Cross-Correlation) ========================

# def compute_gcc_delay(sig_target, sig_ref, max_dist_cm, sample_rate, c=SPEED_OF_SOUND):
#     """
#     Compute TDOA using GCC-PHAT to eliminate room echoes and focus strictly on timing.
#     """
#     # FFT lengths
#     n = len(sig_target) + len(sig_ref) - 1
#     N = 1 << (n - 1).bit_length() # Pad to next power of 2
    
#     # Compute FFT
#     SIG_T = np.fft.rfft(sig_target, n=N)
#     SIG_R = np.fft.rfft(sig_ref, n=N)
    
#     # Cross-Power Spectral Density
#     R = SIG_T * np.conj(SIG_R)
    
#     # Apply PHAT Weighting (Forces magnitude to 1)
#     R /= (np.abs(R) + 1e-10)
    
#     # Inverse FFT to get correlation
#     cc = np.fft.irfft(R, n=N)
#     cc = np.concatenate((cc[-(N//2):], cc[:N//2]))
#     shift_array = np.arange(-(N//2), N//2)
    
#     # Constrain to physical maximum lag
#     max_lag = int(np.floor(max_dist_cm / c * sample_rate)) + 1
#     mask = np.abs(shift_array) <= max_lag
#     cc_m = cc[mask]
#     lags_m = shift_array[mask]
    
#     peak_idx = np.argmax(cc_m)
#     lag = float(lags_m[peak_idx])

#     tdoa = lag / sample_rate
#     dist_diff = tdoa * c  # d_target - d_ref in cm

#     return dist_diff, lag, cc_m, lags_m

# ======================== GCC (Standard Cross-Correlation) ========================

def compute_gcc_delay(sig_target, sig_ref, max_dist_cm, sample_rate, c=SPEED_OF_SOUND):
    """
    Compute TDOA using standard Generalized Cross-Correlation (without PHAT).
    Preserves signal magnitude to prevent amplifying background noise.
    """
    # FFT lengths
    n = len(sig_target) + len(sig_ref) - 1
    N = 1 << (n - 1).bit_length() # Pad to next power of 2
    
    # Compute FFT
    SIG_T = np.fft.rfft(sig_target, n=N)
    SIG_R = np.fft.rfft(sig_ref, n=N)
    
    # Cross-Power Spectral Density
    R = SIG_T * np.conj(SIG_R)
    
    # --- PHAT WEIGHTING REMOVED HERE ---
    # R /= (np.abs(R) + 1e-10) 
    
    # Inverse FFT to get correlation
    cc = np.fft.irfft(R, n=N)
    cc = np.concatenate((cc[-(N//2):], cc[:N//2]))
    shift_array = np.arange(-(N//2), N//2)
    
    # Constrain to physical maximum lag
    max_lag = int(np.floor(max_dist_cm / c * sample_rate)) + 1
    mask = np.abs(shift_array) <= max_lag
    cc_m = cc[mask]
    lags_m = shift_array[mask]
    
    peak_idx = np.argmax(cc_m)
    lag = float(lags_m[peak_idx])

    tdoa = lag / sample_rate
    dist_diff = tdoa * c  # d_target - d_ref in cm

    return dist_diff, lag, cc_m, lags_m

# ======================== 2D Localization Solver ========================

def localize_sound_direction(dd_12, dd_32, dd_13, mic_pos, search_range_cm=100.0):
    """
    Estimates the bearing angle (azimuth) by solving the 2D position in the background
    and extracting only the direction vector from the centroid.
    """
    m1 = mic_pos['mic1']
    m2 = mic_pos['mic2']
    m3 = mic_pos['mic3']

    # 1. Dense 2D Grid Search
    res_cm = 1.0
    grid_axis = np.arange(-search_range_cm, search_range_cm + res_cm, res_cm)
    GX, GY = np.meshgrid(grid_axis, grid_axis)
    pts = np.vstack([GX.ravel(), GY.ravel()]).T

    D1 = np.linalg.norm(pts - m1, axis=1)
    D2 = np.linalg.norm(pts - m2, axis=1)
    D3 = np.linalg.norm(pts - m3, axis=1)

    cost = ((D1 - D2) - dd_12) ** 2 + \
           ((D3 - D2) - dd_32) ** 2 + \
           ((D1 - D3) - dd_13) ** 2
    cost[D2 < 2.0] = 1e9

    best_idx = np.argmin(cost)
    initial_guess = pts[best_idx]

    # 2. Refinement
    def residuals(pos):
        d1 = np.linalg.norm(pos - m1)
        d2 = np.linalg.norm(pos - m2)
        d3 = np.linalg.norm(pos - m3)
        return [
            (d1 - d2) - dd_12,
            (d3 - d2) - dd_32,
            (d1 - d3) - dd_13,
        ]

    limit = search_range_cm * 1.5
    try:
        opt_res = least_squares(
            residuals, initial_guess,
            bounds=([-limit, -limit], [limit, limit]),
            method='trf'
        )
        pos = opt_res.x
    except Exception:
        pos = initial_guess

    # 3. Calculate Bearing Angle
    centroid = np.mean([m1, m2, m3], axis=0)
    dx = pos[0] - centroid[0]
    dy = pos[1] - centroid[1]
    bearing_deg = np.degrees(np.arctan2(dy, dx))

    return bearing_deg, centroid


# ======================== Visualization ========================

def plot_results(mic_pos, bearing_deg, centroid,
                 dd_12, lag_12, cc_12, lags_12,
                 dd_32, lag_32, cc_32, lags_32,
                 save_dir):
    """Plot the GCC curves and Direction of Arrival map."""
    fig, axes = plt.subplots(1, 3, figsize=(18, 6))

    # --- Plot 1: 2D Space (Direction Only) ---
    ax = axes[0]
    colors = {'mic1': '#1f77b4', 'mic2': '#2ca02c', 'mic3': '#ff7f0e'}
    for name, pos in mic_pos.items():
        ax.plot(pos[0], pos[1], 's', color=colors[name], markersize=10, zorder=5)
        ax.annotate(f'  {name} ({pos[0]:.1f}, {pos[1]:.1f})', (pos[0], pos[1]), fontsize=9)

    # Ray from centroid along bearing angle
    ray_len = 80.0
    rad = np.radians(bearing_deg)
    ax.plot([centroid[0], centroid[0] + ray_len * np.cos(rad)],
            [centroid[1], centroid[1] + ray_len * np.sin(rad)],
            'r-', linewidth=2.5, alpha=0.8, label=f'Estimated Direction: {bearing_deg:.1f}°')

    # Draw baseline between mics
    ax.plot([mic_pos['mic2'][0], mic_pos['mic1'][0]], [mic_pos['mic2'][1], mic_pos['mic1'][1]], 'k-', alpha=0.3)
    ax.plot([mic_pos['mic2'][0], mic_pos['mic3'][0]], [mic_pos['mic2'][1], mic_pos['mic3'][1]], 'k-', alpha=0.3)

    ax.set_xlabel('X (cm)')
    ax.set_ylabel('Y (cm)')
    ax.set_title(f'Direction of Arrival: {bearing_deg:.1f}°')
    ax.legend(loc='best', fontsize=9)
    ax.grid(True, alpha=0.3)
    ax.set_aspect('equal')

    pad = 20
    all_x = [p[0] for p in mic_pos.values()]
    all_y = [p[1] for p in mic_pos.values()]
    
    # Ensure the plot window is large enough to see the direction ray
    ax.set_xlim(min(all_x) - pad, max(all_x) + pad + ray_len * abs(np.cos(rad)))
    ax.set_ylim(min(all_y) - pad, max(all_y) + pad + ray_len * abs(np.sin(rad)))

    # --- Plot 2: GCC Mic1 vs Mic2 (Y-baseline) ---
    ax = axes[1]
    ax.plot(lags_12, cc_12, 'b.-')
    ax.axvline(x=lag_12, color='r', linestyle='--', label=f'Peak lag = {lag_12:+.2f} smp\nΔd = {dd_12:+.1f} cm')
    ax.set_xlabel('Lag (samples)')
    ax.set_ylabel('Cross-Correlation')
    ax.set_title('GCC: Mic 1 vs Mic 2 (Y-Axis Baseline)')
    ax.legend(fontsize=9)
    ax.grid(True, alpha=0.3)

    # --- Plot 3: GCC Mic3 vs Mic2 (X-baseline) ---
    ax = axes[2]
    ax.plot(lags_32, cc_32, 'g.-')
    ax.axvline(x=lag_32, color='r', linestyle='--', label=f'Peak lag = {lag_32:+.2f} smp\nΔd = {dd_32:+.1f} cm')
    ax.set_xlabel('Lag (samples)')
    ax.set_ylabel('Cross-Correlation')
    ax.set_title('GCC: Mic 3 vs Mic 2 (X-Axis Baseline)')
    ax.legend(fontsize=9)
    ax.grid(True, alpha=0.3)

    plt.tight_layout()
    fig_path = os.path.join(save_dir, 'localization_result.png')
    plt.savefig(fig_path, dpi=150)
    print(f"  Plot saved: {fig_path}")
    plt.close(fig)

    try:
        import subprocess
        subprocess.Popen(['open', fig_path], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    except Exception:
        pass


# ======================== Main ========================

def main():
    parser = argparse.ArgumentParser(
        description='Sound Source Localization with 3 INMP441 Mics + ESP32')
    parser.add_argument('-p', '--port', default=None,
                        help='Serial port (e.g. /dev/ttyUSB0). Auto-detected if omitted.')
    parser.add_argument('-f', '--file', default=None,
                        help='Process an existing 3-channel WAV file instead of recording live.')
    args = parser.parse_args()

    # --- Source of Audio Data ---
    if args.file:
        print(f"Loading existing recording: {args.file}")
        with wave.open(args.file, 'r') as wf:
            sample_rate = wf.getframerate()
            num_channels = wf.getnchannels()
            raw = wf.readframes(wf.getnframes())
            samples = np.frombuffer(raw, dtype=np.int16).reshape(-1, num_channels)
        save_dir = os.path.dirname(args.file)
    else:
        port = args.port or find_serial_port()
        if not port:
            print("ERROR: No serial port found.")
            sys.exit(1)

        print(f"Serial port : {port}")
        print(f"Baud rate   : {BAUD_RATE}")
        print("Mic positions:")
        for name, pos in MIC_POSITIONS.items():
            print(f"  {name}: ({pos[0]}, {pos[1]}) cm")
        print()

        print("Connecting to ESP32...")
        ser = serial.Serial(port, BAUD_RATE, timeout=10)
        time.sleep(3)
        ser.reset_input_buffer()
        print("Connected. Waiting 1 seconds before recording...\n")
        
        # Automatic wait instead of requiring user input
        time.sleep(1)
        print("Starting 5-second recording (make a sound near the mics)...")
        print()
        samples, sample_rate = receive_recording(ser)
        ser.close()

        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        save_dir = os.path.join("data", f"recording_{timestamp}")
        os.makedirs(save_dir, exist_ok=True)

        wav_3ch = os.path.join(save_dir, "recording_3ch.wav")
        save_wav(samples, sample_rate, wav_3ch)
        print(f"  Saved: {wav_3ch}")

        for ch, name in enumerate(['mic1', 'mic2', 'mic3']):
            path = os.path.join(save_dir, f"{name}.wav")
            save_wav(samples[:, ch], sample_rate, path)
            print(f"  Saved: {path}")
        print()

    # --- 1. Audio Preprocessing (Filter & Event Detection) ---
    print("Preprocessing audio (Bandpass filter 300 - 3900 Hz)...")
    cleaned = preprocess_audio(samples, sample_rate)

    print("Detecting sound event window...")
    event_audio = extract_sound_event(cleaned, sample_rate, window_ms=150)

    # Swap index 0 and 1 here to override ESP32 Left/Right swapping
    s1 = event_audio[:, 1]  
    s2 = event_audio[:, 0]  
    s3 = event_audio[:, 2]  

    # --- 2. Compute GCC for all 3 pairs ---
    d_12_geom = np.linalg.norm(MIC_POSITIONS['mic1'] - MIC_POSITIONS['mic2'])
    d_32_geom = np.linalg.norm(MIC_POSITIONS['mic3'] - MIC_POSITIONS['mic2'])
    d_13_geom = np.linalg.norm(MIC_POSITIONS['mic1'] - MIC_POSITIONS['mic3'])

    print("\nComputing GCC on sound event window...")
    dd_12, lag_12, cc_12, lags_12 = compute_gcc_delay(s1, s2, d_12_geom, sample_rate)
    dd_32, lag_32, cc_32, lags_32 = compute_gcc_delay(s3, s2, d_32_geom, sample_rate)
    dd_13, lag_13, cc_13, lags_13 = compute_gcc_delay(s1, s3, d_13_geom, sample_rate)

    print(f"  Mic 1 vs Mic 2 (Y-axis):  lag = {lag_12:+.2f} smp | Δd = {dd_12:+.2f} cm (max {d_12_geom:.1f} cm)")
    print(f"  Mic 3 vs Mic 2 (X-axis):  lag = {lag_32:+.2f} smp | Δd = {dd_32:+.2f} cm (max {d_32_geom:.1f} cm)")
    print(f"  Mic 1 vs Mic 3 (Diag):    lag = {lag_13:+.2f} smp | Δd = {dd_13:+.2f} cm (max {d_13_geom:.1f} cm)")

    # --- 3. 2D Localization ---
    print("\nSolving for sound source direction...")
    bearing_deg, centroid = localize_sound_direction(dd_12, dd_32, dd_13, MIC_POSITIONS)

    print(f"\n{'=' * 52}")
    print(f"  ESTIMATED SOUND DIRECTION")
    print(f"    Bearing  : {bearing_deg:.1f}° from array center")
    print(f"{'=' * 52}\n")

    # --- 4. Plot ---
    plot_results(MIC_POSITIONS, bearing_deg, centroid,
                 dd_12, lag_12, cc_12, lags_12,
                 dd_32, lag_32, cc_32, lags_32,
                 save_dir)

    print("Done!")


if __name__ == '__main__':
    main()