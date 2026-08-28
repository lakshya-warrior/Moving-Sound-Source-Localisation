import socket
import time
import sounddevice as sd
from scipy.io.wavfile import write

def record_and_save():
    fs = 44100
    seconds = 3
    myrecording = sd.rec(int(seconds * fs), samplerate=fs, channels=1)
    sd.wait()
    write('output_trigger.wav', fs, myrecording)
    print("Finished recording.")

TARGET_IP = '172.20.10.4'
TRIGGER_PORT = 65432

with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
    print(f"Connecting to Listener at {TARGET_IP}...")
    s.connect((TARGET_IP, TRIGGER_PORT))
   
    # Pick a time exactly 2 seconds from right now
    target_time = time.time() + 2.0
   
    # Send the timestamp to Computer 1
    s.sendall(str(target_time).encode('utf-8'))
    print(f"Sent target time! Waiting to start at {target_time}...")
   
    # High-precision spin-lock: loop rapidly until the exact moment arrives
    while time.time() < target_time:
        pass
   
    print("Recording started!")
    record_and_save()
