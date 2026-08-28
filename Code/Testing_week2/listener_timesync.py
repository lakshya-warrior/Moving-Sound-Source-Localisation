import socket
import time
import sounddevice as sd
from scipy.io.wavfile import write

def record_and_save():
    fs = 44100
    seconds = 3
    myrecording = sd.rec(int(seconds * fs), samplerate=fs, channels=1)
    sd.wait()
    write('output_listener.wav', fs, myrecording)
    print("Finished recording.")

HOST = '0.0.0.0'
TRIGGER_PORT = 65432

print(f"Waiting for the target timestamp on port {TRIGGER_PORT}...")
with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
    s.bind((HOST, TRIGGER_PORT))
    s.listen()
    conn, addr = s.accept()
    with conn:
        data = conn.recv(1024)
        if data:
            # Decode the future timestamp sent by Computer 2
            target_time = float(data.decode('utf-8'))
            print(f"Timestamp received! Waiting to start at {target_time}...")
            
            # High-precision spin-lock: loop rapidly until the exact moment arrives
            while time.time() < target_time:
                pass
            
            print("Recording started!")
            record_and_save()