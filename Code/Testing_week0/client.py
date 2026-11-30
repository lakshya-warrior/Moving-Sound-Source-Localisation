
import socket
import time
import pickle
import sounddevice as sd

# Configuration
SERVER_IP = '10.224.191.52'  # Update to Computer A's actual IP address
PORT = 5000
FS = 44100
DURATION = 3

def sync_time(sock):
    """Calculates clock offset using a streamlined Cristian's algorithm."""
    sock.sendall(b'SYNC')
    t0 = time.time()
    server_time_str = sock.recv(1024).decode()
    t1 = time.time()
   
    server_time = float(server_time_str)
    round_trip = t1 - t0
    estimated_server_time = server_time + (round_trip / 2)
    return estimated_server_time - time.time()

def main():
    client_socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    client_socket.connect((SERVER_IP, PORT))
    print(f"Connected to Server at {SERVER_IP}")

    offset = sync_time(client_socket)
    print(f"Calculated clock offset: {offset:.5f} seconds")

    target_start_time = float(client_socket.recv(1024).decode())
    local_target_time = target_start_time - offset

    # Precision wait
    while time.time() < local_target_time:
        pass  

    print("Recording...")
    audio_data = sd.rec(int(DURATION * FS), samplerate=FS, channels=1, dtype='float32')
    sd.wait()
    print("Recording complete.")

    serialized_data = pickle.dumps(audio_data)
    client_socket.sendall(len(serialized_data).to_bytes(4, byteorder='big'))
    client_socket.sendall(serialized_data)
    print("Data sent to server.")
   
    client_socket.close()

if __name__ == "__main__":
    main()