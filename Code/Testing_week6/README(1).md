# SRP-PHAT 3-node tracker (3 laptops, ESP32 over USB)

```
ESP32 --USB--> relay.py (each laptop) --TCP 5006--> track.py (ONE machine = the host)
```

| File | Runs on | Purpose |
|---|---|---|
| `node_usb.ino` | each ESP32 (same sketch on all 3) | streams audio over USB, CRC-framed, restarts itself if the mics stall |
| `relay.py` | each laptop | USB -> persistent TCP, auto-reopen / reset / reconnect |
| `track.py` | the host laptop | SRP-PHAT, triangulation, IMM tracking, plots, calibration, recording |

## One-time setup
1. Arduino IDE: flash `node_usb.ino` to all three boards (ESP32 core 2.0.x). Defaults: 12 kHz, 921600 baud. No edits needed.
2. All laptops: `pip install pyserial`. Host also: `pip install numpy scipy matplotlib`.
3. Linux laptops: `sudo usermod -aG dialout $USER` (log out/in). Host: `sudo firewall-cmd --add-port=5006/tcp`.
4. Laptops: Wi-Fi power-save OFF (`sudo iw dev wlan0 set power_save off`), disable sleep.
5. Edit `NODES` in `track.py` (node positions in metres, mic positions).
6. Find the host IP (`ip -4 addr`).

## Every session
Host (laptop 1):
```
python track.py --plot --srp-view --record rec --split
python relay.py --name A --host 127.0.0.1          # second terminal on the same laptop
```
Laptop 2: `python relay.py --name B --host <host-ip>`    Laptop 3: `python relay.py --name C --host <host-ip>`

Order does not matter; relays retry until the host is up. Healthy relay line:
`[A] serial streaming: 46.9 fr/s ... | tcp UP -> <host-ip> (reconnects 0, dropped 0)`

## First time / after moving a node
```
python track.py --sim --plot --srp-view                          # graphs without hardware
python track.py --single A --plot                                # levels, no clipping, no dead mic
python track.py --calib A,B,C --src "0.6,1.8;1.5,0.5;-0.2,2.4" --save
python track.py --check --src 0.6,1.8
```
