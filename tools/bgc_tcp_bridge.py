# Laptop: share the BGC serial port (COM9) as TCP 127.0.0.1:5555, so the Jetson can drive the lidar gimbal through
#   ssh -R 5555:127.0.0.1:5555 <jetson>      (Jetson side: pyserial URL socket://127.0.0.1:5555)
# Why: plugged into the Jetson, the BGC got its first flash pages erased (ModemManager probing ttyACM0 while Optiboot
# listened, 2026-12-06). Until the udev ignore rule is in place the BGC stays on the laptop.
# - COM9 is opened with DTR/RTS low (Windows: no board reset).
# - One client at a time. When the client goes away (end, crash, Wi-Fi drop), CONTROL mode 0 (release) is sent.
# - Prints only connect/disconnect and byte counts.   Stop with Ctrl+C (also releases).
#   python bgc_tcp_bridge.py [COM9] [5555]
import socket
import struct
import sys
import threading
import time

import serial

PORT = sys.argv[1] if len(sys.argv) > 1 else "COM9"
TCP = int(sys.argv[2]) if len(sys.argv) > 2 else 5555


def frame(cmd, data=b""):
    return bytes([0x3E, cmd, len(data), (cmd + len(data)) & 0xFF]) + data + bytes([sum(data) & 0xFF])


RELEASE = frame(67, struct.pack("<B6h", 0, 0, 0, 0, 0, 0, 0))

s = serial.Serial()
s.port, s.baudrate, s.timeout = PORT, 115200, 0.01
s.dtr = False
s.rts = False
s.open()
lock = threading.Lock()
srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
srv.bind(("127.0.0.1", TCP))
srv.listen(1)
print(f"BGC bridge: {PORT} <-> 127.0.0.1:{TCP} (waiting for a client)", flush=True)


def release(why):
    with lock:
        s.write(RELEASE)
    print(f"  released gimbal control ({why})", flush=True)


try:
    while True:
        c, addr = srv.accept()
        c.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        c.settimeout(None)
        s.reset_input_buffer()
        stop = threading.Event()
        n_up, n_down = [0], [0]
        print(f"client connected {addr}", flush=True)

        def to_client():
            while not stop.is_set():
                b = s.read(256)
                if b:
                    try:
                        c.sendall(b)
                        n_down[0] += len(b)
                    except OSError:
                        stop.set()

        t = threading.Thread(target=to_client, daemon=True)
        t.start()
        try:
            while not stop.is_set():
                b = c.recv(256)
                if not b:
                    break
                with lock:
                    s.write(b)
                n_up[0] += len(b)
        except OSError:
            pass
        stop.set()
        t.join(1.0)
        try:
            c.close()
        except OSError:
            pass
        print(f"client gone: {n_up[0]} B to BGC, {n_down[0]} B back", flush=True)
        release("client gone")
except KeyboardInterrupt:
    pass
finally:
    try:
        release("bridge stopped")
    finally:
        s.close()
