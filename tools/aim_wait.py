# Run any aim_check.py command, but start the BGC the way that worked on 2026-12-07 (SimpleBGC 2.40b8):
#   - open the port with DTR/RTS low and do NOT send MOTORS_ON right away (aim_check.open_bgc sends it 0.3 s after
#     opening, while the board is still rebooting / calibrating its gyro); 2.40b8 turns its motors on by itself;
#   - wait until the readback is present, not exactly 0/0, and steady (spread < 1 deg for 1.5 s; max 25 s)
#     before aim_check sends its first command.
# Run from ~/rover_tracking:  python3 -B /tmp/aim_wait.py laser --cam-h 1.0 --a8 0 30 --points 9 --move
# ★ moves the lidar gimbal exactly like the wrapped aim_check command. Changes no file.
import os
import sys
import threading
import time
from collections import deque

sys.path.insert(0, os.getcwd())
import aim_check as A
import lidar_hw as lh


def open_bgc(port, att_fn, speed_dps=60.0):
    import serial
    g = lh.BgcLidarGimbal.__new__(lh.BgcLidarGimbal)
    s = serial.Serial()
    s.port, s.baudrate, s.timeout = port, 115200, 0.02
    s.dtr = False
    s.rts = False
    s.open()
    time.sleep(0.3)
    s.reset_input_buffer()
    g.ser, g.att_fn, g.speed = s, att_fn, speed_dps
    g.lock = threading.Lock()
    g.h = None
    g._guess = (0.0, 45.0)
    g.stop = False
    threading.Thread(target=g._poll, args=(50,), daemon=True).start()
    return g


def start_bgc(a, att):
    p = a.bgc_port or A.conf("BGC")
    if not p:
        sys.exit("BGC 포트 모름 → lidar_ports.conf 또는 --bgc-port")
    t0 = time.time()
    g = open_bgc(p, lambda: att)
    print("BGC 시작 대기 (명령 안 보냄)...", flush=True)
    hist, steady_since = deque(), None
    while True:
        if time.time() - t0 > 25.0:
            A.close_bgc(g)
            sys.exit("25 s 안에 BGC 되읽기가 안정되지 않음 → 중단 (자세 명령 안 보냄). 12 V·보드 확인")
        time.sleep(0.02)
        h = g.horizon()
        if h is None or (h[0] == 0.0 and h[1] == 0.0):
            continue
        hist.append((time.time(), h[0], h[1]))
        while hist and hist[0][0] < time.time() - 1.0:
            hist.popleft()
        spread = max(max(x[1] for x in hist) - min(x[1] for x in hist), max(x[2] for x in hist) - min(x[2] for x in hist))
        if spread < 1.0:
            steady_since = steady_since or time.time()
            if time.time() - steady_since > 1.5:
                break
        else:
            steady_since = None
    h = g.horizon()
    print(f"BGC 준비 {time.time() - t0:.1f} s: 되읽기 롤 {h[0]:+.2f} 피치(아래+) {h[1]:+.2f}", flush=True)
    return g


A.open_bgc = open_bgc
A.start_bgc = start_bgc
r = A.main(sys.argv[1:])
sys.exit(r if isinstance(r, int) else 0)
