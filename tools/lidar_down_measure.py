# ★ Moves the lidar gimbal. Point the lidar straight down (pitch 90, our sign: down +) and read the TF-Mini distance.
#   cd ~/rover_tracking && python3 -B /tmp/lidar_down_measure.py [--sec 3]
# Start like bgc_safe_steps (no MOTORS_ON, wait for steady readback). Goes to 90 at 30 deg/s, must get there within 6 s,
# reads the TF-Mini raw frames (distance, strength) for --sec, then back to level and releases. Changes no file.
import argparse
import os
import struct
import sys
import threading
import time
from collections import deque

sys.path.insert(0, os.getcwd())
import lidar_hw as lh


def conf(key):
    for line in open("lidar_ports.conf"):
        if line.startswith(key + "="):
            return line.split("=", 1)[1].strip()
    return None


class RawTF:
    """Benewake 9-byte frames, kept raw (no strength / range filter)"""
    def __init__(self, port):
        import serial
        self.ser = serial.Serial(port, 115200, timeout=0.02)
        self.q, self.lock, self.stop = deque(maxlen=5000), threading.Lock(), False
        threading.Thread(target=self._read, daemon=True).start()

    def _read(self):
        buf = b""
        while not self.stop:
            buf += self.ser.read(64)
            while len(buf) >= 9:
                i = buf.find(b"\x59\x59")
                if i < 0:
                    buf = buf[-1:]
                    break
                if len(buf) < i + 9:
                    buf = buf[i:]
                    break
                f, buf = buf[i:i + 9], buf[i + 9:]
                if sum(f[:8]) & 0xFF != f[8]:
                    continue
                d, s = struct.unpack_from("<HH", f, 2)
                with self.lock:
                    self.q.append((time.time(), d, s))

    def between(self, t0, t1):
        with self.lock:
            return [(d, s) for t, d, s in self.q if t0 < t <= t1]

    def close(self):
        self.stop = True
        time.sleep(0.05)
        self.ser.close()


def open_gimbal(port, speed):
    import serial
    g = lh.BgcLidarGimbal.__new__(lh.BgcLidarGimbal)
    s = serial.Serial()
    s.port, s.baudrate, s.timeout = port, 115200, 0.02
    s.dtr = False
    s.rts = False
    s.open()
    g.ser, g.att_fn, g.speed = s, (lambda: (0.0, 0.0, 0.0)), speed
    g.lock, g.h, g._guess, g.stop = threading.Lock(), None, (0.0, 45.0), False
    threading.Thread(target=g._poll, args=(50,), daemon=True).start()
    return g


def wait_steady(g, t0, limit=25.0):
    hist, since = deque(), None
    while time.time() - t0 < limit:
        time.sleep(0.02)
        h = g.horizon()
        if h is None or (h[0] == 0.0 and h[1] == 0.0):
            continue
        hist.append((time.time(), h[0], h[1]))
        while hist and hist[0][0] < time.time() - 1.0:
            hist.popleft()
        spread = max(max(x[1] for x in hist) - min(x[1] for x in hist), max(x[2] for x in hist) - min(x[2] for x in hist))
        if spread < 1.0:
            since = since or time.time()
            if time.time() - since > 1.5:
                return True
        else:
            since = None
    return False


def go(g, roll, pitch, tol=2.0, limit=6.0):
    g.command(roll, pitch)
    t0, since = time.time(), None
    while time.time() - t0 < limit:
        time.sleep(0.02)
        h = g.horizon()
        if h and abs(h[1] - pitch) < tol and (pitch >= 80 or abs(h[0] - roll) < tol):
            since = since or time.time()
            if time.time() - since > 0.5:
                return True
        else:
            since = None
    return False


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--sec", type=float, default=3.0)
    a = ap.parse_args()
    tf = RawTF(conf("TF03"))
    g = open_gimbal(conf("BGC"), 30.0)
    t0 = time.time()
    try:
        print("BGC 시작 대기 (명령 안 보냄)...", flush=True)
        if not wait_steady(g, t0):
            sys.exit("BGC 되읽기가 안정되지 않음 → 중단 (명령 안 보냄)")
        lvl = tf.between(time.time() - 1.0, time.time())
        print(f"{time.time() - t0:.1f} s 준비. 수평일 때 TF-Mini 최근 1 s: {len(lvl)} 프레임"
              + (f", 거리 중앙값 {sorted(d for d, _ in lvl)[len(lvl) // 2]} cm" if lvl else " (프레임 없음!)"), flush=True)
        if not go(g, 0.0, 90.0):
            h = g.horizon()
            print(f"★ 90° 아래에 못 감 (되읽기 {h}) → 수평으로 되돌림", flush=True)
            go(g, 0.0, 0.0)
            return 2
        h = g.horizon()
        t1 = time.time()
        time.sleep(a.sec)
        s = tf.between(t1, time.time())
        h2 = g.horizon()
        print(f"라이다 바로 아래 (되읽기 피치 {h[1]:+.2f} → {h2[1]:+.2f})", flush=True)
        if not s:
            print("TF-Mini 프레임 없음", flush=True)
        else:
            ds = sorted(d for d, _ in s)
            ss = sorted(st for _, st in s)
            med = ds[len(ds) // 2]
            print(f"  {len(s)} 프레임 / {a.sec:.0f} s | 거리 중앙값 {med} cm (최소 {ds[0]}, 최대 {ds[-1]}) | "
                  f"세기 중앙값 {ss[len(ss) // 2]} (최소 {ss[0]})", flush=True)
            if ss[len(ss) // 2] < 40:
                print("  [주의] 세기가 낮음 (lidar_hw 는 40 미만을 버림) → 값 신뢰 낮음", flush=True)
            if med < 30:
                print("  [주의] 30 cm 미만: TF-Mini 근거리 한계 근처라 값이 부정확할 수 있음", flush=True)
        ok = go(g, 0.0, 0.0)
        print("수평으로 복귀" + ("" if ok else " ★ 확인 안 됨"), flush=True)
        return 0
    finally:
        try:
            with g.lock:
                g.ser.write(lh.bgc_frame(lh.CMD_CONTROL, struct.pack("<B6h", 0, 0, 0, 0, 0, 0, 0)))
            time.sleep(0.1)
        finally:
            g.stop = True
            time.sleep(0.05)
            g.ser.close()
            tf.close()


if __name__ == "__main__":
    sys.exit(main())
