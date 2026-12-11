"""
실기체 짐벌 LiDAR 장치 (roi_scan.py 인터페이스) — 2026-11-16, ★ 실물 미검증

  BgcLidarGimbal : SpeedyBee 2축(롤·피치) 짐벌, BGC3.0 / SimpleBGC 펌웨어 2.2, USB 시리얼 115200
                   command(롤, 피치) = CMD_CONTROL 각도 모드 (수평 기준), joints() = REALTIME_DATA ANGLE 되읽기 + 기체 자세 → 관절각
                   되읽기 배치는 2026-11-07 실물 확인 (49 B, ANGLE int16×3 @38, 0.02197°/LSB, tools/bgc_gimbal_test.py).
                   ★ 부호 미확인: 피치 '아래 = −' 로 가정 (bgc_gimbal_test.py 와 같음), 롤 '빔 오른쪽 = +' 가정.
                     하드웨어 담당이 bgc_gimbal_test.py monitor 로 확인한 뒤 ROLL_SIGN / PITCH_SIGN 을 맞출 것.
  TF03Serial     : Benewake TF03 UART 기본 출력 (9 바이트: 0x59 0x59 Dist_L Dist_H Strength_L Strength_H ... 체크섬, 거리 cm).
                   ★ 출력 형식·보율은 제품 설명서로 확인할 것 (여기 값은 Benewake 기본 형식 기준, 미검증)
                   출력 주기: 데이터시트 기본 100 Hz (1~1000 Hz 조정). 연속 스윕은 100 Hz 전제.
"""
import struct
import threading
import time
from collections import deque

import roi_scan as rs

ANGLE_UNIT, SPEED_UNIT = 0.02197265625, 0.1220740379
CMD_REALTIME_DATA, CMD_CONTROL = 68, 67
ROLL_SIGN, PITCH_SIGN = 1.0, -1.0           # 우리 부호(롤 빔 오른쪽 +, 피치 아래 +) → BGC 부호 ★ 미확인


def bgc_frame(cmd, data=b""):
    return bytes([0x3E, cmd, len(data), (cmd + len(data)) & 0xFF]) + data + bytes([sum(data) & 0xFF])


class BgcLidarGimbal:
    def __init__(self, port, att_fn, baud=115200, speed_dps=120.0, poll_hz=50):
        import serial
        self.ser = serial.Serial(port, baud, timeout=0.02)
        self.att_fn, self.speed = att_fn, speed_dps        # att_fn() → (roll, pitch, yaw) [rad]
        self.lock = threading.Lock()
        self.h = None                                      # 되읽은 수평 기준 (롤, 피치) [deg], 시각
        self._guess = (0.0, 45.0)
        self.stop = False
        threading.Thread(target=self._poll, args=(poll_hz,), daemon=True).start()

    def command(self, roll_h, pitch_h):
        sp = int(self.speed / SPEED_UNIT)
        d = struct.pack("<B6h", 2, sp, int(round(ROLL_SIGN * roll_h / ANGLE_UNIT)),
                        sp, int(round(PITCH_SIGN * pitch_h / ANGLE_UNIT)), 0, 0)
        with self.lock:
            self.ser.write(bgc_frame(CMD_CONTROL, d))

    def joints(self):
        with self.lock:
            h = self.h
        if h is None:
            return None
        roll, pitch, _ = self.att_fn()
        jr, jp = rs.joints_for_horizon(h[0], h[1], roll, pitch, guess=self._guess)
        self._guess = (jr, jp)
        return jr, jp, h[2]

    def horizon(self):
        """BGC IMU 수평 기준 (롤, 피치, 시각) [deg] — roi_scan 이 빔 상하 각에 씀"""
        with self.lock:
            return self.h

    def _poll(self, hz):
        buf = b""
        while not self.stop:
            with self.lock:
                self.ser.write(bgc_frame(CMD_REALTIME_DATA))
            t_end = time.time() + 1.0 / hz
            while time.time() < t_end:
                buf += self.ser.read(64)
                i = buf.find(b">")
                if i < 0 or len(buf) < i + 4:
                    continue
                cmd, n = buf[i + 1], buf[i + 2]
                if (cmd + n) & 0xFF != buf[i + 3]:
                    buf = buf[i + 1:]; continue
                if len(buf) < i + 5 + n:
                    continue
                data, cs = buf[i + 4:i + 4 + n], buf[i + 4 + n]
                buf = buf[i + 5 + n:]
                if cmd == CMD_REALTIME_DATA and sum(data) & 0xFF == cs and n >= 44:
                    r, p, _ = struct.unpack_from("<3h", data, 38)
                    with self.lock:
                        self.h = (ROLL_SIGN * r * ANGLE_UNIT, PITCH_SIGN * p * ANGLE_UNIT, time.time())

    def close(self):
        self.stop = True


class TF03Serial:
    def __init__(self, port, baud=115200, r_max=180.0, min_strength=40):
        import serial
        self.ser = serial.Serial(port, baud, timeout=0.02)
        self.r_max, self.min_strength = r_max, min_strength
        self.q = deque(maxlen=1000)
        self.lock = threading.Lock()
        self.stop = False
        threading.Thread(target=self._read, daemon=True).start()

    def _read(self):
        buf = b""
        while not self.stop:
            buf += self.ser.read(64)
            while len(buf) >= 9:
                i = buf.find(b"\x59\x59")
                if i < 0:
                    buf = buf[-1:]; break
                if len(buf) < i + 9:
                    buf = buf[i:]; break
                f, buf = buf[i:i + 9], buf[i + 9:]
                if sum(f[:8]) & 0xFF != f[8]:
                    continue
                dist_cm, strength = struct.unpack_from("<HH", f, 2)
                r = dist_cm / 100.0
                ok = strength >= self.min_strength and 0.1 <= r < self.r_max
                with self.lock:
                    self.q.append((time.time(), r if ok else None))

    def read_after(self, t0, timeout=0.3):
        end = time.time() + timeout
        while True:
            with self.lock:
                for t, r in self.q:
                    if t > t0:
                        return t, r
            if time.time() > end:
                return None
            time.sleep(0.002)

    def samples_between(self, t0, t1):
        """연속 스윕용: t0 < t <= t1 에 받은 모든 측정 → [(t, r, None)]"""
        with self.lock:
            return [(t, r, None) for t, r in self.q if t0 < t <= t1]

    def close(self):
        self.stop = True
