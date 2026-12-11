# Re-do the BGC (SimpleBGC 2.40b8) ACC + gyro calibration from the Jetson, 12 V OFF, platform held exactly level.
#   cd ~/rover_tracking && python3 -B /tmp/bgc_calib_jetson.py [--port P]
# Opening ttyACM reboots the board: wait 10 s and for readback first. Sends CALIB_ACC ('A') then CALIB_GYRO ('g'),
# checks the CONFIRM replies, prints raw ACC and angles before/after. No motor command. Writes the calibration to the
# board's EEPROM (that is the point); nothing on the Jetson is changed.
import argparse
import struct
import sys
import time

import serial

U = 0.02197265625
CMD_REALTIME, CMD_CALIB_ACC, CMD_CALIB_GYRO, CMD_CONFIRM, CMD_ERROR = 68, 65, 103, 67, 255


def frame(cmd, data=b""):
    return bytes([0x3E, cmd, len(data), (cmd + len(data)) & 0xFF]) + data + bytes([sum(data) & 0xFF])


class Link:
    def __init__(self, port):
        s = serial.Serial()
        s.port, s.baudrate, s.timeout = port, 115200, 0.05
        s.dtr = False
        s.rts = False
        s.open()
        self.s, self.buf = s, b""

    def frames(self, t):
        out, t_end = [], time.time() + t
        while time.time() < t_end:
            self.buf += self.s.read(256)
            while True:
                i = self.buf.find(b">")
                if i < 0:
                    self.buf = b""
                    break
                self.buf = self.buf[i:]
                if len(self.buf) < 4:
                    break
                c, n = self.buf[1], self.buf[2]
                if (c + n) & 0xFF != self.buf[3]:
                    self.buf = self.buf[1:]
                    continue
                if len(self.buf) < 5 + n:
                    break
                d, cs = self.buf[4:4 + n], self.buf[4 + n]
                self.buf = self.buf[5 + n:]
                if sum(d) & 0xFF == cs:
                    out.append((c, d))
        return out

    def realtime(self):
        self.s.write(frame(CMD_REALTIME))
        for c, d in self.frames(0.3):
            if c == CMD_REALTIME and len(d) >= 53:
                acc = struct.unpack_from("<hxxhxxh", d, 0)
                ang = [round(v * U, 2) for v in struct.unpack_from("<3h", d, 32)]
                return dict(acc=acc, ang=ang, err=d[48], bat=struct.unpack_from("<H", d, 49)[0] / 100)
        return None


def tilt_from_acc(acc):
    import math
    r, p, z = acc
    return round(math.degrees(math.atan2(r, z)), 2), round(math.degrees(math.atan2(p, z)), 2)


def mean_rt(L, n=10):
    rs = [x for x in (L.realtime() for _ in range(n)) if x]
    if not rs:
        return None
    acc = tuple(round(sum(x["acc"][i] for x in rs) / len(rs), 1) for i in range(3))
    ang = [round(sum(x["ang"][i] for x in rs) / len(rs), 2) for i in range(3)]
    return dict(acc=acc, acc_tilt=tilt_from_acc(acc), ang=ang, err=rs[-1]["err"], bat=rs[-1]["bat"], n=len(rs))


def calib(L, cmd, name, wait):
    L.s.write(frame(cmd))
    got = L.frames(wait)
    ok = any(c == CMD_CONFIRM and d[:1] == bytes([cmd]) for c, d in got)
    bad = [d.hex(" ") for c, d in got if c == CMD_ERROR]
    print(f"{name}: {'확인 응답 받음' if ok else '★ 확인 응답 없음'}{'  오류 ' + str(bad) if bad else ''}", flush=True)
    return ok


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default=None)
    a = ap.parse_args()
    port = a.port
    if not port:
        for line in open("lidar_ports.conf"):
            if line.startswith("BGC="):
                port = line.split("=", 1)[1].strip()
    L = Link(port)
    t0 = time.time()
    try:
        print("보드 시작 대기 10 s (명령 안 보냄)...", flush=True)
        while time.time() - t0 < 10.0:
            L.realtime()
            time.sleep(0.2)
        before = mean_rt(L)
        if not before:
            sys.exit("되읽기 없음 → 중단 (보정 안 함)")
        print(f"보정 전: ACC {before['acc']} (ACC로 본 기울기 롤 {before['acc_tilt'][0]:+.2f}° 피치 {before['acc_tilt'][1]:+.2f}°)  "
              f"각도 {before['ang']}  오류 {before['err']}  배터리 {before['bat']:.2f} V", flush=True)
        if before["bat"] > 9.0:
            sys.exit("배터리 전압이 보임 (12 V 들어옴) → 중단. 12 V를 빼고 판을 수평으로 잡은 채 다시 실행")
        if not calib(L, CMD_CALIB_ACC, "ACC 보정", 6.0):
            sys.exit("ACC 보정 확인 없음 → 중단")
        time.sleep(1.0)
        if not calib(L, CMD_CALIB_GYRO, "자이로 보정", 10.0):
            sys.exit("자이로 보정 확인 없음 → 중단")
        time.sleep(3.0)
        after = mean_rt(L)
        if after:
            print(f"보정 후: ACC {after['acc']} (ACC로 본 기울기 롤 {after['acc_tilt'][0]:+.2f}° 피치 {after['acc_tilt'][1]:+.2f}°)  "
                  f"각도 {after['ang']}  오류 {after['err']}", flush=True)
        else:
            print("보정 후 되읽기 없음 (보드가 아직 바쁨일 수 있음)", flush=True)
    finally:
        L.s.close()


if __name__ == "__main__":
    main()
