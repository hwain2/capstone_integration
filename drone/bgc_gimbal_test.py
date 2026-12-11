"""
SpeedyBee 2축 짐벌 (BGC3.0 보드, SimpleBGC 8bit 펌웨어 2.2) 시험 도구 (2026-11-07, 실물 미검증)

  SimpleBGC 시리얼 프로토콜 v1: '>' cmd len (cmd+len)&FF data sum(data)&FF, 115200 8N1
    CMD_BOARD_INFO 'V'(86), CMD_REALTIME_DATA 'D'(68), CMD_CONTROL 'C'(67, 각도 모드 2)
  ★ 펌웨어 2.2 의 REALTIME_DATA 배치는 문서 기준 추정 (ANGLE = 32 바이트째, 단위 0.02197°).
    info 결과의 raw 와 monitor 에서 손으로 기울인 값이 맞는지 먼저 확인할 것.

  python tools/bgc_gimbal_test.py --list                          # COM 포트 목록 (꽂기 전/후 비교)
  python tools/bgc_gimbal_test.py COM9 off                        # 모터 끄기 (USB 만 꽂으면 피치 모터가 떨림, 2026-11-07)
  python tools/bgc_gimbal_test.py COM9 info                       # 보드 정보 + 실시간 데이터 원문 (움직이지 않음)
  python tools/bgc_gimbal_test.py COM9 monitor --sec 20           # 각도 되읽기 (손으로 기울여 보기, 움직이지 않음)
  python tools/bgc_gimbal_test.py COM9 step --move --pitch 0 -15 -30 -45 --csv out.csv
        # 각도 명령 → 되읽기로 정착 시간·오차 (모터가 움직임!)
  python tools/bgc_gimbal_test.py COM9 repeat --move --pitch -30 --n 5   # 위·아래에서 번갈아 접근, 반복 오차
"""
import argparse, csv, struct, sys, time

CMD_BOARD_INFO, CMD_REALTIME_DATA, CMD_CONTROL, CMD_MOTORS_ON, CMD_MOTORS_OFF = 86, 68, 67, 77, 109
ANGLE_UNIT = 0.02197265625          # deg / LSB
SPEED_UNIT = 0.1220740379           # deg/s / LSB
RT_ANGLE_OFS = 32                   # REALTIME_DATA: ACC/GYRO 12 + DEBUG 8 + RC 12 → ANGLE[3], FRAME_ANGLE[3], RC_ANGLE[3]


def frame(cmd, data=b""):
    return bytes([0x3E, cmd, len(data), (cmd + len(data)) & 0xFF]) + data + bytes([sum(data) & 0xFF])


def parse(buf):
    """버퍼에서 완성된 프레임들을 꺼냄 → ([(cmd, data, ok)], 남은 버퍼)"""
    out = []
    while True:
        i = buf.find(b">")
        if i < 0:
            return out, b""
        if len(buf) < i + 4:
            return out, buf[i:]
        cmd, n, hc = buf[i + 1], buf[i + 2], buf[i + 3]
        if (cmd + n) & 0xFF != hc:
            buf = buf[i + 1:]
            continue
        if len(buf) < i + 5 + n:
            return out, buf[i:]
        data, bc = buf[i + 4:i + 4 + n], buf[i + 4 + n]
        out.append((cmd, data, (sum(data) & 0xFF) == bc))
        buf = buf[i + 5 + n:]


class BGC:
    def __init__(self, port, baud=115200):
        import serial
        # DTR/RTS 를 내린 채로 열기: 보드(ATmega)가 포트 열고 닫을 때 DTR 로 재부팅됨 → 모터 다시 켜짐, IMU 재초기화 (2026-11-07 실물)
        self.s = serial.Serial()
        self.s.port, self.s.baudrate, self.s.timeout = port, baud, 0.02
        self.s.dtr = False; self.s.rts = False
        self.s.open()
        time.sleep(0.3)
        self.s.reset_input_buffer()
        self.buf = b""

    def ask(self, cmd, data=b"", want=None, timeout=0.5):
        self.s.write(frame(cmd, data))
        t0 = time.time()
        while time.time() - t0 < timeout:
            self.buf += self.s.read(self.s.in_waiting or 1)
            frames, self.buf = parse(self.buf)
            for c, d, ok in frames:
                if ok and (want is None or c == want):
                    return d
        return None

    def angles(self):
        """(시각, [roll, pitch, yaw] 카메라 IMU 각도, [..] 기체 기준 각도) 또는 None"""
        d = self.ask(CMD_REALTIME_DATA, want=CMD_REALTIME_DATA, timeout=0.3)
        t = time.time()
        if d is None:
            return None
        if len(d) == 49:            # 실물 BGC3.0 fw 2.2 (2026-11-07): ANGLE[3] @38, CYCLE_TIME @44, FRAME_ANGLE 없음
            a = [v * ANGLE_UNIT for v in struct.unpack_from("<3h", d, 38)]
            return t, a, [float("nan")] * 3
        if len(d) < RT_ANGLE_OFS + 12:
            return None
        a = [v * ANGLE_UNIT for v in struct.unpack_from("<3h", d, RT_ANGLE_OFS)]
        fr = [v * ANGLE_UNIT for v in struct.unpack_from("<3h", d, RT_ANGLE_OFS + 6)]
        return t, a, fr

    def set_pitch(self, pitch_deg, speed_dps=60.0):
        """각도 모드(2): roll 0, pitch 지정, yaw 0 (yaw 축 없음)"""
        sp = int(speed_dps / SPEED_UNIT)
        data = struct.pack("<B6h", 2, sp, 0, sp, int(round(pitch_deg / ANGLE_UNIT)), 0, 0)
        self.s.write(frame(CMD_CONTROL, data))

    def release(self):
        self.s.write(frame(CMD_CONTROL, struct.pack("<B6h", 0, 0, 0, 0, 0, 0, 0)))   # 모드 0: RC 제어로 돌려줌


def settle(g, target, tol=0.5, hold=0.3, timeout=5.0, log=None):
    """target 으로 명령 후 되읽기 pitch 가 tol 안에 hold 초 머물 때까지. → (정착 시간, 최종 오차, 최대 넘침)"""
    t0 = time.time(); g.set_pitch(target); t_in, over, last, reached = None, 0.0, None, False
    while time.time() - t0 < timeout:
        r = g.angles()
        if r is None:
            continue
        t, a, _ = r; last = a[1]
        if log is not None:
            log.append((round(t - t0, 3), target, *[round(x, 3) for x in a]))
        if reached:
            over = max(over, abs(a[1] - target))                 # 처음 도착한 뒤 벗어난 최대 각
        if abs(a[1] - target) <= tol:
            reached = True
            t_in = t_in or t
            if t - t_in >= hold:
                return t_in - t0, last - target, over
        else:
            t_in = None
    return None, (None if last is None else last - target), over


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("port", nargs="?")
    ap.add_argument("action", nargs="?", choices=["off", "info", "monitor", "step", "repeat"], default="info")
    ap.add_argument("--list", action="store_true")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--sec", type=float, default=15)
    ap.add_argument("--move", action="store_true", help="모터를 움직이는 명령 허용 (step, repeat)")
    ap.add_argument("--pitch", type=float, nargs="+", default=[0, -15, -30, -45, -60])
    ap.add_argument("--n", type=int, default=5)
    ap.add_argument("--csv")
    a = ap.parse_args()
    if a.list or not a.port:
        import serial.tools.list_ports as lp
        for p in lp.comports():
            print(p.device, "|", p.description, "|", p.hwid)
        return
    if a.action in ("step", "repeat") and not a.move:
        sys.exit("모터가 움직입니다. 손·케이블을 치우고 --move 를 붙여 다시 실행")
    g = BGC(a.port, a.baud)
    if a.action == "off":
        g.s.write(frame(CMD_MOTORS_OFF)); time.sleep(0.3)
        print("모터 끔 요청 보냄. 거치대가 힘 없이 늘어지면 성공 (다시 켜기: 전원 재연결)")
        return
    if a.action in ("step", "repeat"):
        g.s.write(frame(CMD_MOTORS_ON)); time.sleep(0.5)
    if a.action == "info":
        d = g.ask(CMD_BOARD_INFO, want=CMD_BOARD_INFO, timeout=1.5)
        print("BOARD_INFO:", None if d is None else d.hex())
        if d and len(d) >= 3:
            print(f"  보드 {d[0] / 10:.1f}, 펌웨어 {struct.unpack_from('<H', d, 1)[0]}")
        d = g.ask(CMD_REALTIME_DATA, want=CMD_REALTIME_DATA, timeout=1.0)
        print("REALTIME_DATA:", None if d is None else f"{len(d)} 바이트 {d.hex()}")
        r = g.angles()
        print("각도(추정 배치):", r)
        return
    if a.action == "monitor":
        t_end = time.time() + a.sec
        while time.time() < t_end:
            r = g.angles()
            if r:
                print(f"카메라 roll {r[1][0]:7.2f} pitch {r[1][1]:7.2f} yaw {r[1][2]:7.2f} | 기체기준 {r[2][0]:7.2f} {r[2][1]:7.2f} {r[2][2]:7.2f}")
            time.sleep(0.1)
        return
    log = []
    try:
        if a.action == "step":
            print("명령[deg]  정착[s]  최종오차[deg]  최대넘침[deg]")
            for p in a.pitch:
                ts, err, over = settle(g, p, log=log)
                print(f"{p:8.1f}  {ts if ts is None else round(ts, 2)!s:>7}  {err if err is None else round(err, 2)!s:>12}  {over:10.2f}")
                time.sleep(0.5)
        else:
            p = a.pitch[0]
            errs = []
            for i in range(a.n):
                for start in (p + 20, p - 20):
                    settle(g, start, log=log)
                    _, err, _ = settle(g, p, log=log)
                    errs.append(err); print(f"{'위' if start > p else '아래'}에서 접근: 오차 {err}")
            ok = [e for e in errs if e is not None]
            if ok:
                print(f"평균 {sum(ok) / len(ok):.2f}°, 범위 {min(ok):.2f} ~ {max(ok):.2f}° (위·아래 차이 = 백래시)")
    finally:
        g.release()
        if a.csv and log:
            with open(a.csv, "w", newline="") as f:
                w = csv.writer(f); w.writerow(["t", "cmd_pitch", "roll", "pitch", "yaw"]); w.writerows(log)
            print("기록:", a.csv)


if __name__ == "__main__":
    main()
