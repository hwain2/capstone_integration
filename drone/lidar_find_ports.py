"""
라이다 짐벌(BGC)·TF03 이 어느 시리얼 포트인지 찾아 lidar_ports.conf 에 적는다 (모터를 움직이지 않음).

  python3 lidar_find_ports.py            # 찾고 lidar_ports.conf 저장
  python3 lidar_find_ports.py --dry      # 찾기만 (저장 안 함)

방법:
  1) /dev/serial/by-id/* (USB 꽂는 순서와 상관없는 고정 이름) 을 115200 으로 연다. DTR/RTS 는 내린 채 (BGC 재부팅 방지).
  2) 0.5 초 듣기: TF03 기본 출력 프레임(0x59 0x59 ... 체크섬)이 오면 TF03.
  3) 아니면 SimpleBGC CMD_BOARD_INFO 를 보내 '>' 응답 프레임이 오면 BGC.
  Pixhawk(PX4/ArduPilot 이름)는 건드리지 않는다.
"""
import glob, os, sys, time

import serial

SKIP = ("px4", "ardupilot", "pixhawk", "holybro", "cubepilot", "koa")


def frame(cmd, data=b""):
    return bytes([0x3E, cmd, len(data), (cmd + len(data)) & 0xFF]) + data + bytes([sum(data) & 0xFF])


def open_port(dev):
    s = serial.Serial()
    s.port, s.baudrate, s.timeout = dev, 115200, 0.05
    s.dtr = False; s.rts = False
    s.open()
    return s


def is_tf03(s, sec=0.5):
    buf, t_end = b"", time.time() + sec
    while time.time() < t_end:
        buf += s.read(64)
        i = buf.find(b"\x59\x59")
        while 0 <= i and len(buf) >= i + 9:
            f = buf[i:i + 9]
            if sum(f[:8]) & 0xFF == f[8]:
                return True
            buf = buf[i + 1:]; i = buf.find(b"\x59\x59")
    return False


def is_bgc(s, sec=1.0):
    s.reset_input_buffer()
    s.write(frame(86))                      # CMD_BOARD_INFO
    buf, t_end = b"", time.time() + sec
    while time.time() < t_end:
        buf += s.read(64)
        i = buf.find(b">")
        if i >= 0 and len(buf) >= i + 4 and (buf[i + 1] + buf[i + 2]) & 0xFF == buf[i + 3]:
            return True
    return False


def main():
    devs = sorted(glob.glob("/dev/serial/by-id/*"))
    if not devs:
        print("USB 시리얼 장치 없음 (/dev/serial/by-id 비어 있음). BGC·TF03 USB 연결 확인.")
        print("지금 있는 tty:", " ".join(sorted(glob.glob("/dev/ttyUSB*") + glob.glob("/dev/ttyACM*"))) or "없음")
        sys.exit(1)
    bgc = tf03 = None
    for d in devs:
        name = os.path.basename(d)
        real = os.path.realpath(d)
        if any(k in name.lower() for k in SKIP):
            print(f"건너뜀 (FC): {name} -> {real}")
            continue
        try:
            s = open_port(d)
        except Exception as e:
            print(f"열기 실패: {name} ({e})")
            continue
        try:
            time.sleep(0.2)
            if tf03 is None and is_tf03(s):
                tf03 = d; kind = "TF03"
            elif bgc is None and is_bgc(s):
                bgc = d; kind = "BGC(라이다 짐벌)"
            else:
                kind = "모름"
        finally:
            s.close()
        print(f"{kind:16s} {name} -> {real}")
    print()
    print("BGC :", bgc or "못 찾음 (짐벌 배터리 전원·USB 확인. USB 만 꽂으면 응답은 하지만 모터는 안 켜짐)")
    print("TF03:", tf03 or "못 찾음 (TF03 전원 5 V·USB-UART 변환기 확인. 출력 형식이 기본 9바이트가 아니면 못 찾음)")
    if "--dry" in sys.argv:
        return
    if bgc or tf03:
        here = os.path.dirname(os.path.abspath(__file__))
        old = {}
        p = os.path.join(here, "lidar_ports.conf")
        if os.path.exists(p):
            for line in open(p):
                if "=" in line:
                    k, v = line.strip().split("=", 1); old[k] = v
        with open(p, "w") as f:
            f.write(f"BGC={bgc or old.get('BGC', '')}\nTF03={tf03 or old.get('TF03', '')}\n")
        print("저장:", p)
    if not (bgc and tf03):
        sys.exit(2)


if __name__ == "__main__":
    main()
