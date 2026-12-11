"""
SIYI A8 mini 짐벌 제어 (SIYI SDK, UDP)

연결: 짐벌 이더넷 → Jetson. 짐벌 IP 192.168.144.25, UDP 37260
      (Jetson 유선랜 IP 를 192.168.144.x 대역으로 설정. 영상은 rtsp://192.168.144.25:8554/main.264)

프레임 구조 (SIYI SDK, 리틀엔디언)
  0x55 0x66 | CTRL(1) | 데이터길이(2) | SEQ(2) | CMD_ID(1) | DATA(N) | CRC16(2)
  CTRL: bit0 = 응답 요청, bit1 = 이 프레임이 응답임
  CRC16: CRC-16/XMODEM (다항식 0x1021, 초기값 0) — 매뉴얼 예시 프레임 6개로 검증함 (test_siyi.py)

사용하는 명령
  0x0D 자세 조회 → 응답: yaw, pitch, roll, yaw속도, pitch속도, roll속도 (int16, 0.1° 단위)
  0x0E 각도 설정 → yaw, pitch (int16, 0.1° 단위) / 응답: 현재 yaw, pitch, roll
  0x07 회전 속도 → yaw, pitch (int8, -100~100. 1단위가 몇 °/s 인지는 문서에 없음)
  0x08 중앙 복귀
  0x0C 기능 → 3=Lock(수평·방향 고정), 4=Follow(기체 방향 따라감), 5=FPV
  0x25 자세 데이터 스트림 요청 → (종류 1=자세, 주기 코드)

★ 각도 기준 (ArduPilot AP_Mount_Siyi 드라이버 해석 기준 — 실물에서 부호 확인 필요, check_signs() 참고)
  SIYI yaw  : 기체 기수 기준, 왼쪽이 +
  SIYI pitch: 수평 기준(짐벌이 기체 기울기를 보정한 값), 위가 + / 아래가 −
  → 이 모듈의 공개 함수는 프로젝트 공통 규칙으로 바꿔서 씀:
     pan_deg  = 기수 기준 오른쪽 +   (= −SIYI yaw)
     tilt_deg = 수평 기준 아래쪽 +   (= −SIYI pitch)  예) 바로 아래 = 90
"""
import socket
import struct
import threading
import time
from binascii import crc_hqx

STX = b"\x55\x66"
CMD_ROTATE = 0x07
CMD_CENTER = 0x08
CMD_FUNCTION = 0x0C
CMD_ATTITUDE = 0x0D
CMD_SET_ANGLE = 0x0E
CMD_STREAM = 0x25
MODE_CODES = {"lock": 3, "follow": 4, "fpv": 5}
STREAM_HZ = {0: 0, 2: 1, 4: 2, 5: 3, 10: 4, 20: 5, 50: 6, 100: 7}

# A8 mini 제어 가능 범위 (SDK 기준, SIYI 부호) — 매뉴얼 기계 범위(pitch −135~+45)보다 보수적으로
YAW_LIM = (-135.0, 135.0)
PITCH_LIM = (-90.0, 25.0)


def crc16(data: bytes) -> int:
    return crc_hqx(data, 0)


def build_frame(cmd_id: int, data: bytes = b"", seq: int = 0, need_ack: bool = True) -> bytes:
    head = STX + struct.pack("<BHHB", 1 if need_ack else 0, len(data), seq & 0xFFFF, cmd_id)
    body = head + data
    return body + struct.pack("<H", crc16(body))


def parse_frames(buf: bytes):
    """버퍼에서 완성된 프레임 꺼내기 → ([(ctrl, seq, cmd_id, data)], 남은 버퍼). CRC 틀린 건 버림"""
    out = []
    i = 0
    while True:
        j = buf.find(STX, i)
        if j < 0 or len(buf) - j < 10:
            return out, (buf[j:] if j >= 0 else b"")
        ctrl, n, seq, cmd = struct.unpack_from("<BHHB", buf, j + 2)
        if n > 256:                                  # 비정상 길이 → 헤더 오인. 한 바이트 건너뜀
            i = j + 1
            continue
        end = j + 8 + n + 2
        if len(buf) < end:
            return out, buf[j:]
        body = buf[j:j + 8 + n]
        (crc,) = struct.unpack_from("<H", buf, j + 8 + n)
        if crc16(body) == crc:
            out.append((ctrl, seq, cmd, bytes(buf[j + 8:j + 8 + n])))
            i = end
        else:
            i = j + 1


class SiyiGimbal:
    def __init__(self, ip="192.168.144.25", port=37260, local_port=0):
        self.addr = (ip, port)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("0.0.0.0", local_port))
        self.sock.settimeout(0.1)
        self._seq = 0
        self._lock = threading.Lock()
        self._stop = False
        # 최신 자세 (프로젝트 공통 규칙: pan 오른쪽+, tilt 아래+)
        self.pan = None
        self.tilt = None
        self.roll = None
        self.t_att = 0.0
        self.history = []          # [(시각, pan, tilt)] 최근 2초 — 영상 지연 보정용
        self.n_rx = 0
        self.n_ack_set = 0
        self._thread = threading.Thread(target=self._rx_loop, daemon=True)
        self._thread.start()

    # ---------------- 송신 ----------------
    def _send(self, cmd, data=b"", need_ack=True):
        with self._lock:
            self._seq = (self._seq + 1) & 0xFFFF
            seq = self._seq
        self.sock.sendto(build_frame(cmd, data, seq, need_ack), self.addr)

    def set_angles(self, pan_deg, tilt_deg):
        """절대 각도 명령. pan: 기수 기준 오른쪽 +, tilt: 수평 기준 아래 + (범위 밖이면 잘라냄)"""
        yaw = max(YAW_LIM[0], min(YAW_LIM[1], -pan_deg))
        pitch = max(PITCH_LIM[0], min(PITCH_LIM[1], -tilt_deg))
        self._send(CMD_SET_ANGLE, struct.pack("<hh", round(yaw * 10), round(pitch * 10)))
        return -yaw, -pitch                           # 실제로 보낸 값 (잘림 반영)

    def rotate(self, yaw_speed, pitch_speed):
        """속도 명령 (SIYI 원시 단위 −100~100, SIYI 부호 그대로). 부호·스케일은 check_signs() 로 실물 확인 후 사용"""
        y = int(max(-100, min(100, yaw_speed))); p = int(max(-100, min(100, pitch_speed)))
        self._send(CMD_ROTATE, struct.pack("<bb", y, p))

    def center(self):
        self._send(CMD_CENTER, b"\x01")

    def set_mode(self, mode="lock"):
        self._send(CMD_FUNCTION, bytes([MODE_CODES[mode]]))

    def request_attitude(self):
        self._send(CMD_ATTITUDE, b"")

    def start_attitude_stream(self, hz=50):
        """짐벌이 자세를 hz 주기로 계속 보내게 함 (지원 안 하는 펌웨어면 request_attitude 를 주기적으로 호출)"""
        self._send(CMD_STREAM, bytes([1, STREAM_HZ[hz]]))

    # ---------------- 수신 ----------------
    def _rx_loop(self):
        buf = b""
        while not self._stop:
            try:
                data, _ = self.sock.recvfrom(1024)
            except socket.timeout:
                continue
            except OSError:
                break
            buf += data
            frames, buf = parse_frames(buf)
            for ctrl, seq, cmd, payload in frames:
                self.n_rx += 1
                if cmd == CMD_ATTITUDE and len(payload) >= 6:
                    yaw, pitch, roll = struct.unpack_from("<hhh", payload)
                    self._store(-yaw / 10.0, -pitch / 10.0, roll / 10.0)
                elif cmd == CMD_SET_ANGLE and len(payload) >= 6:
                    self.n_ack_set += 1
                    yaw, pitch, roll = struct.unpack_from("<hhh", payload)
                    self._store(-yaw / 10.0, -pitch / 10.0, roll / 10.0)

    def _store(self, pan, tilt, roll):
        now = time.time()
        with self._lock:
            self.pan, self.tilt, self.roll, self.t_att = pan, tilt, roll, now
            self.history.append((now, pan, tilt))
            while self.history and now - self.history[0][0] > 2.0:
                self.history.pop(0)

    def angles(self, max_age=0.5):
        """최신 (pan, tilt) [deg]. 오래됐으면 None"""
        with self._lock:
            if self.pan is None or time.time() - self.t_att > max_age:
                return None
            return self.pan, self.tilt

    def angles_at(self, t):
        """시각 t 의 (pan, tilt) — 기록을 선형보간. 영상은 수백 ms 늦게 오므로 '프레임이 찍힌 순간'의 각도가 필요"""
        with self._lock:
            h = list(self.history)
        if not h:
            return None
        if t <= h[0][0]:
            return h[0][1], h[0][2]
        for (t0, p0, q0), (t1, p1, q1) in zip(h, h[1:]):
            if t0 <= t <= t1:
                a = (t - t0) / max(1e-6, t1 - t0)
                return p0 + a * (p1 - p0), q0 + a * (q1 - q0)
        return h[-1][1], h[-1][2]

    def close(self):
        self._stop = True
        self.sock.close()


def check_signs(g: SiyiGimbal):
    """
    실물 첫 연결 때 한 번 실행: 부호 규칙이 맞는지 눈으로 확인.
      1) 오른쪽 30° → 카메라가 '기수 기준 오른쪽'을 봐야 함
      2) 아래 45°   → 카메라가 아래를 봐야 함
    응답값(pan, tilt)이 명령과 같은 부호로 돌아오는지도 출력
    """
    g.set_mode("lock")
    for pan, tilt, desc in [(0, 0, "정면"), (30, 0, "오른쪽 30°"), (0, 45, "아래 45°"), (0, 0, "정면 복귀")]:
        g.set_angles(pan, tilt)
        time.sleep(2.0)
        g.request_attitude(); time.sleep(0.2)
        print(f"명령 {desc:10s} → 짐벌 보고 pan {g.pan}, tilt {g.tilt}")


if __name__ == "__main__":
    import sys
    gimbal = SiyiGimbal(*(sys.argv[1:2] or ["192.168.144.25"]))
    check_signs(gimbal)
    gimbal.close()
