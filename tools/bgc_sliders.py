# Lidar gimbal BGC (SimpleBGC 2.40b8) — two sliders (roll, pitch) to move the gimbal by hand and see the sign.
#   python bgc_sliders.py COM9
# Nothing is sent until the user presses "연결". Values are raw BGC angles (CMD_CONTROL mode 2, degrees, no sign change).
# Readback = REALTIME_DATA ANGLE @32 (2.4 layout). Closing the window sends mode 0 (release) and closes the port.
import struct
import sys
import threading
import time
import tkinter as tk

import serial

ANGLE_UNIT, SPEED_UNIT = 0.02197265625, 0.1220740379
PORT = sys.argv[1] if len(sys.argv) > 1 else "COM9"
ROLL_LIM, PITCH_LIM, SPEED_DPS = 30, 45, 30.0


def frame(cmd, data=b""):
    return bytes([0x3E, cmd, len(data), (cmd + len(data)) & 0xFF]) + data + bytes([sum(data) & 0xFF])


def log(msg):
    print(f"{time.strftime('%H:%M:%S')} {msg}", flush=True)


class Link:
    def __init__(self, port):
        s = serial.Serial()
        s.port, s.baudrate, s.timeout = port, 115200, 0.02
        s.dtr = False
        s.rts = False
        s.open()
        self.s, self.wlock = s, threading.Lock()
        self.ang = self.err = self.bat = None
        self.stop = False
        threading.Thread(target=self._poll, daemon=True).start()

    def send(self, cmd, data=b""):
        with self.wlock:
            self.s.write(frame(cmd, data))

    def control(self, roll, pitch):
        sp = int(SPEED_DPS / SPEED_UNIT)
        self.send(67, struct.pack("<B6h", 2, sp, int(round(roll / ANGLE_UNIT)), sp, int(round(pitch / ANGLE_UNIT)), 0, 0))

    def release(self):
        self.send(67, struct.pack("<B6h", 0, 0, 0, 0, 0, 0, 0))

    def _poll(self):
        buf = b""
        while not self.stop:
            try:
                self.send(68)
                t_end = time.time() + 0.1
                while time.time() < t_end and not self.stop:
                    buf += self.s.read(128)
                    while True:
                        i = buf.find(b">")
                        if i < 0:
                            buf = b""
                            break
                        buf = buf[i:]
                        if len(buf) < 4:
                            break
                        cmd, n = buf[1], buf[2]
                        if (cmd + n) & 0xFF != buf[3]:
                            buf = buf[1:]
                            continue
                        if len(buf) < 5 + n:
                            break
                        d, cs = buf[4:4 + n], buf[4 + n]
                        buf = buf[5 + n:]
                        if cmd == 68 and sum(d) & 0xFF == cs and n >= 53:
                            self.ang = [v * ANGLE_UNIT for v in struct.unpack_from("<3h", d, 32)]
                            self.err = d[48]
                            self.bat = struct.unpack_from("<H", d, 49)[0] / 100
            except (serial.SerialException, OSError):
                break

    def close(self):
        try:
            self.release()
            time.sleep(0.1)
        finally:
            self.stop = True
            time.sleep(0.15)
            self.s.close()


class App:
    def __init__(self, root):
        self.root, self.link, self.armed = root, None, False
        self.last_sent = None
        root.title(f"라이다 짐벌 슬라이더 (BGC {PORT})")
        tk.Label(root, justify="left", fg="#a00", text=(
            "· 12 V(3S)를 넣고, 라이다와 레이저를 단 상태로 씁니다. 프로펠러는 빼고 시동은 걸지 않습니다.\n"
            "· '연결'을 누르면 보드가 재부팅하면서 수평을 다시 잡습니다(움직임). 손을 떼고 누르세요.\n"
            "· 슬라이더 값은 BGC에 그대로 보내는 각도입니다(부호 변환 없음). 속도는 30°/s입니다.")).pack(padx=10, pady=6, anchor="w")
        self.btn = tk.Button(root, text="연결", width=12, command=self.connect)
        self.btn.pack(pady=4)
        self.roll = tk.Scale(root, from_=-ROLL_LIM, to=ROLL_LIM, orient="horizontal", length=460, resolution=1,
                             label="롤 (BGC 값, °)", state="disabled")
        self.roll.pack(padx=10)
        self.pitch = tk.Scale(root, from_=-PITCH_LIM, to=PITCH_LIM, orient="horizontal", length=460, resolution=1,
                              label="피치 (BGC 값, °)", state="disabled")
        self.pitch.pack(padx=10)
        row = tk.Frame(root)
        row.pack(pady=4)
        self.zero = tk.Button(row, text="롤 0 · 피치 0", state="disabled", command=lambda: self.set_both(0, 0))
        self.zero.pack(side="left", padx=4)
        self.status = tk.Label(root, text="연결 안 됨", font=("Consolas", 11))
        self.status.pack(pady=6)
        root.protocol("WM_DELETE_WINDOW", self.quit)
        self.tick()

    def connect(self):
        try:
            self.link = Link(PORT)
        except serial.SerialException as e:
            self.status.config(text=f"포트 열기 실패: {e}")
            return
        log(f"connected {PORT}, board rebooting")
        self.btn.config(state="disabled", text="연결됨")
        self.status.config(text="보드 재부팅 중... 3초 기다립니다")
        self.root.after(3000, self.arm)

    def arm(self):
        a = self.link.ang
        r0, p0 = (round(a[0]), round(a[1])) if a else (0, 0)
        for w in (self.roll, self.pitch, self.zero):
            w.config(state="normal")
        self.roll.set(max(-ROLL_LIM, min(ROLL_LIM, r0)))
        self.pitch.set(max(-PITCH_LIM, min(PITCH_LIM, p0)))
        self.last_sent = (self.roll.get(), self.pitch.get())       # start where it is: nothing sent yet
        self.armed = True
        log(f"armed at readback {a}, sliders {self.last_sent}")

    def set_both(self, r, p):
        self.roll.set(r)
        self.pitch.set(p)

    def tick(self):
        if self.armed:
            cur = (self.roll.get(), self.pitch.get())
            if cur != self.last_sent:
                self.link.control(*cur)
                self.last_sent = cur
                log(f"send roll {cur[0]:+d} pitch {cur[1]:+d}")
        if self.link and self.link.ang:
            a = self.link.ang
            self.status.config(text=f"되읽은 각도  롤 {a[0]:+6.2f}°  피치 {a[1]:+6.2f}°   오류 {self.link.err}   배터리 {self.link.bat:.2f} V")
        self.root.after(100, self.tick)

    def quit(self):
        if self.link:
            a = self.link.ang
            log(f"closing, last readback {a}; release (mode 0)")
            self.link.close()
        self.root.destroy()


if __name__ == "__main__":
    root = tk.Tk()
    App(root)
    root.mainloop()
