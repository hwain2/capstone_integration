# One CMD_CONTROL step on the lidar gimbal BGC with continuous readback (2026-12-07).
# ★ Moves the lidar gimbal: one pitch command (default 15 deg down), then control released (mode 0).
# Question: does the BGC ignore CMD_CONTROL (keeps holding level) or reboot when it gets it?
# Run from ~/rover_tracking:  python3 -B /tmp/bgc_control_probe.py [pitch_deg_down]
import os, struct, sys, time
sys.path.insert(0, os.getcwd())
import serial
import bgc_gimbal_test as B
import lidar_hw as lh

PORT = "/dev/serial/by-id/usb-1a86_USB_Single_Serial_5969017315-if00"
PITCH = float(sys.argv[1]) if len(sys.argv) > 1 else 15.0
T_CMD, T_REL, T_END = 3.0, 6.0, 8.0

s = serial.Serial(); s.port, s.baudrate, s.timeout = PORT, 115200, 0.02
s.dtr = False; s.rts = False
t0 = time.time(); s.open()
buf, tx, last_rx, last_pr, n = b"", 0.0, None, 0.0, 0
sent_cmd = sent_rel = False
sp = int(60.0 / B.SPEED_UNIT)
raw_pitch = int(round(lh.PITCH_SIGN * PITCH / B.ANGLE_UNIT))
print(f"port opened at 0.00 s | command at {T_CMD:.1f} s: mode 2, roll 0, pitch {PITCH:+.1f} down (BGC raw {raw_pitch}) | release at {T_REL:.1f} s")
try:
    while True:
        t = time.time() - t0
        if t > T_END:
            break
        if not sent_cmd and t >= T_CMD:
            f = B.frame(B.CMD_CONTROL, struct.pack("<B6h", 2, sp, 0, sp, raw_pitch, 0, 0))
            s.write(f); sent_cmd = True
            print(f"{t:5.2f} s  >>> CONTROL sent: {f.hex(' ')}")
        if not sent_rel and t >= T_REL:
            s.write(B.frame(B.CMD_CONTROL, struct.pack("<B6h", 0, 0, 0, 0, 0, 0, 0))); sent_rel = True
            print(f"{t:5.2f} s  >>> release (mode 0) sent")
        if time.time() - tx > 0.05:
            s.write(B.frame(B.CMD_REALTIME_DATA)); tx = time.time()
        buf += s.read(s.in_waiting or 1)
        fr, buf = B.parse(buf)
        for c, d, ok in fr:
            t = time.time() - t0
            if c != B.CMD_REALTIME_DATA:
                print(f"{t:5.2f} s  other frame: cmd {c} len {len(d)} ok {ok} data {d.hex(' ')}")
                continue
            if not ok or len(d) != 49:
                print(f"{t:5.2f} s  bad REALTIME_DATA len {len(d)} ok {ok}")
                continue
            n += 1
            if last_rx is not None and t - last_rx > 0.25:
                print(f"{t:5.2f} s  !!! no reply for {t - last_rx:.2f} s (board restart?)")
            last_rx = t
            r, p, y = struct.unpack_from("<3h", d, 38)
            if t - last_pr >= 0.1:
                print(f"{t:5.2f} s  roll {lh.ROLL_SIGN * r * B.ANGLE_UNIT:+6.2f}  pitch(down+) {lh.PITCH_SIGN * p * B.ANGLE_UNIT:+6.2f}  "
                      f"| dbg {d[12:20].hex(' ')} | tail {d[44:].hex(' ')}")
                last_pr = t
finally:
    if not sent_rel:
        s.write(B.frame(B.CMD_CONTROL, struct.pack("<B6h", 0, 0, 0, 0, 0, 0, 0)))
        time.sleep(0.1)
    s.close()
print(f"replies {n}. Gimbal released (mode 0). Nothing saved.")
